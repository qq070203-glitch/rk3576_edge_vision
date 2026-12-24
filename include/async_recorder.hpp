#ifndef RK3576_EDGE_VISION_ASYNC_RECORDER_HPP_
#define RK3576_EDGE_VISION_ASYNC_RECORDER_HPP_

#include "config.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace edge_vision {

struct EncodedPacket {
    uint64_t pts_mono_ns = 0;
    bool is_idr = false;
    bool is_audio = false;
    std::vector<uint8_t> data;
};

// Observable metrics for Step 2.3 (pre-record ring, bounded queue, FFmpeg mux, dual fsync).
struct RecorderStats {
    uint32_t queue_depth = 0;
    uint64_t dropped_frames = 0;
    uint64_t files_committed = 0;
    uint64_t file_fsync_count = 0;
    uint64_t dir_fsync_count = 0;
    uint64_t fsync_err_cnt = 0;
    uint64_t mux_err_cnt = 0;
    uint64_t tmp_cleaned_count = 0;
    uint32_t last_write_ms = 0;
    uint32_t max_write_ms = 0;
    uint32_t active_segment_idx = 0;
    bool ffmpeg_active = false;
    bool recording_active = false;
    bool audio_track_active = false;
    uint64_t video_frames_written = 0;
    uint64_t audio_frames_written = 0;
    uint64_t audio_packets_muxed = 0;
    uint64_t video_pts_regressions = 0;
    uint64_t audio_pts_regressions = 0;
    uint64_t pre_base_audio_dropped = 0;
    double max_splice_jump_ms = 0.0;
    double last_session_av_offset_ms = 0.0;
};

// IDR-aligned in-memory circular pre-record buffer (default 5 seconds).
// Protects TF/eMMC flash endurance by keeping idle pre-record strictly in RAM.
class PrerecordRing {
public:
    explicit PrerecordRing(int prerecord_seconds = 5, size_t max_packets = 600);

    void push(const EncodedPacket& pkt);
    // Returns IDR-aligned snapshot covering recent prerecord_seconds.
    // Always starts at a video IDR keyframe; returns empty if no IDR exists in buffer.
    std::vector<EncodedPacket> snapshot_idr_aligned() const;
    size_t packet_count() const;
    void clear();

private:
    uint64_t window_ns_;
    size_t max_packets_;
    mutable std::mutex mutex_;
    std::deque<EncodedPacket> packets_;
};

// Power-loss safe async alarm recorder (Step 2.3):
// - Maintains an in-memory IDR-aligned pre-record ring (default 5s) with zero idle disk writes.
// - On alarm trigger, splices pre-record (5s) + post-record (10s) on a dedicated I/O thread
//   via FFmpeg (libavformat) into fragmented MP4 (fMP4) or MPEG-TS (no hand-rolled muxer).
// - Bounded non-blocking queue isolates TF/SD card write jitter from the video/RTSP main loop.
// - Dual fsync durability: write to *.tmp -> close muxer -> fsync(file_fd) -> rename(tmp, final)
//   -> fsync(parent_dir_fd). Cleans orphaned *.tmp files on startup.
class AsyncRecorder {
public:
    using TsMirrorFn = std::function<void(const uint8_t*, size_t)>;

    explicit AsyncRecorder(const EdgeVisionConfig& cfg, TsMirrorFn mirror_cb = nullptr);
    ~AsyncRecorder();

    AsyncRecorder(const AsyncRecorder&) = delete;
    AsyncRecorder& operator=(const AsyncRecorder&) = delete;

    // Must be called before start() (or before first alarm) when codec/resolution/extradata
    // are finalized (e.g., after V4L2/MPP initialization).
    void set_video_params(VideoCodec codec, int width, int height,
                          const std::vector<uint8_t>& codec_header);

    bool start();
    void stop();

    // Non-blocking ingest from encode path: always updates in-memory PrerecordRing;
    // enqueues to disk I/O thread only while an alarm recording session is active.
    // Returns false and increments dropped_frames when bounded disk queue is full.
    bool enqueue_nonblocking(EncodedPacket pkt);

    // Triggers (or extends) an alarm pre-record + post-record session.
    void on_alarm_trigger(uint64_t event_id, uint64_t trigger_mono_ns);

    // Convenience wrapper compatible with earlier pipeline call sites.
    void trigger_alarm_flush();

    RecorderStats stats() const;
    std::string last_committed_file() const;

    uint32_t queue_depth() const { return queue_depth_.load(std::memory_order_relaxed); }
    uint64_t dropped_frames() const { return dropped_frames_.load(std::memory_order_relaxed); }
    uint64_t file_fsync_count() const { return file_fsync_count_.load(std::memory_order_relaxed); }
    uint64_t dir_fsync_count() const { return dir_fsync_count_.load(std::memory_order_relaxed); }
    uint64_t fsync_err_cnt() const { return fsync_err_cnt_.load(std::memory_order_relaxed); }
    uint64_t files_committed() const { return files_committed_.load(std::memory_order_relaxed); }
    uint32_t active_segment_idx() const { return active_segment_idx_.load(std::memory_order_relaxed); }
    bool is_enabled() const { return enabled_; }
    bool is_recording() const { return recording_active_.load(std::memory_order_acquire); }

private:
    struct MuxSession;

    bool cleanup_stale_tmp_files();
    bool fsync_file_path(const std::string& path);
    bool fsync_parent_dir();
    void enforce_retention_quota();

    bool open_mux_session(MuxSession& sess, uint64_t event_id, uint32_t seq_idx,
                          const EncodedPacket* first_video_pkt);
    bool write_mux_packet(MuxSession& sess, const EncodedPacket& pkt);
    bool encode_and_mux_audio_frame(MuxSession& sess, const int16_t* samples,
                                    int nb_samples, int64_t pts_samples);
    void flush_audio_encoder(MuxSession& sess);
    void release_mux_resources(MuxSession& sess);
    bool finalize_mux_session(MuxSession& sess);
    void abort_mux_session(MuxSession& sess);

    void io_loop();

    bool enabled_;
    RecordFormat format_;
    std::string record_dir_;
    int pool_files_;
    uint64_t fdatasync_ns_;
    size_t queue_capacity_;
    uint64_t postrecord_ns_;
    PrerecordRing prerecord_;
    TsMirrorFn mirror_cb_;

    mutable std::mutex meta_mutex_;
    VideoCodec codec_ = VideoCodec::H264;
    int width_ = 1920;
    int height_ = 1080;
    int fps_ = 25;
    bool audio_enabled_ = true;
    uint32_t audio_sample_rate_ = 16000;
    uint32_t audio_channels_ = 1;
    uint32_t audio_period_frames_ = 320;
    std::vector<uint8_t> codec_header_;
    std::string last_committed_file_;

    mutable std::mutex q_mutex_;
    std::condition_variable q_cv_;
    std::deque<EncodedPacket> queue_;
    bool pending_alarm_ = false;
    uint64_t pending_alarm_id_ = 0;
    uint64_t pending_alarm_mono_ns_ = 0;
    uint64_t auto_alarm_seq_ = 0;

    std::atomic<bool> stop_flag_{false};
    std::atomic<bool> recording_active_{false};
    std::thread io_thread_;

    std::atomic<uint32_t> queue_depth_{0};
    std::atomic<uint64_t> dropped_frames_{0};
    std::atomic<uint64_t> files_committed_{0};
    std::atomic<uint64_t> file_fsync_count_{0};
    std::atomic<uint64_t> dir_fsync_count_{0};
    std::atomic<uint64_t> fsync_err_cnt_{0};
    std::atomic<uint64_t> mux_err_cnt_{0};
    std::atomic<uint64_t> tmp_cleaned_count_{0};
    std::atomic<uint32_t> last_write_ms_{0};
    std::atomic<uint32_t> max_write_ms_{0};
    std::atomic<uint32_t> active_segment_idx_{0};
    std::atomic<bool> audio_track_active_{false};
    std::atomic<uint64_t> video_frames_written_{0};
    std::atomic<uint64_t> audio_frames_written_{0};
    std::atomic<uint64_t> audio_packets_muxed_{0};
    std::atomic<uint64_t> video_pts_regressions_{0};
    std::atomic<uint64_t> audio_pts_regressions_{0};
    std::atomic<uint64_t> pre_base_audio_dropped_{0};
    std::atomic<uint64_t> max_splice_jump_us_{0};
    std::atomic<int64_t> last_session_av_offset_us_{0};
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_ASYNC_RECORDER_HPP_
