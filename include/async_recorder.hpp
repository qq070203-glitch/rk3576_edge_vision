#ifndef RK3576_EDGE_VISION_ASYNC_RECORDER_HPP_
#define RK3576_EDGE_VISION_ASYNC_RECORDER_HPP_

#include "config.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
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

// 5-second IDR-aligned in-memory circular pre-record buffer.
class PrerecordRing {
public:
    explicit PrerecordRing(int prerecord_seconds = 5);

    void push(const EncodedPacket& pkt);
    // Returns IDR-aligned snapshot covering recent prerecord_seconds.
    std::vector<EncodedPacket> snapshot_idr_aligned() const;
    size_t packet_count() const;

private:
    uint64_t window_ns_;
    mutable std::mutex mutex_;
    std::deque<EncodedPacket> packets_;
};

// Power-loss safe async recorder:
// - Dedicated disk I/O thread fed by bounded queue (drops frames instead of blocking stream).
// - Fixed-size pre-allocated file pool (posix_fallocate / fallback ftruncate) with circular reuse.
// - Parent directory fsync(dir_fd) on segment creation/rotation.
// - fdatasync(seg_fd) every fdatasync_sec (default 2s) strictly inside I/O thread.
// - Lightweight 188-byte MPEG-TS packetizer on host (HAVE_FFMPEG hook for board libavformat fMP4/TS).
class AsyncRecorder {
public:
    using TsMirrorFn = std::function<void(const uint8_t*, size_t)>;

    explicit AsyncRecorder(const EdgeVisionConfig& cfg, TsMirrorFn mirror_cb = nullptr);
    ~AsyncRecorder();

    bool start();
    void stop();

    // Non-blocking enqueue from encoder/stream path. Drops oldest/incoming when full.
    bool enqueue_nonblocking(EncodedPacket pkt);
    void trigger_alarm_flush();

    uint32_t queue_depth() const { return queue_depth_.load(std::memory_order_relaxed); }
    uint64_t dropped_frames() const { return dropped_frames_.load(std::memory_order_relaxed); }
    uint64_t fdatasync_count() const { return fdatasync_count_.load(std::memory_order_relaxed); }
    uint32_t active_segment_idx() const { return active_segment_idx_.load(std::memory_order_relaxed); }
    uint64_t dir_fsync_count() const { return dir_fsync_count_.load(std::memory_order_relaxed); }
    bool is_enabled() const { return enabled_; }

private:
    bool init_file_pool();
    bool open_segment(size_t idx);
    void fsync_parent_dir();
    void write_ts_headers(int fd, uint64_t* bytes_written);
    void write_packet_as_ts(int fd, const EncodedPacket& pkt, uint64_t* bytes_written);
    void io_loop();

    bool enabled_;
    std::string record_dir_;
    int pool_files_;
    uint64_t file_size_bytes_;
    uint64_t fdatasync_ns_;
    size_t queue_capacity_;
    PrerecordRing prerecord_;
    TsMirrorFn mirror_cb_;

    std::vector<std::string> pool_paths_;
    int active_fd_ = -1;
    uint64_t active_bytes_written_ = 0;
    uint8_t ts_cc_video_ = 0;
    uint8_t ts_cc_audio_ = 0;

    mutable std::mutex q_mutex_;
    std::condition_variable q_cv_;
    std::deque<EncodedPacket> queue_;
    std::atomic<bool> stop_flag_{false};
    std::atomic<bool> alarm_flush_pending_{false};
    std::thread io_thread_;

    std::atomic<uint32_t> queue_depth_{0};
    std::atomic<uint64_t> dropped_frames_{0};
    std::atomic<uint64_t> fdatasync_count_{0};
    std::atomic<uint64_t> dir_fsync_count_{0};
    std::atomic<uint32_t> active_segment_idx_{0};
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_ASYNC_RECORDER_HPP_
