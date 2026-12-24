#ifndef RK3576_EDGE_VISION_PIPELINE_HPP_
#define RK3576_EDGE_VISION_PIPELINE_HPP_

#include "async_recorder.hpp"
#include "audio_capture.hpp"
#include "audio_jitter_buffer.hpp"
#include "av_sync.hpp"
#include "config.hpp"
#include "dmabuf_frame.hpp"
#include "ipc_client.hpp"
#include "latency_tracker.hpp"
#include "mpp_encoder.hpp"
#include "npu_worker.hpp"
#include "rga_preprocess.hpp"
#include "roi_fsm.hpp"
#include "v4l2_capture.hpp"
#include "zlm_streamer.hpp"

#include <atomic>
#include <memory>
#include <string>

namespace edge_vision {

class EdgeVisionPipeline {
public:
    explicit EdgeVisionPipeline(const EdgeVisionConfig& cfg);
    ~EdgeVisionPipeline();

    // Runs pipeline for duration_sec (0 = until stop requested / SIGTERM).
    int run(int duration_sec = 0, bool force_self_test = false);
    void request_stop() { stop_flag_.store(true, std::memory_order_release); }

    // Lightweight alarm pre-record trigger hook reserved for Step 2.3 (no libavformat).
    void set_alarm_event_callback(AlarmEventCallback cb) { alarm_event_cb_ = std::move(cb); }
    RoiControllerStats roi_stats() const {
        return roi_ctrl_ ? roi_ctrl_->stats() : RoiControllerStats{};
    }
    RecorderStats recorder_stats() const { return recorder_.stats(); }
    AvSyncStats av_sync_stats() const { return av_sync_.stats(); }
    AudioJitterStats audio_jitter_stats() const { return audio_jb_.stats(); }

private:
    void read_proc_stats(uint32_t* rss_kb, uint32_t* open_fds, float* temp_c) const;

    EdgeVisionConfig cfg_;
    DmaBufPool dmabuf_pool_;
    V4L2Capture v4l2_capture_;
    bool use_v4l2_ = false;
    MppEncoder mpp_encoder_;
    bool use_mpp_ = false;
    RgaPreprocessor rga_;
    bool rga_ok_ = false;
    ZlmStreamer zlm_streamer_;
    bool use_zlm_ = false;
    IpcClient ipc_;
    NpuWorker npu_worker_;
    ByteTrackAdapter byte_tracker_;
    std::unique_ptr<RoiController> roi_ctrl_;
    EventBitrateFsm fsm_;
    AlarmEventCallback alarm_event_cb_;
    AsyncRecorder recorder_;
    AvSyncController av_sync_;
    AudioJitterBuffer audio_jb_;
    SyncedAudioOutput audio_sync_out_;
    AudioCapture audio_;
    FiveNodeLatencyTracker latency_;

    std::atomic<bool> stop_flag_{false};
    std::atomic<uint64_t> audio_frames_seen_{0};
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_PIPELINE_HPP_
