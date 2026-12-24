#ifndef RK3576_EDGE_VISION_NPU_WORKER_HPP_
#define RK3576_EDGE_VISION_NPU_WORKER_HPP_

#include "dmabuf_frame.hpp"
#include "ipc_schema.h"
#include "latency_tracker.hpp"
#include "tracker.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace edge_vision {

// Standardized per-frame detection result reserved for Step 2.2 (ByteTrack + dynamic ROI).
struct DetectionResult {
    uint64_t frame_seq = 0;
    uint64_t pts_mono_ns = 0;
    uint32_t infer_us = 0;
    int core_id = -1;
    int src_width = 0;
    int src_height = 0;
    std::vector<DetectionBox> boxes;
};

// Observable NPU pool metrics (CLOCK_MONOTONIC based).
struct NpuStats {
    float rknn_in_fps = 0.0f;       // Actual completed NPU inference throughput (FPS)
    uint64_t rknn_drop_cnt = 0;     // Single-slot overwrite drop count
    float rknn_p99_ms = 0.0f;       // Inference latency P99 (ms, CLOCK_MONOTONIC)
    uint32_t last_infer_us = 0;
    uint32_t p50_infer_us = 0;
    uint32_t p95_infer_us = 0;
    uint32_t p99_infer_us = 0;
    uint64_t submitted_frames = 0;
    uint64_t infer_ok_count = 0;
    uint64_t infer_err_count = 0;
    uint32_t active_cores = 0;
    uint64_t core_infer_counts[2] = {0, 0};
    bool rknn_hw_active = false;
};

struct NpuPoolConfig {
    bool enabled = true;
    int num_cores = 2; // RK3576 dual-core NPU (Core 0 + Core 1)
    std::string model_path = "/home/pi/models/yolov8n-rk3576-i8/yolov8n.rknn";
    float conf_thresh = 0.25f;
    float nms_thresh = 0.45f;
};

// Single-slot "drop-old, keep-new" mailbox for zero-blocking NPU dispatch.
// Main capture/encode/stream thread NEVER blocks waiting on NPU inference.
// Lock hygiene: evicted DmaBufRef is ALWAYS released OUTSIDE mutex_ so
// DmaBufPool::recycle / V4L2 VIDIOC_QBUF never nests under mailbox mutex_.
class LatestFrameMailbox {
public:
    // Non-blocking submit: replaces any unconsumed older frame (releasing its
    // DMA-BUF ref outside the lock) and increments dropped_frames_.
    void submit_nonblocking(DmaBufRef frame);

    // Worker waits for a new frame (or stop signal). Returns empty ref on stop.
    DmaBufRef wait_take(const std::atomic<bool>& stop_flag);

    // Non-blocking take (for unit testing / polling).
    DmaBufRef try_take();

    // Drain any unconsumed slot on shutdown (releases DmaBufRef outside lock).
    void clear();

    void wake_all();
    uint64_t dropped_frames() const { return dropped_frames_.load(std::memory_order_relaxed); }
    uint64_t submitted_frames() const { return submitted_frames_.load(std::memory_order_relaxed); }

private:
    std::mutex mutex_;
    std::condition_variable cv_;
    DmaBufRef slot_;
    std::atomic<uint64_t> dropped_frames_{0};
    std::atomic<uint64_t> submitted_frames_{0};
};

class NpuWorker {
public:
    static constexpr int kMaxNpuCores = 2;
    using InferFn = std::function<std::vector<DetectionBox>(const DmaBufFrame&)>;

    explicit NpuWorker(bool enabled, InferFn custom_infer = nullptr, int num_cores = kMaxNpuCores);
    explicit NpuWorker(const NpuPoolConfig& cfg, InferFn custom_infer = nullptr);
    ~NpuWorker();

    NpuWorker(const NpuWorker&) = delete;
    NpuWorker& operator=(const NpuWorker&) = delete;

    void start();
    void stop();

    // Called from main video pipeline: O(1), strictly non-blocking (single-slot overwrite).
    bool try_push(DmaBufRef frame);
    void submit_frame_nonblocking(DmaBufRef frame);

    // Standardized latest detection result (reserved for Step 2.2 ByteTrack).
    DetectionResult latest_detection() const;

    // Snapshot of latest tracked objects for ROI / FSM / OverlayMetadata.
    std::vector<TrackedObject> latest_tracks() const;

    // Observable statistics & latency snapshot.
    NpuStats stats() const;
    IpcNodeLatency latency_snapshot() const;

    uint32_t last_infer_us() const { return last_infer_us_.load(std::memory_order_relaxed); }
    uint64_t dropped_frames() const { return mailbox_.dropped_frames(); }
    uint64_t infer_ok_count() const { return infer_ok_count_.load(std::memory_order_relaxed); }
    uint64_t infer_err_count() const { return infer_err_count_.load(std::memory_order_relaxed); }
    bool is_enabled() const { return cfg_.enabled; }

private:
    struct CoreContext;

    void worker_loop(int core_idx);
    std::vector<DetectionBox> mock_infer(const DmaBufFrame& frame) const;
    bool init_hw_contexts();
    void destroy_hw_contexts();
    std::vector<DetectionBox> run_hw_infer(CoreContext& core, const DmaBufFrame& frame, bool* ok_out);

    NpuPoolConfig cfg_;
    InferFn infer_fn_;
    LatestFrameMailbox mailbox_;
    SimpleTracker tracker_;

    std::atomic<bool> stop_flag_{false};
    std::vector<std::thread> threads_;
    std::vector<std::unique_ptr<CoreContext>> cores_;
    std::atomic<bool> rknn_hw_active_{false};

    // Leaf lock 1: protects latest_detection_, latest_tracks_, tracker_
    mutable std::mutex result_mutex_;
    DetectionResult latest_detection_;
    std::vector<TrackedObject> latest_tracks_;

    // Leaf lock 2: protects infer_latency_ and sliding FPS window
    mutable std::mutex stats_mutex_;
    RollingLatency infer_latency_{128};
    uint64_t fps_window_start_ns_ = 0;
    uint64_t fps_window_frames_ = 0;
    float rknn_in_fps_ = 0.0f;

    std::atomic<uint32_t> last_infer_us_{0};
    std::atomic<uint64_t> infer_ok_count_{0};
    std::atomic<uint64_t> infer_err_count_{0};
    std::atomic<uint64_t> core_infer_counts_[kMaxNpuCores]{{0}, {0}};
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_NPU_WORKER_HPP_
