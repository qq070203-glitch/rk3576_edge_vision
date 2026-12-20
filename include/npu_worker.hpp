#ifndef RK3576_EDGE_VISION_NPU_WORKER_HPP_
#define RK3576_EDGE_VISION_NPU_WORKER_HPP_

#include "dmabuf_frame.hpp"
#include "tracker.hpp"

#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace edge_vision {

// Single-slot "drop-old, keep-new" mailbox for zero-blocking NPU dispatch.
// Main capture/encode/stream thread NEVER blocks waiting on NPU inference.
class LatestFrameMailbox {
public:
    // Non-blocking submit: replaces any unconsumed older frame (releasing its
    // DMA-BUF ref immediately) and increments dropped_frames_.
    void submit_nonblocking(DmaBufRef frame);

    // Worker waits for a new frame (or stop signal). Returns empty ref on stop.
    DmaBufRef wait_take(const std::atomic<bool>& stop_flag);

    // Non-blocking take (for unit testing / polling).
    DmaBufRef try_take();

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
    using InferFn = std::function<std::vector<DetectionBox>(const DmaBufFrame&)>;

    explicit NpuWorker(bool enabled, InferFn custom_infer = nullptr);
    ~NpuWorker();

    void start();
    void stop();

    // Called from main video pipeline: O(1), strictly non-blocking.
    void submit_frame_nonblocking(DmaBufRef frame);

    // Snapshot of latest tracked objects for ROI / FSM / OverlayMetadata.
    std::vector<TrackedObject> latest_tracks() const;
    uint32_t last_infer_us() const { return last_infer_us_.load(std::memory_order_relaxed); }
    uint64_t dropped_frames() const { return mailbox_.dropped_frames(); }
    uint64_t infer_ok_count() const { return infer_ok_count_.load(std::memory_order_relaxed); }
    uint64_t infer_err_count() const { return infer_err_count_.load(std::memory_order_relaxed); }
    bool is_enabled() const { return enabled_; }

private:
    void worker_loop();
    std::vector<DetectionBox> default_infer(const DmaBufFrame& frame);

    bool enabled_;
    InferFn infer_fn_;
    LatestFrameMailbox mailbox_;
    SimpleTracker tracker_;

    std::atomic<bool> stop_flag_{false};
    std::thread thread_;

    mutable std::mutex tracks_mutex_;
    std::vector<TrackedObject> latest_tracks_;

    std::atomic<uint32_t> last_infer_us_{0};
    std::atomic<uint64_t> infer_ok_count_{0};
    std::atomic<uint64_t> infer_err_count_{0};
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_NPU_WORKER_HPP_
