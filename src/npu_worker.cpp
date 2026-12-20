#include "npu_worker.hpp"

#include <chrono>
#include <cmath>
#include <utility>

namespace edge_vision {

namespace {
uint64_t steady_us() {
    auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(now).count());
}
} // namespace

void LatestFrameMailbox::submit_nonblocking(DmaBufRef frame) {
    if (!frame) return;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (slot_) {
            // Immediately decrement refcount (-1) and return evicted DMA-BUF to
            // pool/driver INSIDE the lock (lock order: mailbox -> pool, acyclic).
            slot_.reset();
            dropped_frames_.fetch_add(1, std::memory_order_relaxed);
        }
        slot_ = std::move(frame);
        submitted_frames_.fetch_add(1, std::memory_order_relaxed);
    }
    cv_.notify_one();
}

DmaBufRef LatestFrameMailbox::wait_take(const std::atomic<bool>& stop_flag) {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock, [&] { return static_cast<bool>(slot_) || stop_flag.load(std::memory_order_acquire); });
    if (stop_flag.load(std::memory_order_acquire) && !slot_) {
        return DmaBufRef{};
    }
    return std::move(slot_);
}

DmaBufRef LatestFrameMailbox::try_take() {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::move(slot_);
}

void LatestFrameMailbox::wake_all() {
    cv_.notify_all();
}

NpuWorker::NpuWorker(bool enabled, InferFn custom_infer)
    : enabled_(enabled), infer_fn_(std::move(custom_infer)) {}

NpuWorker::~NpuWorker() {
    stop();
}

void NpuWorker::start() {
    if (!enabled_ || thread_.joinable()) return;
    stop_flag_.store(false, std::memory_order_release);
    thread_ = std::thread(&NpuWorker::worker_loop, this);
}

void NpuWorker::stop() {
    stop_flag_.store(true, std::memory_order_release);
    mailbox_.wake_all();
    if (thread_.joinable()) thread_.join();
}

void NpuWorker::submit_frame_nonblocking(DmaBufRef frame) {
    if (!enabled_) return;
    mailbox_.submit_nonblocking(std::move(frame));
}

std::vector<TrackedObject> NpuWorker::latest_tracks() const {
    std::lock_guard<std::mutex> lock(tracks_mutex_);
    return latest_tracks_;
}

std::vector<DetectionBox> NpuWorker::default_infer(const DmaBufFrame& frame) {
#ifdef HAVE_RKNN
    // RK3576 dual-core NPU hook: rknn_inputs_set (via DMA-BUF fd zero-copy)
    // -> rknn_run() -> YOLO postprocess.
    (void)frame;
    return {};
#else
    // Deterministic host simulation: periodic target entry/exit so ROI/FSM
    // transitions are exercised end-to-end without hardware.
    std::vector<DetectionBox> out;
    uint64_t phase = frame.seq() % 80;
    if (phase >= 10 && phase < 55) {
        float t = static_cast<float>(phase - 10);
        DetectionBox b;
        b.x = 200.0f + t * 14.0f;
        b.y = 180.0f + 40.0f * std::sin(t * 0.12f);
        b.w = 180.0f;
        b.h = 320.0f;
        b.score = 0.88f;
        b.class_id = 0;
        out.push_back(b);

        if (phase >= 25 && phase < 45) {
            DetectionBox b2;
            b2.x = 260.0f + t * 13.5f; // intentionally overlapping for IoU merge test
            b2.y = 200.0f + 35.0f * std::sin(t * 0.12f);
            b2.w = 160.0f;
            b2.h = 280.0f;
            b2.score = 0.79f;
            b2.class_id = 0;
            out.push_back(b2);
        }
    }
    return out;
#endif
}

void NpuWorker::worker_loop() {
    while (!stop_flag_.load(std::memory_order_acquire)) {
        DmaBufRef frame = mailbox_.wait_take(stop_flag_);
        if (!frame) continue;

        uint64_t t0 = steady_us();
        std::vector<DetectionBox> dets;
        try {
            dets = infer_fn_ ? infer_fn_(*frame.get()) : default_infer(*frame.get());
            infer_ok_count_.fetch_add(1, std::memory_order_relaxed);
        } catch (...) {
            infer_err_count_.fetch_add(1, std::memory_order_relaxed);
        }
        uint64_t t1 = steady_us();
        last_infer_us_.store(static_cast<uint32_t>(t1 - t0), std::memory_order_relaxed);

        auto tracks = tracker_.update(dets);
        {
            std::lock_guard<std::mutex> lock(tracks_mutex_);
            latest_tracks_ = std::move(tracks);
        }
        // DmaBufRef releases automatically here, returning DMA-BUF to pool.
    }
}

} // namespace edge_vision
