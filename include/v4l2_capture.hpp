#ifndef RK3576_EDGE_VISION_V4L2_CAPTURE_HPP_
#define RK3576_EDGE_VISION_V4L2_CAPTURE_HPP_

#include "dmabuf_frame.hpp"

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace edge_vision {

struct V4L2CaptureStats {
    uint64_t dqbuf_ok = 0;
    uint64_t dqbuf_timeout = 0;
    uint64_t dqbuf_err = 0;
    uint64_t qbuf_ok = 0;
    uint64_t qbuf_err = 0;
    uint32_t buffer_count = 0;
    uint32_t in_flight = 0;
};

// Zero-copy V4L2 multiplanar (MPLANE) camera capture for RK3576 rkisp_mainpath.
// Allocates MMAP buffers in driver, exports each slot as a DMA-BUF fd via
// VIDIOC_EXPBUF, and wraps each slot in DmaBufFrame with an atomic refcount
// reclaimer that automatically re-queues the buffer via VIDIOC_QBUF when the
// last downstream consumer (RGA / MPP / NPU) drops its DmaBufRef.
class V4L2Capture {
public:
    V4L2Capture() = default;
    ~V4L2Capture();

    V4L2Capture(const V4L2Capture&) = delete;
    V4L2Capture& operator=(const V4L2Capture&) = delete;

    // Opens device, configures NV12 MPLANE format, allocates >= 6 buffers,
    // exports DMA-BUF fds, queues all buffers, and starts streaming.
    bool start(const std::string& device_path, int width, int height,
               int buffer_count, std::string* err_out = nullptr);

    // Stops streaming (VIDIOC_STREAMOFF), closes all exported DMA-BUF fds and
    // the video device fd. Call after downstream consumers have released frames.
    void stop();

    // Polls and dequeues one frame (up to timeout_ms). Returns empty DmaBufRef
    // on timeout or error. Returned frame holds ref_count == 1; dropping all
    // DmaBufRef copies automatically re-queues the slot back to V4L2.
    DmaBufRef capture_frame(uint64_t seq, int timeout_ms = 200);

    bool is_running() const { return running_.load(std::memory_order_acquire); }
    int actual_width() const { return actual_width_; }
    int actual_height() const { return actual_height_; }
    uint32_t hor_stride() const { return hor_stride_; }
    uint32_t ver_stride() const { return ver_stride_; }
    uint32_t pixel_format() const { return pixel_format_; }
    size_t buffer_count() const { return frames_.size(); }
    const std::string& device_path() const { return device_path_; }
    V4L2CaptureStats stats() const;

private:
    bool queue_buffer_locked(uint32_t index);
    void on_frame_released(DmaBufFrame* frame);

    std::string device_path_;
    int video_fd_ = -1;
    int actual_width_ = 0;
    int actual_height_ = 0;
    uint32_t hor_stride_ = 0;
    uint32_t ver_stride_ = 0;
    uint32_t pixel_format_ = 0;
    uint32_t num_planes_ = 1;
    size_t plane0_size_ = 0;

    std::vector<int> dmabuf_fds_;
    std::vector<std::unique_ptr<DmaBufFrame>> frames_;

    mutable std::mutex io_mutex_;
    std::atomic<bool> running_{false};
    std::atomic<uint64_t> dqbuf_ok_{0};
    std::atomic<uint64_t> dqbuf_timeout_{0};
    std::atomic<uint64_t> dqbuf_err_{0};
    std::atomic<uint64_t> qbuf_ok_{0};
    std::atomic<uint64_t> qbuf_err_{0};
    std::atomic<uint32_t> in_flight_{0};
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_V4L2_CAPTURE_HPP_
