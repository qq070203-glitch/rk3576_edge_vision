#ifndef RK3576_EDGE_VISION_DMABUF_FRAME_HPP_
#define RK3576_EDGE_VISION_DMABUF_FRAME_HPP_

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace edge_vision {

class DmaBufPool;
class V4L2Capture;

// Sidecar overlay metadata passed to RTSP/player or hardware OSD instead of
// mutating DMA-BUF pixels on the CPU.
struct OverlayBoxMeta {
    int track_id = -1;
    int x = 0;
    int y = 0;
    int w = 0;
    int h = 0;
    float score = 0.0f;
    std::string label;
};

struct OverlayMetadata {
    uint64_t frame_seq = 0;
    uint64_t pts_mono_ns = 0;
    std::vector<OverlayBoxMeta> boxes;
};

// Zero-copy DMA-BUF descriptor with atomic reference counting.
// Intentionally exposes NO mutable CPU pixel pointer to forbid CPU draw-box /
// OSD writes directly into DMA-BUF memory.
class DmaBufFrame {
public:
    using ReclaimFn = std::function<void(DmaBufFrame*)>;

    DmaBufFrame(uint32_t slot_id, int dma_fd, int width, int height,
                uint32_t fourcc, size_t byte_size, DmaBufPool* owner,
                uint32_t hor_stride = 0, uint32_t ver_stride = 0);

    DmaBufFrame(uint32_t slot_id, int dma_fd, int width, int height,
                uint32_t fourcc, size_t byte_size, ReclaimFn reclaimer,
                uint32_t hor_stride = 0, uint32_t ver_stride = 0);

    // Non-copyable / non-movable (managed by DmaBufPool / V4L2Capture + DmaBufRef)
    DmaBufFrame(const DmaBufFrame&) = delete;
    DmaBufFrame& operator=(const DmaBufFrame&) = delete;

    // Metadata accessors (hardware RGA / MPP / RKNN consume dma_fd() only)
    uint32_t slot_id() const { return slot_id_; }
    int dma_fd() const { return dma_fd_; }
    int width() const { return width_; }
    int height() const { return height_; }
    uint32_t hor_stride() const { return hor_stride_; }
    uint32_t ver_stride() const { return ver_stride_; }
    uint32_t fourcc() const { return fourcc_; }
    size_t byte_size() const { return byte_size_; }

    uint64_t seq() const { return seq_; }
    uint64_t pts_mono_ns() const { return pts_mono_ns_; }
    void set_frame_info(uint64_t seq, uint64_t pts_mono_ns) {
        seq_ = seq;
        pts_mono_ns_ = pts_mono_ns;
    }

    bool is_cpu_pixel_write_allowed() const { return false; }

    // Reference counting
    int ref_count() const { return ref_count_.load(std::memory_order_acquire); }
    void retain();
    void release();

private:
    friend class DmaBufPool;
    friend class V4L2Capture;
    void reset_for_acquire(uint64_t seq, uint64_t pts_mono_ns);

    uint32_t slot_id_;
    int dma_fd_;
    int width_;
    int height_;
    uint32_t hor_stride_;
    uint32_t ver_stride_;
    uint32_t fourcc_;
    size_t byte_size_;
    uint64_t seq_ = 0;
    uint64_t pts_mono_ns_ = 0;
    DmaBufPool* owner_ = nullptr;
    ReclaimFn reclaimer_;
    std::atomic<int> ref_count_{0};
};

// RAII smart handle for DmaBufFrame reference counting.
class DmaBufRef {
public:
    DmaBufRef() = default;
    explicit DmaBufRef(DmaBufFrame* frame, bool already_retained = false) : frame_(frame) {
        if (frame_ && !already_retained) frame_->retain();
    }
    DmaBufRef(const DmaBufRef& other) : frame_(other.frame_) {
        if (frame_) frame_->retain();
    }
    DmaBufRef& operator=(const DmaBufRef& other) {
        if (this != &other) {
            reset();
            frame_ = other.frame_;
            if (frame_) frame_->retain();
        }
        return *this;
    }
    DmaBufRef(DmaBufRef&& other) noexcept : frame_(other.frame_) {
        other.frame_ = nullptr;
    }
    DmaBufRef& operator=(DmaBufRef&& other) noexcept {
        if (this != &other) {
            reset();
            frame_ = other.frame_;
            other.frame_ = nullptr;
        }
        return *this;
    }
    ~DmaBufRef() { reset(); }

    void reset() {
        if (frame_) {
            DmaBufFrame* f = frame_;
            frame_ = nullptr;
            f->release();
        }
    }

    DmaBufFrame* get() const { return frame_; }
    DmaBufFrame* operator->() const { return frame_; }
    DmaBufFrame& operator*() const { return *frame_; }
    explicit operator bool() const { return frame_ != nullptr; }

private:
    DmaBufFrame* frame_ = nullptr;
};

class DmaBufPool {
public:
    static constexpr size_t kMinBufferPoolDepth = 6;

    DmaBufPool(size_t capacity, int width, int height, uint32_t fourcc = 0x3231564E /* NV12 */);
    ~DmaBufPool();

    DmaBufRef acquire(uint64_t seq, uint64_t pts_mono_ns);
    size_t capacity() const { return frames_.size(); }
    size_t free_count() const;
    uint64_t total_acquired() const { return total_acquired_.load(std::memory_order_relaxed); }
    uint64_t total_reclaimed() const { return total_reclaimed_.load(std::memory_order_relaxed); }
    uint64_t acquire_exhausted_count() const { return exhausted_count_.load(std::memory_order_relaxed); }

private:
    friend class DmaBufFrame;
    void recycle(DmaBufFrame* frame);

    std::vector<std::unique_ptr<DmaBufFrame>> frames_;
    mutable std::mutex mutex_;
    std::vector<DmaBufFrame*> free_list_;
    std::atomic<uint64_t> total_acquired_{0};
    std::atomic<uint64_t> total_reclaimed_{0};
    std::atomic<uint64_t> exhausted_count_{0};
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_DMABUF_FRAME_HPP_
