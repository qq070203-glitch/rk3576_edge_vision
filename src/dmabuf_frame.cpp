#include "dmabuf_frame.hpp"

#include <cassert>

namespace edge_vision {

DmaBufFrame::DmaBufFrame(uint32_t slot_id, int dma_fd, int width, int height,
                         uint32_t fourcc, size_t byte_size, DmaBufPool* owner,
                         uint32_t hor_stride, uint32_t ver_stride)
    : slot_id_(slot_id),
      dma_fd_(dma_fd),
      width_(width),
      height_(height),
      hor_stride_(hor_stride > 0 ? hor_stride : static_cast<uint32_t>(width)),
      ver_stride_(ver_stride > 0 ? ver_stride : static_cast<uint32_t>(height)),
      fourcc_(fourcc),
      byte_size_(byte_size),
      owner_(owner) {}

DmaBufFrame::DmaBufFrame(uint32_t slot_id, int dma_fd, int width, int height,
                         uint32_t fourcc, size_t byte_size, ReclaimFn reclaimer,
                         uint32_t hor_stride, uint32_t ver_stride)
    : slot_id_(slot_id),
      dma_fd_(dma_fd),
      width_(width),
      height_(height),
      hor_stride_(hor_stride > 0 ? hor_stride : static_cast<uint32_t>(width)),
      ver_stride_(ver_stride > 0 ? ver_stride : static_cast<uint32_t>(height)),
      fourcc_(fourcc),
      byte_size_(byte_size),
      owner_(nullptr),
      reclaimer_(std::move(reclaimer)) {}

void DmaBufFrame::reset_for_acquire(uint64_t seq, uint64_t pts_mono_ns) {
    seq_ = seq;
    pts_mono_ns_ = pts_mono_ns;
    ref_count_.store(1, std::memory_order_release);
}

void DmaBufFrame::retain() {
    ref_count_.fetch_add(1, std::memory_order_acq_rel);
}

void DmaBufFrame::release() {
    int prev = ref_count_.fetch_sub(1, std::memory_order_acq_rel);
    assert(prev >= 1 && "DmaBufFrame double release detected");
    if (prev == 1) {
        if (reclaimer_) {
            reclaimer_(this);
        } else if (owner_) {
            owner_->recycle(this);
        }
    }
}

DmaBufPool::DmaBufPool(size_t capacity, int width, int height, uint32_t fourcc) {
    if (capacity < kMinBufferPoolDepth) {
        capacity = kMinBufferPoolDepth;
    }
    size_t nv12_bytes = static_cast<size_t>(width) * static_cast<size_t>(height) * 3 / 2;
    frames_.reserve(capacity);
    free_list_.reserve(capacity);
    for (size_t i = 0; i < capacity; ++i) {
        // On RK3576 board, V4L2 VIDIOC_EXPBUF populates a real DMA-BUF fd.
        // On host mock mode, use a negative synthetic identifier (-100 - i) so
        // no real fd is leaked or accidentally read/written by CPU.
        int synthetic_fd = -100 - static_cast<int>(i);
        auto frame = std::make_unique<DmaBufFrame>(
            static_cast<uint32_t>(i), synthetic_fd, width, height, fourcc, nv12_bytes, this);
        free_list_.push_back(frame.get());
        frames_.push_back(std::move(frame));
    }
}

DmaBufPool::~DmaBufPool() = default;

DmaBufRef DmaBufPool::acquire(uint64_t seq, uint64_t pts_mono_ns) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (free_list_.empty()) {
        exhausted_count_.fetch_add(1, std::memory_order_relaxed);
        return DmaBufRef{};
    }
    DmaBufFrame* f = free_list_.back();
    free_list_.pop_back();
    f->reset_for_acquire(seq, pts_mono_ns);
    total_acquired_.fetch_add(1, std::memory_order_relaxed);
    return DmaBufRef(f, /*already_retained=*/true);
}

void DmaBufPool::recycle(DmaBufFrame* frame) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        free_list_.push_back(frame);
    }
    total_reclaimed_.fetch_add(1, std::memory_order_relaxed);
}

size_t DmaBufPool::free_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return free_list_.size();
}

} // namespace edge_vision
