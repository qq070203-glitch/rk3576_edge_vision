#ifndef RK3576_EDGE_VISION_RGA_PREPROCESS_HPP_
#define RK3576_EDGE_VISION_RGA_PREPROCESS_HPP_

#include "dmabuf_frame.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace edge_vision {

// Hardware RGA 2D zero-copy preprocessor for RK3576.
// Converts/scales V4L2 NV12 DMA-BUF frames in hardware (e.g. 1080p NV12 -> 640x640 RGB888
// for RKNN NPU, or NV12 -> NV12 resize). Compiles cleanly as a stub without HAVE_RK_RGA.
class RgaPreprocessor {
public:
    RgaPreprocessor() = default;
    ~RgaPreprocessor();

    RgaPreprocessor(const RgaPreprocessor&) = delete;
    RgaPreprocessor& operator=(const RgaPreprocessor&) = delete;

    // Probes RGA driver availability and returns version string (empty if unavailable).
    static bool is_available(std::string* version_out = nullptr);

    // Allocates an internal DMA-BUF from /dev/dma_heap/system for pure fd-to-fd
    // RGA hardware output (zero CPU virtual-address buffer on the hot path).
    bool init_dmabuf_dst(int dst_w, int dst_h, int bytes_per_pixel = 3,
                         std::string* err_out = nullptr);
    void release_dmabuf_dst();
    int dst_dmabuf_fd() const { return dst_dmabuf_fd_; }

    // Pure zero-copy fd-to-fd hardware NV12 DMA-BUF -> caller-owned RGB888 DMA-BUF fd (e.g. rknn_tensor_mem->fd).
    bool nv12_dmabuf_to_rgb888_to_fd(const DmaBufFrame& src, int dst_fd,
                                      int dst_w, int dst_h,
                                      std::string* err_out = nullptr) const;

    // Pure zero-copy fd-to-fd hardware NV12 DMA-BUF -> RGB888 DMA-BUF resize/convert.
    bool nv12_dmabuf_to_rgb888_dmabuf(const DmaBufFrame& src,
                                      std::string* err_out = nullptr) const;

    // Hardware NV12 DMA-BUF -> RGB888 resize/convert into caller-provided buffer (for CPU readback if needed).
    bool nv12_dmabuf_to_rgb888(const DmaBufFrame& src, int dst_w, int dst_h,
                               std::vector<uint8_t>* dst_rgb,
                               std::string* err_out = nullptr) const;

    // Hardware zero-copy NV12 DMA-BUF -> NV12 DMA-BUF resize.
    bool resize_nv12_dmabuf(const DmaBufFrame& src, int dst_fd, int dst_w, int dst_h,
                            int dst_wstride = 0, int dst_hstride = 0,
                            std::string* err_out = nullptr) const;

private:
    int dst_dmabuf_fd_ = -1;
    int dst_w_ = 0;
    int dst_h_ = 0;
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_RGA_PREPROCESS_HPP_
