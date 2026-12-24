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

    // Probes RGA driver availability and returns version string (empty if unavailable).
    static bool is_available(std::string* version_out = nullptr);

    // Hardware NV12 DMA-BUF -> RGB888 resize/convert into caller-provided buffer (for RKNN input).
    bool nv12_dmabuf_to_rgb888(const DmaBufFrame& src, int dst_w, int dst_h,
                               std::vector<uint8_t>* dst_rgb,
                               std::string* err_out = nullptr) const;

    // Hardware zero-copy NV12 DMA-BUF -> NV12 DMA-BUF resize.
    bool resize_nv12_dmabuf(const DmaBufFrame& src, int dst_fd, int dst_w, int dst_h,
                            int dst_wstride = 0, int dst_hstride = 0,
                            std::string* err_out = nullptr) const;
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_RGA_PREPROCESS_HPP_
