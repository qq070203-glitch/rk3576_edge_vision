#include "rga_preprocess.hpp"

#ifdef HAVE_RK_RGA
#include <rga/im2d.h>
#include <rga/rga.h>
#endif

namespace edge_vision {

namespace {
void set_err(std::string* err_out, const std::string& msg) {
    if (err_out) *err_out = msg;
}
} // namespace

bool RgaPreprocessor::is_available(std::string* version_out) {
#ifndef HAVE_RK_RGA
    (void)version_out;
    return false;
#else
    const char* ver = querystring(RGA_VERSION);
    if (!ver) return false;
    if (version_out) *version_out = ver;
    return true;
#endif
}

bool RgaPreprocessor::nv12_dmabuf_to_rgb888(const DmaBufFrame& src, int dst_w, int dst_h,
                                            std::vector<uint8_t>* dst_rgb,
                                            std::string* err_out) const {
#ifndef HAVE_RK_RGA
    (void)src;
    (void)dst_w;
    (void)dst_h;
    (void)dst_rgb;
    set_err(err_out, "built without HAVE_RK_RGA");
    return false;
#else
    if (!dst_rgb || src.dma_fd() < 0 || dst_w <= 0 || dst_h <= 0) {
        set_err(err_out, "invalid RGA input arguments");
        return false;
    }
    dst_rgb->resize(static_cast<size_t>(dst_w) * static_cast<size_t>(dst_h) * 3U);

    rga_buffer_t sbuf = wrapbuffer_fd_t(
        src.dma_fd(), src.width(), src.height(),
        static_cast<int>(src.hor_stride()), static_cast<int>(src.ver_stride()),
        RK_FORMAT_YCbCr_420_SP);
    rga_buffer_t dbuf = wrapbuffer_virtualaddr_t(
        dst_rgb->data(), dst_w, dst_h, dst_w, dst_h, RK_FORMAT_RGB_888);

    IM_STATUS st = imresize_t(sbuf, dbuf, 0.0, 0.0, IM_INTERP_DEFAULT, 1);
    if (st != IM_STATUS_SUCCESS) {
        set_err(err_out, std::string("RGA imresize(NV12->RGB888) failed: ") + imStrError(st));
        return false;
    }
    return true;
#endif
}

bool RgaPreprocessor::resize_nv12_dmabuf(const DmaBufFrame& src, int dst_fd,
                                         int dst_w, int dst_h,
                                         int dst_wstride, int dst_hstride,
                                         std::string* err_out) const {
#ifndef HAVE_RK_RGA
    (void)src;
    (void)dst_fd;
    (void)dst_w;
    (void)dst_h;
    (void)dst_wstride;
    (void)dst_hstride;
    set_err(err_out, "built without HAVE_RK_RGA");
    return false;
#else
    if (src.dma_fd() < 0 || dst_fd < 0 || dst_w <= 0 || dst_h <= 0) {
        set_err(err_out, "invalid RGA DMA-BUF arguments");
        return false;
    }
    int dw = dst_wstride > 0 ? dst_wstride : dst_w;
    int dh = dst_hstride > 0 ? dst_hstride : dst_h;
    rga_buffer_t sbuf = wrapbuffer_fd_t(
        src.dma_fd(), src.width(), src.height(),
        static_cast<int>(src.hor_stride()), static_cast<int>(src.ver_stride()),
        RK_FORMAT_YCbCr_420_SP);
    rga_buffer_t dbuf = wrapbuffer_fd_t(
        dst_fd, dst_w, dst_h, dw, dh, RK_FORMAT_YCbCr_420_SP);

    IM_STATUS st = imresize_t(sbuf, dbuf, 0.0, 0.0, IM_INTERP_DEFAULT, 1);
    if (st != IM_STATUS_SUCCESS) {
        set_err(err_out, std::string("RGA imresize(NV12->NV12) failed: ") + imStrError(st));
        return false;
    }
    return true;
#endif
}

} // namespace edge_vision
