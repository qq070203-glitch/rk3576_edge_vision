#include "rga_preprocess.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <linux/dma-heap.h>
#include <sys/ioctl.h>
#include <unistd.h>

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

RgaPreprocessor::~RgaPreprocessor() {
    release_dmabuf_dst();
}

bool RgaPreprocessor::init_dmabuf_dst(int dst_w, int dst_h, int bytes_per_pixel,
                                      std::string* err_out) {
    release_dmabuf_dst();
    if (dst_w <= 0 || dst_h <= 0 || bytes_per_pixel <= 0) {
        set_err(err_out, "invalid dst dimensions");
        return false;
    }
    int heap_fd = ::open("/dev/dma_heap/system", O_RDWR | O_CLOEXEC);
    if (heap_fd < 0) {
        set_err(err_out, std::string("open(/dev/dma_heap/system) failed: ") + std::strerror(errno));
        return false;
    }
    struct dma_heap_allocation_data alloc {};
    alloc.len = static_cast<uint64_t>(dst_w) * static_cast<uint64_t>(dst_h) *
                static_cast<uint64_t>(bytes_per_pixel);
    alloc.fd_flags = O_RDWR | O_CLOEXEC;
    int rc = ::ioctl(heap_fd, DMA_HEAP_IOCTL_ALLOC, &alloc);
    int saved_err = errno;
    ::close(heap_fd);
    if (rc < 0 || alloc.fd == 0) {
        set_err(err_out, std::string("DMA_HEAP_IOCTL_ALLOC failed: ") + std::strerror(saved_err));
        return false;
    }
    dst_dmabuf_fd_ = static_cast<int>(alloc.fd);
    dst_w_ = dst_w;
    dst_h_ = dst_h;
    return true;
}

void RgaPreprocessor::release_dmabuf_dst() {
    if (dst_dmabuf_fd_ >= 0) {
        ::close(dst_dmabuf_fd_);
        dst_dmabuf_fd_ = -1;
    }
    dst_w_ = 0;
    dst_h_ = 0;
}

bool RgaPreprocessor::nv12_dmabuf_to_rgb888_to_fd(const DmaBufFrame& src, int dst_fd,
                                                   int dst_w, int dst_h,
                                                   std::string* err_out) const {
#ifndef HAVE_RK_RGA
    (void)src;
    (void)dst_fd;
    (void)dst_w;
    (void)dst_h;
    set_err(err_out, "built without HAVE_RK_RGA");
    return false;
#else
    if (src.dma_fd() < 0 || dst_fd < 0 || dst_w <= 0 || dst_h <= 0) {
        set_err(err_out, "invalid RGA DMA-BUF fd");
        return false;
    }
    rga_buffer_t sbuf = wrapbuffer_fd_t(
        src.dma_fd(), src.width(), src.height(),
        static_cast<int>(src.hor_stride()), static_cast<int>(src.ver_stride()),
        RK_FORMAT_YCbCr_420_SP);
    rga_buffer_t dbuf = wrapbuffer_fd_t(
        dst_fd, dst_w, dst_h, dst_w, dst_h, RK_FORMAT_RGB_888);

    IM_STATUS st = imresize_t(sbuf, dbuf, 0.0, 0.0, IM_INTERP_DEFAULT, 1);
    if (st != IM_STATUS_SUCCESS) {
        set_err(err_out, std::string("RGA fd->fd imresize(NV12->RGB888) failed: ") + imStrError(st));
        return false;
    }
    return true;
#endif
}

bool RgaPreprocessor::nv12_dmabuf_to_rgb888_dmabuf(const DmaBufFrame& src,
                                                   std::string* err_out) const {
    return nv12_dmabuf_to_rgb888_to_fd(src, dst_dmabuf_fd_, dst_w_, dst_h_, err_out);
}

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
