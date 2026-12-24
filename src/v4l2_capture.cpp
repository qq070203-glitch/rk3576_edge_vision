#include "v4l2_capture.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

namespace edge_vision {

namespace {

int xioctl(int fd, unsigned long req, void* arg) {
    int r = -1;
    do {
        r = ::ioctl(fd, req, arg);
    } while (r == -1 && errno == EINTR);
    return r;
}

uint64_t mono_ns_now() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

void set_err(std::string* err_out, const std::string& msg) {
    if (err_out) *err_out = msg;
}

} // namespace

V4L2Capture::~V4L2Capture() {
    stop();
}

bool V4L2Capture::start(const std::string& device_path, int width, int height,
                        int buffer_count, std::string* err_out) {
    stop();

    if (buffer_count < static_cast<int>(DmaBufPool::kMinBufferPoolDepth)) {
        buffer_count = static_cast<int>(DmaBufPool::kMinBufferPoolDepth);
    }

    int fd = ::open(device_path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        set_err(err_out, "open(" + device_path + ") failed: " + std::strerror(errno));
        return false;
    }

    struct v4l2_capability cap {};
    if (xioctl(fd, VIDIOC_QUERYCAP, &cap) < 0) {
        set_err(err_out, "VIDIOC_QUERYCAP failed: " + std::string(std::strerror(errno)));
        ::close(fd);
        return false;
    }

    uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
    if ((caps & V4L2_CAP_VIDEO_CAPTURE_MPLANE) == 0 || (caps & V4L2_CAP_STREAMING) == 0) {
        set_err(err_out, "device does not support V4L2_CAP_VIDEO_CAPTURE_MPLANE | STREAMING");
        ::close(fd);
        return false;
    }

    struct v4l2_format fmt {};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    fmt.fmt.pix_mp.width = static_cast<uint32_t>(width);
    fmt.fmt.pix_mp.height = static_cast<uint32_t>(height);
    fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
    fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
    fmt.fmt.pix_mp.num_planes = 1;
    if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0) {
        set_err(err_out, "VIDIOC_S_FMT(NV12 MPLANE) failed: " + std::string(std::strerror(errno)));
        ::close(fd);
        return false;
    }

    if (fmt.fmt.pix_mp.pixelformat != V4L2_PIX_FMT_NV12 || fmt.fmt.pix_mp.num_planes < 1) {
        set_err(err_out, "driver negotiated unsupported pixelformat or num_planes=0");
        ::close(fd);
        return false;
    }

    actual_width_ = static_cast<int>(fmt.fmt.pix_mp.width);
    actual_height_ = static_cast<int>(fmt.fmt.pix_mp.height);
    pixel_format_ = fmt.fmt.pix_mp.pixelformat;
    num_planes_ = fmt.fmt.pix_mp.num_planes;
    hor_stride_ = fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
    if (hor_stride_ == 0) hor_stride_ = static_cast<uint32_t>(actual_width_);
    ver_stride_ = static_cast<uint32_t>(actual_height_);
    plane0_size_ = fmt.fmt.pix_mp.plane_fmt[0].sizeimage;
    if (plane0_size_ == 0) {
        plane0_size_ = static_cast<size_t>(hor_stride_) * static_cast<size_t>(ver_stride_) * 3 / 2;
    }

    struct v4l2_requestbuffers req {};
    req.count = static_cast<uint32_t>(buffer_count);
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd, VIDIOC_REQBUFS, &req) < 0) {
        set_err(err_out, "VIDIOC_REQBUFS failed: " + std::string(std::strerror(errno)));
        ::close(fd);
        return false;
    }
    if (req.count < DmaBufPool::kMinBufferPoolDepth) {
        set_err(err_out, "driver granted fewer than 6 buffers: " + std::to_string(req.count));
        ::close(fd);
        return false;
    }

    video_fd_ = fd;
    device_path_ = device_path;
    dmabuf_fds_.assign(req.count, -1);
    frames_.reserve(req.count);

    for (uint32_t i = 0; i < req.count; ++i) {
        struct v4l2_exportbuffer expbuf {};
        expbuf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        expbuf.index = i;
        expbuf.plane = 0;
        expbuf.flags = O_CLOEXEC | O_RDWR;
        if (xioctl(video_fd_, VIDIOC_EXPBUF, &expbuf) < 0 || expbuf.fd < 0) {
            set_err(err_out, "VIDIOC_EXPBUF slot " + std::to_string(i) + " failed: " +
                             std::string(std::strerror(errno)));
            stop();
            return false;
        }
        dmabuf_fds_[i] = expbuf.fd;

        auto frame = std::make_unique<DmaBufFrame>(
            i, expbuf.fd, actual_width_, actual_height_, pixel_format_, plane0_size_,
            [this](DmaBufFrame* f) { on_frame_released(f); },
            hor_stride_, ver_stride_);
        frames_.push_back(std::move(frame));
    }

    {
        std::lock_guard<std::mutex> lock(io_mutex_);
        for (uint32_t i = 0; i < req.count; ++i) {
            if (!queue_buffer_locked(i)) {
                set_err(err_out, "initial VIDIOC_QBUF slot " + std::to_string(i) + " failed: " +
                                 std::string(std::strerror(errno)));
                break;
            }
        }
    }
    if (err_out && !err_out->empty()) {
        stop();
        return false;
    }

    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (xioctl(video_fd_, VIDIOC_STREAMON, &type) < 0) {
        set_err(err_out, "VIDIOC_STREAMON failed: " + std::string(std::strerror(errno)));
        stop();
        return false;
    }

    running_.store(true, std::memory_order_release);
    std::fprintf(stderr,
                 "[v4l2] started %s: %dx%d NV12 (stride=%ux%u size=%zu bufs=%u DMA-BUF zero-copy)\n",
                 device_path_.c_str(), actual_width_, actual_height_,
                 hor_stride_, ver_stride_, plane0_size_, req.count);
    return true;
}

bool V4L2Capture::queue_buffer_locked(uint32_t index) {
    if (video_fd_ < 0 || index >= frames_.size()) return false;
    struct v4l2_plane planes[VIDEO_MAX_PLANES] {};
    struct v4l2_buffer buf {};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = index;
    buf.m.planes = planes;
    buf.length = num_planes_;

    if (xioctl(video_fd_, VIDIOC_QBUF, &buf) < 0) {
        qbuf_err_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    qbuf_ok_.fetch_add(1, std::memory_order_relaxed);
    return true;
}

void V4L2Capture::on_frame_released(DmaBufFrame* frame) {
    if (!frame) return;
    in_flight_.fetch_sub(1, std::memory_order_acq_rel);

    std::lock_guard<std::mutex> lock(io_mutex_);
    if (!running_.load(std::memory_order_acquire) || video_fd_ < 0) {
        return;
    }
    if (!queue_buffer_locked(frame->slot_id())) {
        std::fprintf(stderr, "[v4l2] WARN: requeue VIDIOC_QBUF slot=%u failed: %s\n",
                     frame->slot_id(), std::strerror(errno));
    }
}

DmaBufRef V4L2Capture::capture_frame(uint64_t seq, int timeout_ms) {
    if (!running_.load(std::memory_order_acquire) || video_fd_ < 0) {
        return DmaBufRef{};
    }

    struct pollfd pfd {};
    pfd.fd = video_fd_;
    pfd.events = POLLIN;
    int pr = ::poll(&pfd, 1, timeout_ms);
    if (pr == 0) {
        dqbuf_timeout_.fetch_add(1, std::memory_order_relaxed);
        return DmaBufRef{};
    }
    if (pr < 0) {
        if (errno != EINTR) {
            dqbuf_err_.fetch_add(1, std::memory_order_relaxed);
        }
        return DmaBufRef{};
    }

    struct v4l2_plane planes[VIDEO_MAX_PLANES] {};
    struct v4l2_buffer buf {};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.m.planes = planes;
    buf.length = num_planes_;

    {
        std::lock_guard<std::mutex> lock(io_mutex_);
        if (!running_.load(std::memory_order_acquire) || video_fd_ < 0) {
            return DmaBufRef{};
        }
        if (xioctl(video_fd_, VIDIOC_DQBUF, &buf) < 0) {
            if (errno != EAGAIN) {
                dqbuf_err_.fetch_add(1, std::memory_order_relaxed);
            }
            return DmaBufRef{};
        }
    }

    if (buf.index >= frames_.size()) {
        dqbuf_err_.fetch_add(1, std::memory_order_relaxed);
        return DmaBufRef{};
    }

    uint64_t pts_ns = mono_ns_now();
    if ((buf.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC) {
        uint64_t drv_ns = static_cast<uint64_t>(buf.timestamp.tv_sec) * 1000000000ULL +
                          static_cast<uint64_t>(buf.timestamp.tv_usec) * 1000ULL;
        if (drv_ns > 0) pts_ns = drv_ns;
    }

    dqbuf_ok_.fetch_add(1, std::memory_order_relaxed);
    in_flight_.fetch_add(1, std::memory_order_acq_rel);

    DmaBufFrame* frame = frames_[buf.index].get();
    frame->reset_for_acquire(seq, pts_ns);
    return DmaBufRef(frame, /*already_retained=*/true);
}

void V4L2Capture::stop() {
    bool was_running = running_.exchange(false, std::memory_order_acq_rel);

    std::lock_guard<std::mutex> lock(io_mutex_);
    if (video_fd_ >= 0) {
        if (was_running) {
            enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            xioctl(video_fd_, VIDIOC_STREAMOFF, &type);
        }
        for (int& fd : dmabuf_fds_) {
            if (fd >= 0) {
                ::close(fd);
                fd = -1;
            }
        }
        dmabuf_fds_.clear();

        struct v4l2_requestbuffers req {};
        req.count = 0;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        req.memory = V4L2_MEMORY_MMAP;
        xioctl(video_fd_, VIDIOC_REQBUFS, &req);

        ::close(video_fd_);
        video_fd_ = -1;
    }
    frames_.clear();
    in_flight_.store(0, std::memory_order_release);
}

V4L2CaptureStats V4L2Capture::stats() const {
    V4L2CaptureStats st{};
    st.dqbuf_ok = dqbuf_ok_.load(std::memory_order_relaxed);
    st.dqbuf_timeout = dqbuf_timeout_.load(std::memory_order_relaxed);
    st.dqbuf_err = dqbuf_err_.load(std::memory_order_relaxed);
    st.qbuf_ok = qbuf_ok_.load(std::memory_order_relaxed);
    st.qbuf_err = qbuf_err_.load(std::memory_order_relaxed);
    st.buffer_count = static_cast<uint32_t>(frames_.size());
    st.in_flight = in_flight_.load(std::memory_order_relaxed);
    return st;
}

} // namespace edge_vision
