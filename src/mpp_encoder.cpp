#include "mpp_encoder.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>

#ifdef HAVE_RK_MPP
#include <cerrno>
#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#endif

namespace edge_vision {

namespace {

void set_err(std::string* err_out, const std::string& msg) {
    if (err_out) *err_out = msg;
}

#ifdef HAVE_RK_MPP
uint32_t align_up(uint32_t v, uint32_t a) {
    return (v + a - 1U) & ~(a - 1U);
}

bool detect_idr_nalu(const uint8_t* data, size_t len, VideoCodec codec) {
    if (!data || len < 5) return false;
    for (size_t i = 0; i + 4 < len; ++i) {
        size_t sc = 0;
        if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1) {
            sc = 3;
        } else if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 0 && data[i + 3] == 1) {
            sc = 4;
        }
        if (sc > 0 && i + sc < len) {
            uint8_t hdr = data[i + sc];
            if (codec == VideoCodec::H264) {
                uint8_t nalu_type = hdr & 0x1F;
                if (nalu_type == 5) return true; // IDR slice
            } else {
                uint8_t nalu_type = (hdr >> 1) & 0x3F;
                if (nalu_type == 19 || nalu_type == 20) return true; // IDR_W_RADL / IDR_N_LP
            }
            i += sc;
        }
    }
    return false;
}
#endif

} // namespace

MppEncoder::~MppEncoder() {
    close();
}

bool MppEncoder::init(const EdgeVisionConfig& cfg, int width, int height,
                      uint32_t hor_stride, uint32_t ver_stride, std::string* err_out) {
    close();
#ifndef HAVE_RK_MPP
    (void)cfg;
    (void)width;
    (void)height;
    (void)hor_stride;
    (void)ver_stride;
    set_err(err_out, "built without HAVE_RK_MPP");
    return false;
#else
    codec_ = cfg.codec;
    width_ = width;
    height_ = height;
    hor_stride_ = hor_stride > 0 ? hor_stride : align_up(static_cast<uint32_t>(width), 16U);
    ver_stride_ = ver_stride > 0 ? ver_stride : align_up(static_cast<uint32_t>(height), 16U);
    sensor_fps_ = std::max(1, cfg.sensor_fps);

    MppCodingType coding = (codec_ == VideoCodec::H265)
                               ? MPP_VIDEO_CodingHEVC
                               : MPP_VIDEO_CodingAVC;

    MPP_RET ret = mpp_create(&ctx_, &mpi_);
    if (ret != MPP_OK || !ctx_ || !mpi_) {
        set_err(err_out, "mpp_create failed: " + std::to_string(ret));
        close();
        return false;
    }

    // Set non-blocking/timed output wait so encode_get_packet never deadlocks on shutdown
    MppPollType timeout = MPP_POLL_BLOCK;
    mpi_->control(ctx_, MPP_SET_OUTPUT_TIMEOUT, &timeout);

    ret = mpp_init(ctx_, MPP_CTX_ENC, coding);
    if (ret != MPP_OK) {
        set_err(err_out, "mpp_init(ENC) failed: " + std::to_string(ret));
        close();
        return false;
    }

    ret = mpp_enc_cfg_init(&cfg_);
    if (ret != MPP_OK || !cfg_) {
        set_err(err_out, "mpp_enc_cfg_init failed: " + std::to_string(ret));
        close();
        return false;
    }

    ret = mpi_->control(ctx_, MPP_ENC_GET_CFG, cfg_);
    if (ret != MPP_OK) {
        set_err(err_out, "MPP_ENC_GET_CFG failed: " + std::to_string(ret));
        close();
        return false;
    }

    // Prep config (NV12 = MPP_FMT_YUV420SP)
    mpp_enc_cfg_set_s32(cfg_, "prep:width", width_);
    mpp_enc_cfg_set_s32(cfg_, "prep:height", height_);
    mpp_enc_cfg_set_s32(cfg_, "prep:hor_stride", static_cast<RK_S32>(hor_stride_));
    mpp_enc_cfg_set_s32(cfg_, "prep:ver_stride", static_cast<RK_S32>(ver_stride_));
    mpp_enc_cfg_set_s32(cfg_, "prep:format", MPP_FMT_YUV420SP);

    // Rate control: CBR only (RK3576 VEPU510 errata: AVBR & intra_refresh disabled)
    const int init_fps = std::max(1, cfg.enable_event_bitrate ? cfg.idle_fps : cfg.active_fps);
    const uint32_t init_br_kbps = cfg.enable_event_bitrate ? cfg.idle_bitrate_kbps : cfg.active_bitrate_kbps;
    const uint32_t init_gop = cfg.enable_event_bitrate ? cfg.idle_gop : cfg.active_gop;
    const RK_S32 bps_target = static_cast<RK_S32>(init_br_kbps) * 1000;
    const RK_S32 bps_max = bps_target + bps_target / 4;
    const RK_S32 bps_min = std::max<RK_S32>(100000, bps_target / 2);

    mpp_enc_cfg_set_s32(cfg_, "rc:mode", MPP_ENC_RC_MODE_CBR);
    mpp_enc_cfg_set_s32(cfg_, "rc:fps_in_flex", 0);
    mpp_enc_cfg_set_s32(cfg_, "rc:fps_in_num", sensor_fps_);
    mpp_enc_cfg_set_s32(cfg_, "rc:fps_in_denom", 1);
    mpp_enc_cfg_set_s32(cfg_, "rc:fps_out_flex", 0);
    mpp_enc_cfg_set_s32(cfg_, "rc:fps_out_num", init_fps);
    mpp_enc_cfg_set_s32(cfg_, "rc:fps_out_denom", 1);
    mpp_enc_cfg_set_s32(cfg_, "rc:gop", static_cast<RK_S32>(init_gop));
    mpp_enc_cfg_set_s32(cfg_, "rc:bps_target", bps_target);
    mpp_enc_cfg_set_s32(cfg_, "rc:bps_max", bps_max);
    mpp_enc_cfg_set_s32(cfg_, "rc:bps_min", bps_min);
    mpp_enc_cfg_set_s32(cfg_, "rc:qp_init", 26);
    mpp_enc_cfg_set_s32(cfg_, "rc:qp_min", 16);
    mpp_enc_cfg_set_s32(cfg_, "rc:qp_max", 48);
    mpp_enc_cfg_set_s32(cfg_, "rc:qp_min_i", cfg.idr_min_qp);
    mpp_enc_cfg_set_s32(cfg_, "rc:qp_max_i", cfg.idr_max_qp);
    mpp_enc_cfg_set_s32(cfg_, "rc:drop_mode", MPP_ENC_RC_DROP_FRM_DISABLED);

    mpp_enc_cfg_set_s32(cfg_, "codec:type", coding);
    if (codec_ == VideoCodec::H264) {
        mpp_enc_cfg_set_s32(cfg_, "h264:profile", 100); // High profile
        mpp_enc_cfg_set_s32(cfg_, "h264:level", 41);    // Level 4.1 (1080p30)
        mpp_enc_cfg_set_s32(cfg_, "h264:cabac_en", 1);
        mpp_enc_cfg_set_s32(cfg_, "h264:cabac_idc", 0);
        mpp_enc_cfg_set_s32(cfg_, "h264:trans8x8", 1);
    }

    ret = mpi_->control(ctx_, MPP_ENC_SET_CFG, cfg_);
    if (ret != MPP_OK) {
        set_err(err_out, "MPP_ENC_SET_CFG failed: " + std::to_string(ret));
        close();
        return false;
    }

    // Emit VPS/SPS/PPS before every IDR frame for RTSP late-joiners and fMP4/TS segments
    MppEncHeaderMode hdr_mode = MPP_ENC_HEADER_MODE_EACH_IDR;
    mpi_->control(ctx_, MPP_ENC_SET_HEADER_MODE, &hdr_mode);

    // Fetch initial codec header (SPS/PPS or VPS/SPS/PPS)
    uint8_t hdr_buf[1024]{};
    MppPacket hdr_pkt = nullptr;
    if (mpp_packet_init(&hdr_pkt, hdr_buf, sizeof(hdr_buf)) == MPP_OK && hdr_pkt) {
        mpp_packet_set_length(hdr_pkt, 0);
        if (mpi_->control(ctx_, MPP_ENC_GET_HDR_SYNC, hdr_pkt) == MPP_OK) {
            size_t len = mpp_packet_get_length(hdr_pkt);
            const auto* ptr = static_cast<const uint8_t*>(mpp_packet_get_pos(hdr_pkt));
            if (ptr && len > 0) {
                codec_header_.assign(ptr, ptr + len);
            }
        }
        mpp_packet_deinit(&hdr_pkt);
    }

    ready_ = true;
    cpu_copy_mode_ = cfg.bench_cpu_copy;
    stats_ = MppEncoderStats{};
    stats_.cpu_copy_mode = cpu_copy_mode_;
    std::fprintf(stderr,
                 "[mpp] initialized %s HW encoder: %dx%d (stride=%ux%u) %ukbps gop=%u hdr=%zuB path=%s\n",
                 codec_ == VideoCodec::H265 ? "H.265" : "H.264",
                 width_, height_, hor_stride_, ver_stride_,
                 cfg.active_bitrate_kbps, cfg.active_gop, codec_header_.size(),
                 cpu_copy_mode_ ? "BENCH_CPU_MEMCPY" : "DMA_BUF_ZERO_COPY");
    return true;
#endif
}

void MppEncoder::close() {
    ready_ = false;
    codec_header_.clear();
#ifdef HAVE_RK_MPP
    for (auto& ms : mapped_slots_) {
        if (ms.ptr && ms.ptr != MAP_FAILED) {
            ::munmap(ms.ptr, ms.len);
        }
    }
    mapped_slots_.clear();
    if (cpu_copy_buf_) {
        mpp_buffer_put(cpu_copy_buf_);
        cpu_copy_buf_ = nullptr;
        cpu_copy_buf_size_ = 0;
    }
    cpu_copy_mode_ = false;
    if (cfg_) {
        mpp_enc_cfg_deinit(cfg_);
        cfg_ = nullptr;
    }
    if (ctx_) {
        if (mpi_) {
            mpi_->reset(ctx_);
        }
        mpp_destroy(ctx_);
        ctx_ = nullptr;
        mpi_ = nullptr;
    }
    roi_storage_.clear();
    roi_cfg_ = MppEncROICfg{};
    has_roi_update_ = false;
#endif
}

bool MppEncoder::update_rc(int target_fps, uint32_t target_bitrate_kbps, uint32_t target_gop,
                           int idr_min_qp, int idr_max_qp) {
#ifndef HAVE_RK_MPP
    (void)target_fps;
    (void)target_bitrate_kbps;
    (void)target_gop;
    (void)idr_min_qp;
    (void)idr_max_qp;
    return false;
#else
    if (!ready_ || !ctx_ || !mpi_ || !cfg_) return false;
    const int fps = std::max(1, target_fps);
    const RK_S32 bps_target = static_cast<RK_S32>(target_bitrate_kbps) * 1000;
    const RK_S32 bps_max = bps_target + bps_target / 4;
    const RK_S32 bps_min = std::max<RK_S32>(100000, bps_target / 2);

    mpp_enc_cfg_set_s32(cfg_, "rc:fps_out_num", fps);
    mpp_enc_cfg_set_s32(cfg_, "rc:gop", static_cast<RK_S32>(std::max<uint32_t>(1U, target_gop)));
    mpp_enc_cfg_set_s32(cfg_, "rc:bps_target", bps_target);
    mpp_enc_cfg_set_s32(cfg_, "rc:bps_max", bps_max);
    mpp_enc_cfg_set_s32(cfg_, "rc:bps_min", bps_min);
    mpp_enc_cfg_set_s32(cfg_, "rc:qp_min_i", idr_min_qp);
    mpp_enc_cfg_set_s32(cfg_, "rc:qp_max_i", idr_max_qp);

    MPP_RET ret = mpi_->control(ctx_, MPP_ENC_SET_CFG, cfg_);
    if (ret != MPP_OK) {
        std::fprintf(stderr, "[mpp] WARN: dynamic RC update failed: %d\n", ret);
        return false;
    }
    ++stats_.rc_updates;
    return true;
#endif
}

bool MppEncoder::update_roi(const RoiConfig& roi) {
#ifndef HAVE_RK_MPP
    (void)roi;
    return false;
#else
    if (!ready_ || !ctx_ || !mpi_) return false;

    roi_storage_.clear();
    if (!roi.explicit_clear && !roi.regions.empty()) {
        roi_storage_.reserve(roi.regions.size());
        for (const auto& r : roi.regions) {
            int cx = std::clamp(r.x, 0, std::max(0, width_ - 1));
            int cy = std::clamp(r.y, 0, std::max(0, height_ - 1));
            int cw = std::clamp(r.w, 0, std::max(0, width_ - cx));
            int ch = std::clamp(r.h, 0, std::max(0, height_ - cy));
            if (cw <= 0 || ch <= 0) continue;

            MppEncROIRegion mr{};
            mr.x = static_cast<RK_U16>(cx);
            mr.y = static_cast<RK_U16>(cy);
            mr.w = static_cast<RK_U16>(cw);
            mr.h = static_cast<RK_U16>(ch);
            mr.intra = 0;
            mr.quality = static_cast<RK_S16>(r.qp_offset);
            mr.qp_area_idx = 0;
            mr.area_map_en = 1;
            mr.abs_qp_en = 0; // Relative QP offset
            roi_storage_.push_back(mr);
        }
        if (!roi_storage_.empty()) {
            roi_cfg_.number = static_cast<RK_U32>(roi_storage_.size());
            roi_cfg_.regions = roi_storage_.data();
        } else {
            roi_cfg_.number = 0;
            roi_cfg_.regions = nullptr;
        }
    } else {
        roi_cfg_.number = 0;
        roi_cfg_.regions = nullptr;
    }

    // On RK3576 MPP, ROI is attached per-frame via MppMeta KEY_ROI_DATA.
    has_roi_update_ = true;
    ++stats_.roi_updates;
    return true;
#endif
}

bool MppEncoder::encode_dmabuf(const DmaBufFrame& frame, bool force_idr,
                               MppEncodedOutput* out, std::string* err_out) {
#ifndef HAVE_RK_MPP
    (void)frame;
    (void)force_idr;
    (void)out;
    set_err(err_out, "built without HAVE_RK_MPP");
    return false;
#else
    if (!ready_ || !ctx_ || !mpi_ || !out) {
        set_err(err_out, "encoder not ready");
        return false;
    }
    if (frame.dma_fd() < 0) {
        set_err(err_out, "invalid DMA-BUF fd (< 0)");
        return false;
    }

    MppBuffer mpp_buf = nullptr;
    bool release_mpp_buf_after_put = false;
    MPP_RET ret = MPP_OK;
    if (cpu_copy_mode_) {
        // Explicit A/B benchmark path: DMA-BUF mmap + DMA_BUF_IOCTL_SYNC + single CPU memcpy into MPP buffer.
        const size_t fsize = frame.byte_size();
        if (!cpu_copy_buf_ || cpu_copy_buf_size_ < fsize) {
            if (cpu_copy_buf_) {
                mpp_buffer_put(cpu_copy_buf_);
                cpu_copy_buf_ = nullptr;
                cpu_copy_buf_size_ = 0;
            }
            ret = mpp_buffer_get(nullptr, &cpu_copy_buf_, fsize);
            if (ret != MPP_OK || !cpu_copy_buf_) {
                ++stats_.encode_errors;
                set_err(err_out, "mpp_buffer_get(cpu_copy) failed: " + std::to_string(ret));
                return false;
            }
            cpu_copy_buf_size_ = fsize;
        }
        const size_t slot = static_cast<size_t>(frame.slot_id());
        if (slot >= mapped_slots_.size()) {
            mapped_slots_.resize(slot + 1U);
        }
        auto& ms = mapped_slots_[slot];
        if (!ms.ptr || ms.fd != frame.dma_fd() || ms.len != fsize) {
            if (ms.ptr && ms.ptr != MAP_FAILED) {
                ::munmap(ms.ptr, ms.len);
            }
            void* p = ::mmap(nullptr, fsize, PROT_READ, MAP_SHARED, frame.dma_fd(), 0);
            if (p == MAP_FAILED) {
                ms = MappedSlot{};
                ++stats_.encode_errors;
                set_err(err_out, std::string("mmap(dma_fd) failed: ") + std::strerror(errno));
                return false;
            }
            ms.fd = frame.dma_fd();
            ms.len = fsize;
            ms.ptr = p;
        }
        struct dma_buf_sync sync_start {};
        sync_start.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ;
        if (::ioctl(frame.dma_fd(), DMA_BUF_IOCTL_SYNC, &sync_start) < 0 && stats_.cpu_copy_frames == 0) {
            std::fprintf(stderr, "[mpp] WARN: DMA_BUF_IOCTL_SYNC(START) failed: %s\n", std::strerror(errno));
        }
        void* dst_ptr = mpp_buffer_get_ptr(cpu_copy_buf_);
        if (!dst_ptr) {
            struct dma_buf_sync sync_end {};
            sync_end.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
            (void)::ioctl(frame.dma_fd(), DMA_BUF_IOCTL_SYNC, &sync_end);
            ++stats_.encode_errors;
            set_err(err_out, "mpp_buffer_get_ptr(cpu_copy) returned null");
            return false;
        }
        std::memcpy(dst_ptr, ms.ptr, fsize);
        struct dma_buf_sync sync_end {};
        sync_end.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
        (void)::ioctl(frame.dma_fd(), DMA_BUF_IOCTL_SYNC, &sync_end);
        ++stats_.cpu_copy_frames;
        stats_.cpu_copy_bytes += fsize;
        mpp_buf = cpu_copy_buf_;
        release_mpp_buf_after_put = false; // Owned by MppEncoder::cpu_copy_buf_
    } else {
        MppBufferInfo info{};
        info.type = MPP_BUFFER_TYPE_EXT_DMA;
        info.fd = frame.dma_fd();
        info.size = frame.byte_size();
        info.index = static_cast<int>(frame.slot_id());

        ret = mpp_buffer_import(&mpp_buf, &info);
        if (ret != MPP_OK || !mpp_buf) {
            ++stats_.encode_errors;
            set_err(err_out, "mpp_buffer_import(EXT_DMA) failed: " + std::to_string(ret));
            return false;
        }
        release_mpp_buf_after_put = true;
    }

    MppFrame mpp_frame = nullptr;
    ret = mpp_frame_init(&mpp_frame);
    if (ret != MPP_OK || !mpp_frame) {
        if (release_mpp_buf_after_put) mpp_buffer_put(mpp_buf);
        ++stats_.encode_errors;
        set_err(err_out, "mpp_frame_init failed: " + std::to_string(ret));
        return false;
    }

    mpp_frame_set_width(mpp_frame, frame.width());
    mpp_frame_set_height(mpp_frame, frame.height());
    mpp_frame_set_hor_stride(mpp_frame, frame.hor_stride());
    mpp_frame_set_ver_stride(mpp_frame, frame.ver_stride());
    mpp_frame_set_fmt(mpp_frame, MPP_FMT_YUV420SP);
    mpp_frame_set_eos(mpp_frame, 0);
    mpp_frame_set_pts(mpp_frame, static_cast<RK_S64>(frame.pts_mono_ns() / 1000ULL));
    mpp_frame_set_buffer(mpp_frame, mpp_buf);

    if (has_roi_update_) {
        MppMeta meta = mpp_frame_get_meta(mpp_frame);
        if (meta) {
            mpp_meta_set_ptr(meta, KEY_ROI_DATA, &roi_cfg_);
        }
        if (roi_cfg_.number == 0) {
            // Explicit clear pushed once to VEPU510; stop attaching empty ROI on subsequent idle frames.
            has_roi_update_ = false;
        }
    }

    if (force_idr) {
        mpi_->control(ctx_, MPP_ENC_SET_IDR_FRAME, nullptr);
    }

    ret = mpi_->encode_put_frame(ctx_, mpp_frame);
    mpp_frame_deinit(&mpp_frame);
    if (release_mpp_buf_after_put) mpp_buffer_put(mpp_buf);
    if (ret != MPP_OK) {
        ++stats_.encode_errors;
        set_err(err_out, "encode_put_frame failed: " + std::to_string(ret));
        return false;
    }

    MppPacket pkt = nullptr;
    ret = mpi_->encode_get_packet(ctx_, &pkt);
    if (ret != MPP_OK || !pkt) {
        ++stats_.encode_errors;
        set_err(err_out, "encode_get_packet failed: " + std::to_string(ret));
        return false;
    }

    const auto* ptr = static_cast<const uint8_t*>(mpp_packet_get_pos(pkt));
    size_t len = mpp_packet_get_length(pkt);
    out->pts_mono_ns = frame.pts_mono_ns();
    if (ptr && len > 0) {
        out->data.assign(ptr, ptr + len);
        out->is_idr = force_idr || detect_idr_nalu(ptr, len, codec_);
    } else {
        out->data.clear();
        out->is_idr = false;
    }
    mpp_packet_deinit(&pkt);

    ++stats_.frames_encoded;
    stats_.bytes_out += out->data.size();
    if (out->is_idr) ++stats_.idr_frames;
    return true;
#endif
}

} // namespace edge_vision
