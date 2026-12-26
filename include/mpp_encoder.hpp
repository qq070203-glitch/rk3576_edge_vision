#ifndef RK3576_EDGE_VISION_MPP_ENCODER_HPP_
#define RK3576_EDGE_VISION_MPP_ENCODER_HPP_

#include "config.hpp"
#include "dmabuf_frame.hpp"
#include "roi_fsm.hpp"

#include <cstdint>
#include <string>
#include <vector>

#ifdef HAVE_RK_MPP
#include <rockchip/rk_mpi.h>
#include <rockchip/rk_venc_cfg.h>
#include <rockchip/rk_venc_cmd.h>
#endif

namespace edge_vision {

struct MppEncodedOutput {
    std::vector<uint8_t> data;
    uint64_t pts_mono_ns = 0;
    bool is_idr = false;
};

struct MppEncoderStats {
    uint64_t frames_encoded = 0;
    uint64_t idr_frames = 0;
    uint64_t encode_errors = 0;
    uint64_t bytes_out = 0;
    uint64_t rc_updates = 0;
    uint64_t roi_updates = 0;
    uint64_t cpu_copy_frames = 0;
    uint64_t cpu_copy_bytes = 0;
    bool cpu_copy_mode = false;
};

// Zero-copy RK3576 MPP hardware video encoder (H.264 / H.265).
// Consumes V4L2-exported DMA-BUF fds via MPP_BUFFER_TYPE_EXT_DMA without CPU copy.
// Compiles as a no-op stub when HAVE_RK_MPP is not defined (host x86_64 builds).
class MppEncoder {
public:
    MppEncoder() = default;
    ~MppEncoder();

    MppEncoder(const MppEncoder&) = delete;
    MppEncoder& operator=(const MppEncoder&) = delete;

    bool init(const EdgeVisionConfig& cfg, int width, int height,
              uint32_t hor_stride, uint32_t ver_stride, std::string* err_out = nullptr);
    void close();

    bool is_ready() const { return ready_; }

    // Zero-copy encode from DmaBufFrame (dma_fd() >= 0).
    bool encode_dmabuf(const DmaBufFrame& frame, bool force_idr,
                       MppEncodedOutput* out, std::string* err_out = nullptr);

    // Dynamic RC update without restarting V4L2/ISP sensor or MPP context.
    bool update_rc(int target_fps, uint32_t target_bitrate_kbps, uint32_t target_gop,
                   int idr_min_qp, int idr_max_qp);

    // Dynamic VEPU510 ROI update (explicitly clears number=0 when roi.explicit_clear).
    bool update_roi(const RoiConfig& roi);

    // Cached VPS/SPS/PPS header bytes from MPP_ENC_GET_HDR_SYNC.
    const std::vector<uint8_t>& codec_header() const { return codec_header_; }
    MppEncoderStats stats() const { return stats_; }

private:
    bool ready_ = false;
    VideoCodec codec_ = VideoCodec::H264;
    int width_ = 0;
    int height_ = 0;
    uint32_t hor_stride_ = 0;
    uint32_t ver_stride_ = 0;
    int sensor_fps_ = 25;
    std::vector<uint8_t> codec_header_;
    MppEncoderStats stats_{};

#ifdef HAVE_RK_MPP
    struct MappedSlot {
        int fd = -1;
        size_t len = 0;
        void* ptr = nullptr;
    };
    MppCtx ctx_ = nullptr;
    MppApi* mpi_ = nullptr;
    MppEncCfg cfg_ = nullptr;
    MppBuffer cpu_copy_buf_ = nullptr;
    size_t cpu_copy_buf_size_ = 0;
    std::vector<MappedSlot> mapped_slots_;
    bool cpu_copy_mode_ = false;
    std::vector<MppEncROIRegion> roi_storage_;
    MppEncROICfg roi_cfg_{};
    bool has_roi_update_ = false;
#endif
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_MPP_ENCODER_HPP_
