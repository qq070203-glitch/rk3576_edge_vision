#ifndef RK3576_EDGE_VISION_ROI_FSM_HPP_
#define RK3576_EDGE_VISION_ROI_FSM_HPP_

#include "config.hpp"
#include "ipc_schema.h"
#include "tracker.hpp"

#include <cstdint>
#include <vector>

namespace edge_vision {

struct RoiRegion {
    int x = 0;
    int y = 0;
    int w = 0;
    int h = 0;
    int qp_offset = -6;
    float score = 0.0f;
};

struct RoiConfig {
    bool explicit_clear = false; // True when number=0 MUST be pushed to VEPU510
    int alignment = 16;          // 16 for H.264 MB, 64 for H.265 CTU
    std::vector<RoiRegion> regions;
};

class RoiManager {
public:
    explicit RoiManager(const EdgeVisionConfig& cfg);

    // Builds aligned, IoU-merged, Top-K capped ROI list.
    // Always sets explicit_clear=true and regions.empty() when disabled or no tracks
    // to prevent stale ROI retention on RK3576 VEPU510.
    RoiConfig build_roi_config(const std::vector<TrackedObject>& tracks) const;

    static int alignment_for_codec(VideoCodec codec) {
        return codec == VideoCodec::H265 ? 64 : 16;
    }

private:
    bool enable_roi_;
    VideoCodec codec_;
    int frame_w_;
    int frame_h_;
    int max_count_;
    float iou_merge_thresh_;
    int qp_offset_;
    int predict_frames_;
};

struct EncoderDirective {
    IpcFsmState state = IPC_FSM_IDLE;
    int target_fps = 5;
    uint32_t target_bitrate_kbps = 800;
    uint32_t target_gop = 50;
    bool force_idr = false;
    int idr_min_qp = 26;
    int idr_max_qp = 42;
};

class EventBitrateFsm {
public:
    explicit EventBitrateFsm(const EdgeVisionConfig& cfg);

    EncoderDirective step(bool has_target, uint64_t now_mono_ns);
    IpcFsmState state() const { return state_; }

private:
    bool enable_event_bitrate_;
    int idle_fps_;
    int active_fps_;
    uint32_t idle_bitrate_kbps_;
    uint32_t active_bitrate_kbps_;
    uint32_t idle_gop_;
    uint32_t active_gop_;
    int idr_min_qp_;
    int idr_max_qp_;
    int confirm_frames_;
    uint64_t cooldown_ns_;

    IpcFsmState state_ = IPC_FSM_IDLE;
    int consecutive_target_frames_ = 0;
    uint64_t last_target_ns_ = 0;
};

class RtcpAimdController {
public:
    explicit RtcpAimdController(const EdgeVisionConfig& cfg);

    // Returns adjusted bitrate while honoring damping interval and preserving ROI.
    uint32_t update(uint32_t desired_bitrate_kbps, float loss_pct,
                    float jitter_ms, uint64_t now_mono_ns,
                    bool* preserve_roi_priority = nullptr);

    uint32_t current_cap_kbps() const { return current_cap_kbps_; }

private:
    bool enable_rtcp_adapt_;
    uint64_t damping_ns_;
    float loss_degrade_pct_;
    uint32_t min_bitrate_kbps_;
    uint32_t max_bitrate_kbps_;
    uint32_t current_cap_kbps_;
    uint64_t last_adjust_ns_ = 0;
};

// Pre-encode software frame decimator for constant full-rate ISP capture.
// Drops frames in software instead of restarting V4L2/ISP sensor FPS.
class SoftwareFrameDecimator {
public:
    bool should_encode(int sensor_fps, int target_fps, bool force_idr);
    void reset() { acc_ = 0; }

private:
    int acc_ = 0;
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_ROI_FSM_HPP_
