#ifndef RK3576_EDGE_VISION_ROI_FSM_HPP_
#define RK3576_EDGE_VISION_ROI_FSM_HPP_

#include "config.hpp"
#include "ipc_schema.h"
#include "tracker.hpp"

#include <cstdint>
#include <functional>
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

// Observable tracker + dynamic ROI metrics (Step 2.2).
struct RoiControllerStats {
    uint32_t tracker_active_tracks = 0;
    uint64_t roi_updates_total = 0;
    uint64_t roi_throttled_total = 0;
    uint64_t roi_apply_err_cnt = 0;
    uint32_t active_roi_count = 0;
};

// Lightweight pre-record alarm trigger hook reserved for Step 2.3 (no libavformat dependency).
struct AlarmTriggerEvent {
    uint64_t event_id = 0;
    uint64_t trigger_mono_ns = 0;
    uint64_t frame_seq = 0;
    int track_id = -1;
    int class_id = 0;
    int bbox[4] = {0, 0, 0, 0}; // [x, y, w, h] in encoder coordinates
    float score = 0.0f;
    bool active = false;        // true = alarm triggered, false = alarm cleared
};

using AlarmEventCallback = std::function<void(const AlarmTriggerEvent&)>;

// Dynamic ROI controller with coordinate mapping, clipping, IoU/shift deadband,
// minimum update interval throttling, and stale/empty fallback clearing.
class RoiController {
public:
    using ApplyFn = std::function<bool(const RoiConfig&)>;

    explicit RoiController(const EdgeVisionConfig& cfg);

    // Evaluates tracked objects and invokes apply_fn only when ROI meaningfully changes
    // or needs an explicit clear fallback. Returns true if apply_fn was called and succeeded.
    bool evaluate_and_apply(const std::vector<TrackedObject>& tracks,
                            int src_width, int src_height,
                            uint64_t now_mono_ns,
                            uint64_t last_det_mono_ns,
                            const ApplyFn& apply_fn);

    void reset();

    const RoiConfig& current_roi() const { return last_applied_roi_; }
    RoiControllerStats stats() const { return stats_; }

private:
    bool is_within_deadband(const RoiConfig& prev, const RoiConfig& next) const;

    RoiManager roi_mgr_;
    bool enable_roi_;
    VideoCodec codec_;
    int frame_w_;
    int frame_h_;
    uint64_t min_update_interval_ns_;
    float deadband_iou_;
    int deadband_shift_px_;
    uint64_t stale_timeout_ns_;

    bool has_applied_ = false;
    uint64_t last_apply_mono_ns_ = 0;
    RoiConfig last_applied_roi_;
    RoiControllerStats stats_{};
};

struct EncoderDirective {
    IpcFsmState state = IPC_FSM_IDLE;
    int target_fps = 5;
    uint32_t target_bitrate_kbps = 800;
    uint32_t target_gop = 50;
    bool alarm_triggered = false;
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

// Pre-encode software frame decimator for constant full-rate ISP capture.
// Drops frames in software instead of restarting V4L2/ISP sensor FPS.
class SoftwareFrameDecimator {
public:
    bool should_encode(int sensor_fps, int target_fps, bool alarm_triggered);
    void reset() { acc_ = 0; }

private:
    int acc_ = 0;
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_ROI_FSM_HPP_
