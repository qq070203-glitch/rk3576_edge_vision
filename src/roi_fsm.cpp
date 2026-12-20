#include "roi_fsm.hpp"

#include <algorithm>
#include <cmath>

namespace edge_vision {

namespace {
int align_down(int v, int align) {
    return (v / align) * align;
}
int align_up(int v, int align) {
    return ((v + align - 1) / align) * align;
}
} // namespace

RoiManager::RoiManager(const EdgeVisionConfig& cfg)
    : enable_roi_(cfg.enable_roi),
      codec_(cfg.codec),
      frame_w_(cfg.width),
      frame_h_(cfg.height),
      max_count_(cfg.roi_max_count),
      iou_merge_thresh_(cfg.roi_iou_merge_thresh),
      qp_offset_(cfg.roi_qp_offset),
      predict_frames_(cfg.roi_predict_frames) {}

RoiConfig RoiManager::build_roi_config(const std::vector<TrackedObject>& tracks) const {
    RoiConfig out;
    out.alignment = alignment_for_codec(codec_);

    if (!enable_roi_ || tracks.empty()) {
        // Explicit empty ROI clear for RK3576 VEPU510 (number = 0)
        out.explicit_clear = true;
        return out;
    }

    struct RawBox {
        float x1, y1, x2, y2;
        float score;
    };

    std::vector<RawBox> boxes;
    boxes.reserve(tracks.size());
    for (const auto& t : tracks) {
        float px = t.x + t.vx * static_cast<float>(predict_frames_);
        float py = t.y + t.vy * static_cast<float>(predict_frames_);
        float x1 = std::clamp(px, 0.0f, static_cast<float>(frame_w_));
        float y1 = std::clamp(py, 0.0f, static_cast<float>(frame_h_));
        float x2 = std::clamp(px + t.w, 0.0f, static_cast<float>(frame_w_));
        float y2 = std::clamp(py + t.h, 0.0f, static_cast<float>(frame_h_));
        if (x2 - x1 < 4.0f || y2 - y1 < 4.0f) continue;
        boxes.push_back({x1, y1, x2, y2, t.score});
    }

    if (boxes.empty()) {
        out.explicit_clear = true;
        return out;
    }

    // Sort by confidence descending before greedy IoU union merging
    std::sort(boxes.begin(), boxes.end(),
              [](const RawBox& a, const RawBox& b) { return a.score > b.score; });

    std::vector<RawBox> merged;
    merged.reserve(boxes.size());
    for (const auto& b : boxes) {
        bool absorbed = false;
        for (auto& m : merged) {
            float iou = compute_iou(m.x1, m.y1, m.x2 - m.x1, m.y2 - m.y1,
                                    b.x1, b.y1, b.x2 - b.x1, b.y2 - b.y1);
            if (iou >= iou_merge_thresh_) {
                m.x1 = std::min(m.x1, b.x1);
                m.y1 = std::min(m.y1, b.y1);
                m.x2 = std::max(m.x2, b.x2);
                m.y2 = std::max(m.y2, b.y2);
                m.score = std::max(m.score, b.score);
                absorbed = true;
                break;
            }
        }
        if (!absorbed) merged.push_back(b);
    }

    // Sort by priority (score * slight area bias) and cap at Top-K (default 8)
    std::sort(merged.begin(), merged.end(),
              [](const RawBox& a, const RawBox& b) { return a.score > b.score; });
    if (static_cast<int>(merged.size()) > max_count_) {
        merged.resize(static_cast<size_t>(max_count_));
    }

    const int align = out.alignment;
    const int max_w = align_down(frame_w_, align);
    const int max_h = align_down(frame_h_, align);

    out.regions.reserve(merged.size());
    for (const auto& m : merged) {
        int ax1 = align_down(static_cast<int>(std::floor(m.x1)), align);
        int ay1 = align_down(static_cast<int>(std::floor(m.y1)), align);
        int ax2 = align_up(static_cast<int>(std::ceil(m.x2)), align);
        int ay2 = align_up(static_cast<int>(std::ceil(m.y2)), align);

        ax1 = std::clamp(ax1, 0, std::max(0, max_w - align));
        ay1 = std::clamp(ay1, 0, std::max(0, max_h - align));
        ax2 = std::clamp(ax2, ax1 + align, max_w);
        ay2 = std::clamp(ay2, ay1 + align, max_h);

        if (ax2 <= ax1 || ay2 <= ay1) continue;

        RoiRegion r;
        r.x = ax1;
        r.y = ay1;
        r.w = ax2 - ax1;
        r.h = ay2 - ay1;
        r.qp_offset = qp_offset_;
        r.score = m.score;
        out.regions.push_back(r);
    }

    out.explicit_clear = out.regions.empty();
    return out;
}

EventBitrateFsm::EventBitrateFsm(const EdgeVisionConfig& cfg)
    : enable_event_bitrate_(cfg.enable_event_bitrate),
      idle_fps_(cfg.idle_fps),
      active_fps_(cfg.active_fps),
      idle_bitrate_kbps_(cfg.idle_bitrate_kbps),
      active_bitrate_kbps_(cfg.active_bitrate_kbps),
      idle_gop_(cfg.idle_gop),
      active_gop_(cfg.active_gop),
      idr_min_qp_(cfg.idr_min_qp),
      idr_max_qp_(cfg.idr_max_qp),
      confirm_frames_(cfg.fsm_confirm_frames),
      cooldown_ns_(static_cast<uint64_t>(cfg.fsm_cooldown_sec) * 1000000000ULL) {}

EncoderDirective EventBitrateFsm::step(bool has_target, uint64_t now_mono_ns) {
    EncoderDirective d;
    d.idr_min_qp = idr_min_qp_;
    d.idr_max_qp = idr_max_qp_;

    if (!enable_event_bitrate_) {
        state_ = IPC_FSM_ACTIVE;
        d.state = state_;
        d.target_fps = active_fps_;
        d.target_bitrate_kbps = active_bitrate_kbps_;
        d.target_gop = active_gop_;
        return d;
    }

    switch (state_) {
        case IPC_FSM_IDLE:
            if (has_target) {
                if (++consecutive_target_frames_ >= confirm_frames_) {
                    state_ = IPC_FSM_ACTIVE;
                    last_target_ns_ = now_mono_ns;
                    consecutive_target_frames_ = 0;
                    // Force IDR on IDLE -> ACTIVE with clamped idr_min_qp to prevent bitrate spike
                    d.force_idr = true;
                }
            } else {
                consecutive_target_frames_ = 0;
            }
            break;

        case IPC_FSM_ACTIVE:
            if (has_target) {
                last_target_ns_ = now_mono_ns;
            } else {
                state_ = IPC_FSM_COOLDOWN;
            }
            break;

        case IPC_FSM_COOLDOWN:
            if (has_target) {
                state_ = IPC_FSM_ACTIVE;
                last_target_ns_ = now_mono_ns;
            } else if (now_mono_ns >= last_target_ns_ &&
                       (now_mono_ns - last_target_ns_) >= cooldown_ns_) {
                state_ = IPC_FSM_IDLE;
            }
            break;
    }

    d.state = state_;
    if (state_ == IPC_FSM_IDLE) {
        d.target_fps = idle_fps_;
        d.target_bitrate_kbps = idle_bitrate_kbps_;
        d.target_gop = idle_gop_;
    } else {
        d.target_fps = active_fps_;
        d.target_bitrate_kbps = active_bitrate_kbps_;
        d.target_gop = active_gop_;
    }
    return d;
}

RtcpAimdController::RtcpAimdController(const EdgeVisionConfig& cfg)
    : enable_rtcp_adapt_(cfg.enable_rtcp_adapt),
      damping_ns_(static_cast<uint64_t>(cfg.rtcp_damping_sec) * 1000000000ULL),
      loss_degrade_pct_(cfg.rtcp_loss_degrade_pct),
      min_bitrate_kbps_(cfg.rtcp_min_bitrate_kbps),
      max_bitrate_kbps_(cfg.active_bitrate_kbps),
      current_cap_kbps_(cfg.active_bitrate_kbps) {}

uint32_t RtcpAimdController::update(uint32_t desired_bitrate_kbps, float loss_pct,
                                    float jitter_ms, uint64_t now_mono_ns,
                                    bool* preserve_roi_priority) {
    if (!enable_rtcp_adapt_) {
        if (preserve_roi_priority) *preserve_roi_priority = false;
        return desired_bitrate_kbps;
    }

    bool congested = (loss_pct >= loss_degrade_pct_) || (jitter_ms >= 80.0f);
    if (preserve_roi_priority) *preserve_roi_priority = congested;

    bool damping_elapsed = (last_adjust_ns_ == 0) ||
                           (now_mono_ns >= last_adjust_ns_ && (now_mono_ns - last_adjust_ns_) >= damping_ns_);

    if (damping_elapsed) {
        if (loss_pct >= 20.0f) {
            current_cap_kbps_ = std::max(min_bitrate_kbps_, current_cap_kbps_ * 6 / 10);
            last_adjust_ns_ = now_mono_ns;
        } else if (congested) {
            current_cap_kbps_ = std::max(min_bitrate_kbps_, current_cap_kbps_ * 3 / 4);
            last_adjust_ns_ = now_mono_ns;
        } else if (loss_pct < 1.0f) {
            uint32_t step = std::max(100U, max_bitrate_kbps_ / 10);
            current_cap_kbps_ = std::min(max_bitrate_kbps_, current_cap_kbps_ + step);
            last_adjust_ns_ = now_mono_ns;
        }
    }

    return std::min(desired_bitrate_kbps, current_cap_kbps_);
}

bool SoftwareFrameDecimator::should_encode(int sensor_fps, int target_fps, bool force_idr) {
    if (sensor_fps <= 0) return true;
    if (target_fps <= 0) target_fps = 1;
    if (force_idr) {
        acc_ = 0;
        return true;
    }
    if (target_fps >= sensor_fps) {
        acc_ = 0;
        return true;
    }
    acc_ += target_fps;
    if (acc_ >= sensor_fps) {
        acc_ -= sensor_fps;
        return true;
    }
    return false;
}

} // namespace edge_vision
