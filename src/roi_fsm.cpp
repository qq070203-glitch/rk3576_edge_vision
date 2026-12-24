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
        if (!std::isfinite(t.x) || !std::isfinite(t.y) ||
            !std::isfinite(t.w) || !std::isfinite(t.h) ||
            !std::isfinite(t.vx) || !std::isfinite(t.vy) ||
            !std::isfinite(t.score)) {
            continue;
        }
        if (t.w <= 0.0f || t.h <= 0.0f) continue;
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
    if (max_w < align || max_h < align) {
        out.explicit_clear = true;
        return out;
    }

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

RoiController::RoiController(const EdgeVisionConfig& cfg)
    : roi_mgr_(cfg),
      enable_roi_(cfg.enable_roi),
      codec_(cfg.codec),
      frame_w_(cfg.width),
      frame_h_(cfg.height),
      min_update_interval_ns_(static_cast<uint64_t>(std::max(0, cfg.roi_min_update_interval_ms)) * 1000000ULL),
      deadband_iou_(std::clamp(cfg.roi_deadband_iou, 0.0f, 1.0f)),
      deadband_shift_px_(std::max(0, cfg.roi_deadband_shift_px)),
      stale_timeout_ns_(static_cast<uint64_t>(std::max(50, cfg.roi_stale_timeout_ms)) * 1000000ULL) {
    last_applied_roi_.alignment = RoiManager::alignment_for_codec(codec_);
    last_applied_roi_.explicit_clear = true;
}

void RoiController::reset() {
    has_applied_ = false;
    last_apply_mono_ns_ = 0;
    last_applied_roi_ = RoiConfig{};
    last_applied_roi_.alignment = RoiManager::alignment_for_codec(codec_);
    last_applied_roi_.explicit_clear = true;
    stats_ = RoiControllerStats{};
}

bool RoiController::is_within_deadband(const RoiConfig& prev, const RoiConfig& next) const {
    if (prev.explicit_clear != next.explicit_clear) return false;
    if (prev.explicit_clear && next.explicit_clear) return true;
    if (prev.regions.size() != next.regions.size()) return false;

    for (size_t i = 0; i < prev.regions.size(); ++i) {
        const auto& a = prev.regions[i];
        const auto& b = next.regions[i];
        if (a.qp_offset != b.qp_offset) return false;

        float iou = compute_iou(static_cast<float>(a.x), static_cast<float>(a.y),
                                static_cast<float>(a.w), static_cast<float>(a.h),
                                static_cast<float>(b.x), static_cast<float>(b.y),
                                static_cast<float>(b.w), static_cast<float>(b.h));
        if (iou < deadband_iou_) return false;

        int dx1 = std::abs(a.x - b.x);
        int dy1 = std::abs(a.y - b.y);
        int dx2 = std::abs((a.x + a.w) - (b.x + b.w));
        int dy2 = std::abs((a.y + a.h) - (b.y + b.h));
        int max_shift = std::max({dx1, dy1, dx2, dy2});
        if (max_shift > deadband_shift_px_) return false;
    }
    return true;
}

bool RoiController::evaluate_and_apply(const std::vector<TrackedObject>& tracks,
                                       int src_width, int src_height,
                                       uint64_t now_mono_ns,
                                       uint64_t last_det_mono_ns,
                                       const ApplyFn& apply_fn) {
    stats_.tracker_active_tracks = static_cast<uint32_t>(tracks.size());

    const bool is_stale = (last_det_mono_ns > 0 &&
                           now_mono_ns > last_det_mono_ns &&
                           (now_mono_ns - last_det_mono_ns) >= stale_timeout_ns_);

    RoiConfig candidate;
    candidate.alignment = RoiManager::alignment_for_codec(codec_);

    if (!enable_roi_ || is_stale || tracks.empty()) {
        candidate.explicit_clear = true;
    } else if (src_width > 0 && src_height > 0 &&
               (src_width != frame_w_ || src_height != frame_h_)) {
        const float sx = static_cast<float>(frame_w_) / static_cast<float>(src_width);
        const float sy = static_cast<float>(frame_h_) / static_cast<float>(src_height);
        std::vector<TrackedObject> mapped;
        mapped.reserve(tracks.size());
        for (const auto& t : tracks) {
            TrackedObject mt = t;
            mt.x *= sx;
            mt.y *= sy;
            mt.w *= sx;
            mt.h *= sy;
            mt.vx *= sx;
            mt.vy *= sy;
            mapped.push_back(mt);
        }
        candidate = roi_mgr_.build_roi_config(mapped);
    } else {
        candidate = roi_mgr_.build_roi_config(tracks);
    }

    // Safe fallback clear path: skip duplicate clears, but never delay an active->clear transition.
    if (candidate.explicit_clear) {
        if (has_applied_ && last_applied_roi_.explicit_clear) {
            ++stats_.roi_throttled_total;
            return false;
        }
    } else if (has_applied_ && !last_applied_roi_.explicit_clear) {
        // Throttle active->active updates by minimum interval and IoU/shift deadband.
        if (min_update_interval_ns_ > 0 &&
            now_mono_ns >= last_apply_mono_ns_ &&
            (now_mono_ns - last_apply_mono_ns_) < min_update_interval_ns_) {
            ++stats_.roi_throttled_total;
            return false;
        }
        if (is_within_deadband(last_applied_roi_, candidate)) {
            ++stats_.roi_throttled_total;
            return false;
        }
    }

    const bool ok = apply_fn ? apply_fn(candidate) : true;
    if (ok) {
        ++stats_.roi_updates_total;
        last_applied_roi_ = std::move(candidate);
        last_apply_mono_ns_ = now_mono_ns;
        has_applied_ = true;
        stats_.active_roi_count = static_cast<uint32_t>(last_applied_roi_.regions.size());
        return true;
    }

    ++stats_.roi_apply_err_cnt;
    return false;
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
                    // Trigger alarm pre-record & active bitrate/GOP on IDLE -> ACTIVE
                    d.alarm_triggered = true;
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

bool SoftwareFrameDecimator::should_encode(int sensor_fps, int target_fps, bool alarm_triggered) {
    if (sensor_fps <= 0) return true;
    if (target_fps <= 0) target_fps = 1;
    if (alarm_triggered) {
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
