#include "tracker.hpp"

#include <algorithm>
#include <vector>

namespace edge_vision {

float compute_iou(float ax, float ay, float aw, float ah,
                  float bx, float by, float bw, float bh) {
    float ix1 = std::max(ax, bx);
    float iy1 = std::max(ay, by);
    float ix2 = std::min(ax + aw, bx + bw);
    float iy2 = std::min(ay + ah, by + bh);
    float iw = std::max(0.0f, ix2 - ix1);
    float ih = std::max(0.0f, iy2 - iy1);
    float inter = iw * ih;
    float area_a = std::max(0.0f, aw) * std::max(0.0f, ah);
    float area_b = std::max(0.0f, bw) * std::max(0.0f, bh);
    float uni = area_a + area_b - inter;
    return uni > 1e-5f ? (inter / uni) : 0.0f;
}

SimpleTracker::SimpleTracker(float iou_thresh, int max_missed)
    : iou_thresh_(iou_thresh), max_missed_(max_missed) {}

void SimpleTracker::reset() {
    tracks_.clear();
    next_id_ = 1;
}

std::vector<TrackedObject> SimpleTracker::update(const std::vector<DetectionBox>& dets) {
    std::vector<bool> det_matched(dets.size(), false);
    std::vector<TrackedObject> next_tracks;
    next_tracks.reserve(tracks_.size() + dets.size());

    for (auto& t : tracks_) {
        float pred_x = t.x + t.vx;
        float pred_y = t.y + t.vy;
        int best_idx = -1;
        float best_iou = iou_thresh_;

        for (size_t i = 0; i < dets.size(); ++i) {
            if (det_matched[i]) continue;
            float iou = compute_iou(pred_x, pred_y, t.w, t.h,
                                    dets[i].x, dets[i].y, dets[i].w, dets[i].h);
            if (iou >= best_iou) {
                best_iou = iou;
                best_idx = static_cast<int>(i);
            }
        }

        if (best_idx >= 0) {
            det_matched[static_cast<size_t>(best_idx)] = true;
            const auto& d = dets[static_cast<size_t>(best_idx)];
            float new_vx = 0.5f * t.vx + 0.5f * (d.x - t.x);
            float new_vy = 0.5f * t.vy + 0.5f * (d.y - t.y);
            t.x = d.x;
            t.y = d.y;
            t.w = d.w;
            t.h = d.h;
            t.vx = new_vx;
            t.vy = new_vy;
            t.score = d.score;
            t.class_id = d.class_id;
            t.missed_frames = 0;
            next_tracks.push_back(t);
        } else if (++t.missed_frames <= max_missed_) {
            t.x = pred_x;
            t.y = pred_y;
            next_tracks.push_back(t);
        }
    }

    for (size_t i = 0; i < dets.size(); ++i) {
        if (det_matched[i]) continue;
        const auto& d = dets[i];
        TrackedObject nt;
        nt.track_id = next_id_++;
        nt.x = d.x;
        nt.y = d.y;
        nt.w = d.w;
        nt.h = d.h;
        nt.score = d.score;
        nt.class_id = d.class_id;
        next_tracks.push_back(nt);
    }

    tracks_ = std::move(next_tracks);
    return tracks_;
}

} // namespace edge_vision
