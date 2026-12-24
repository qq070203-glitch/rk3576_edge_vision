#include "tracker.hpp"

#include "ByteTrack/BYTETracker.h"

#include <algorithm>
#include <cmath>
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

ByteTrackAdapter::ByteTrackAdapter(const ByteTrackConfig& cfg)
    : cfg_(cfg),
      tracker_(std::make_unique<byte_track::BYTETracker>(
          std::max(1, cfg.frame_rate),
          std::max(1, cfg.track_buffer),
          std::clamp(cfg.track_thresh, 0.01f, 0.99f),
          std::clamp(cfg.high_thresh, std::clamp(cfg.track_thresh, 0.01f, 0.99f), 0.99f),
          std::clamp(cfg.match_thresh, 0.10f, 0.99f))) {}

ByteTrackAdapter::~ByteTrackAdapter() = default;

void ByteTrackAdapter::reset() {
    tracker_ = std::make_unique<byte_track::BYTETracker>(
        std::max(1, cfg_.frame_rate),
        std::max(1, cfg_.track_buffer),
        std::clamp(cfg_.track_thresh, 0.01f, 0.99f),
        std::clamp(cfg_.high_thresh, std::clamp(cfg_.track_thresh, 0.01f, 0.99f), 0.99f),
        std::clamp(cfg_.match_thresh, 0.10f, 0.99f));
    last_tracks_.clear();
    history_.clear();
    last_frame_seq_ = 0;
    last_pts_mono_ns_ = 0;
    consumed_frames_ = 0;
    skipped_duplicates_ = 0;
}

const std::vector<TrackedObject>& ByteTrackAdapter::update(
    uint64_t frame_seq,
    uint64_t pts_mono_ns,
    const std::vector<DetectionBox>& dets,
    bool* consumed_new) {
    if (frame_seq == 0 || frame_seq <= last_frame_seq_) {
        if (consumed_new) *consumed_new = false;
        ++skipped_duplicates_;
        return last_tracks_;
    }

    last_frame_seq_ = frame_seq;
    last_pts_mono_ns_ = pts_mono_ns;
    ++consumed_frames_;
    if (consumed_new) *consumed_new = true;

    std::vector<byte_track::Object> objs;
    objs.reserve(dets.size());
    std::vector<DetectionBox> valid_dets;
    valid_dets.reserve(dets.size());

    for (const auto& d : dets) {
        if (!std::isfinite(d.x) || !std::isfinite(d.y) ||
            !std::isfinite(d.w) || !std::isfinite(d.h) ||
            !std::isfinite(d.score)) {
            continue;
        }
        if (d.w <= 0.0f || d.h <= 0.0f || d.score < 0.0f) {
            continue;
        }
        objs.emplace_back(byte_track::Rect<float>(d.x, d.y, d.w, d.h),
                          d.class_id,
                          std::clamp(d.score, 0.0f, 1.0f));
        valid_dets.push_back(d);
    }

    auto stracks = tracker_->update(objs);

    std::vector<TrackedObject> next_tracks;
    next_tracks.reserve(stracks.size());

    for (const auto& st : stracks) {
        if (!st) continue;
        const auto& rc = st->getRect();
        const float rx = rc.x();
        const float ry = rc.y();
        const float rw = rc.width();
        const float rh = rc.height();
        if (!std::isfinite(rx) || !std::isfinite(ry) ||
            !std::isfinite(rw) || !std::isfinite(rh) ||
            rw <= 0.0f || rh <= 0.0f) {
            continue;
        }

        const int tid = static_cast<int>(st->getTrackId());
        TrackedObject obj;
        obj.track_id = tid;
        obj.x = rx;
        obj.y = ry;
        obj.w = rw;
        obj.h = rh;
        obj.score = st->getScore();
        obj.missed_frames = 0;
        obj.pts_mono_ns = pts_mono_ns;
        obj.frame_seq = frame_seq;

        // Recover class_id from best-matching detection box (STrack does not store class_id).
        int matched_class = -1;
        float best_iou = 0.25f;
        for (const auto& d : valid_dets) {
            float iou = compute_iou(rx, ry, rw, rh, d.x, d.y, d.w, d.h);
            if (iou >= best_iou) {
                best_iou = iou;
                matched_class = d.class_id;
            }
        }

        auto it = history_.find(tid);
        if (it != history_.end()) {
            TrackHistory& h = it->second;
            if (matched_class >= 0) {
                h.class_id = matched_class;
            }
            obj.class_id = h.class_id;
            float dx = rx - h.prev_x;
            float dy = ry - h.prev_y;
            h.vx = 0.5f * h.vx + 0.5f * dx;
            h.vy = 0.5f * h.vy + 0.5f * dy;
            h.prev_x = rx;
            h.prev_y = ry;
            h.last_seen_seq = frame_seq;
            obj.vx = h.vx;
            obj.vy = h.vy;
        } else {
            TrackHistory h;
            h.class_id = matched_class >= 0 ? matched_class : 0;
            h.prev_x = rx;
            h.prev_y = ry;
            h.last_seen_seq = frame_seq;
            history_.emplace(tid, h);
            obj.class_id = h.class_id;
        }

        next_tracks.push_back(obj);
    }

    // Prune stale history entries so long-running daemons never leak memory.
    const uint64_t prune_horizon = static_cast<uint64_t>(std::max(10, cfg_.track_buffer * 2));
    for (auto it = history_.begin(); it != history_.end(); ) {
        if (frame_seq > it->second.last_seen_seq &&
            (frame_seq - it->second.last_seen_seq) > prune_horizon) {
            it = history_.erase(it);
        } else {
            ++it;
        }
    }

    last_tracks_ = std::move(next_tracks);
    return last_tracks_;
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
