#ifndef RK3576_EDGE_VISION_TRACKER_HPP_
#define RK3576_EDGE_VISION_TRACKER_HPP_

#include <vector>

namespace edge_vision {

struct DetectionBox {
    float x = 0.0f;
    float y = 0.0f;
    float w = 0.0f;
    float h = 0.0f;
    float score = 0.0f;
    int class_id = 0;
};

struct TrackedObject {
    int track_id = -1;
    float x = 0.0f;
    float y = 0.0f;
    float w = 0.0f;
    float h = 0.0f;
    float vx = 0.0f;
    float vy = 0.0f;
    float score = 0.0f;
    int class_id = 0;
    int missed_frames = 0;
};

float compute_iou(float ax, float ay, float aw, float ah,
                  float bx, float by, float bw, float bh);

// Lightweight IoU + velocity tracker (board build can swap in full ByteTrack).
class SimpleTracker {
public:
    explicit SimpleTracker(float iou_thresh = 0.30f, int max_missed = 5);
    std::vector<TrackedObject> update(const std::vector<DetectionBox>& dets);
    void reset();

private:
    float iou_thresh_;
    int max_missed_;
    int next_id_ = 1;
    std::vector<TrackedObject> tracks_;
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_TRACKER_HPP_
