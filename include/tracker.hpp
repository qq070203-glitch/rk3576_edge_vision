#ifndef RK3576_EDGE_VISION_TRACKER_HPP_
#define RK3576_EDGE_VISION_TRACKER_HPP_

#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>

namespace byte_track {
class BYTETracker;
}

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
    uint64_t pts_mono_ns = 0;
    uint64_t frame_seq = 0;
};

float compute_iou(float ax, float ay, float aw, float ah,
                  float bx, float by, float bw, float bh);

struct ByteTrackConfig {
    int frame_rate = 25;
    int track_buffer = 30;
    float track_thresh = 0.40f;
    float high_thresh = 0.50f;
    float match_thresh = 0.80f;
};

// Open-source ByteTrack (Vertical-Beach/ByteTrack-cpp) adapter with monotonic
// frame_seq deduplication, class_id preservation, and velocity estimation.
// Designed for single-threaded consumption on the main pipeline thread (lock-free).
class ByteTrackAdapter {
public:
    explicit ByteTrackAdapter(const ByteTrackConfig& cfg = ByteTrackConfig{});
    ~ByteTrackAdapter();

    ByteTrackAdapter(const ByteTrackAdapter&) = delete;
    ByteTrackAdapter& operator=(const ByteTrackAdapter&) = delete;

    // Consumes a detection frame strictly monotonically by frame_seq.
    // Duplicate or out-of-order frame_seq (== 0 or <= last_frame_seq_) is ignored
    // and returns the cached tracks without advancing the Kalman filter.
    const std::vector<TrackedObject>& update(uint64_t frame_seq,
                                             uint64_t pts_mono_ns,
                                             const std::vector<DetectionBox>& dets,
                                             bool* consumed_new = nullptr);

    void reset();

    uint32_t active_tracks() const { return static_cast<uint32_t>(last_tracks_.size()); }
    uint64_t last_frame_seq() const { return last_frame_seq_; }
    uint64_t last_pts_mono_ns() const { return last_pts_mono_ns_; }
    uint64_t consumed_frames() const { return consumed_frames_; }
    uint64_t skipped_duplicates() const { return skipped_duplicates_; }
    const std::vector<TrackedObject>& latest_tracks() const { return last_tracks_; }

private:
    struct TrackHistory {
        int class_id = 0;
        float prev_x = 0.0f;
        float prev_y = 0.0f;
        float vx = 0.0f;
        float vy = 0.0f;
        uint64_t last_seen_seq = 0;
    };

    ByteTrackConfig cfg_;
    std::unique_ptr<byte_track::BYTETracker> tracker_;
    std::vector<TrackedObject> last_tracks_;
    std::unordered_map<int, TrackHistory> history_;
    uint64_t last_frame_seq_ = 0;
    uint64_t last_pts_mono_ns_ = 0;
    uint64_t consumed_frames_ = 0;
    uint64_t skipped_duplicates_ = 0;
};

// Legacy lightweight IoU + velocity tracker kept for compatibility.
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
