#ifndef RK3576_EDGE_VISION_AV_SYNC_HPP_
#define RK3576_EDGE_VISION_AV_SYNC_HPP_

#include <cstdint>
#include <deque>
#include <mutex>
#include <vector>

namespace edge_vision {

struct AvSyncConfig {
    uint32_t sample_rate = 16000;
    uint32_t channels = 1;
    bool enable_compensation = true;
    // Maximum fractional resample micro-adjustment (+/- ppm).
    // 2000 ppm (+/-0.2%) stays well below human pitch-perception threshold (~3000 ppm)
    // while pulling a 40 ms phase offset back inside deadband in <= 25 s.
    double max_comp_ppm = 2000.0;
    // Phase deadband (ms) below which proportional pull-in is zeroed (feedforward drift remains active).
    double deadband_ms = 2.0;
    // Proportional gain (ppm per ms of phase error).
    // 200 ppm/ms saturates at 2000 ppm for |excess| >= 10 ms and gives tau = 5 s,
    // pulling a 40 ms disturbance below 5 ms in ~20 s (<= 25 s target).
    double kp_ppm_per_ms = 200.0;
    // Sliding window length (number of hardware audio frames) for OLS crystal drift estimation.
    size_t drift_window_frames = 250; // ~5 s at 50 Hz
    // Minimum frames required in OLS window before updating drift_ppm.
    size_t drift_min_frames = 50; // ~1 s at 50 Hz
};

struct AvSyncStats {
    bool initialized = false;
    bool compensation_enabled = true;
    bool in_silence_hold = false;
    double drift_ppm = 0.0;
    double drift_ms_per_min = 0.0;
    double resample_ratio = 1.0;
    double av_sync_offset_ms = 0.0;
    double max_abs_offset_ms = 0.0;
    uint64_t audio_frames_in = 0;
    uint64_t audio_frames_silence = 0;
    uint64_t video_frames_aligned = 0;
    uint64_t total_in_samples = 0;
    uint64_t total_out_samples = 0;
    uint64_t audio_pts_regressions = 0;
    uint64_t video_pts_regressions = 0;
    uint64_t window_resets = 0;
    uint64_t last_audio_pts_ns = 0;
    uint64_t last_video_pts_ns = 0;
};

struct SyncedAudioOutput {
    uint64_t pts_mono_ns = 0;
    uint32_t sample_rate = 16000;
    uint32_t channels = 1;
    bool is_silence = false;
    double av_sync_offset_ms = 0.0;
    double drift_ppm = 0.0;
    double resample_ratio = 1.0;
    // Reusable PCM buffer (S16_LE interleaved) populated by process_audio().
    std::vector<int16_t> pcm;
};

// Audio-Master Clock & Clock-Drift Compensator (Step 4.2):
// - Maintains a strictly monotonic audio-master timeline derived from cumulative output samples,
//   seamlessly continuous across hardware ALSA PCM frames and Step 4.1 silence fallback frames.
// - Estimates USB audio crystal drift vs CLOCK_MONOTONIC (video capture clock) via sliding-window
//   OLS linear regression (rejecting XRUN/replug outliers and holding slope during silence).
// - Smoothly compensates drift and phase error via bounded fractional linear-interpolation
//   resampling (no whole-frame drop/dup pops, no PTS regressions).
// - Thread-safe: audio capture thread calls process_audio(); video main thread calls
//   align_video_pts() and stats().
class AvSyncController {
public:
    explicit AvSyncController(const AvSyncConfig& cfg = AvSyncConfig{});

    // Processes an incoming audio frame (real ALSA PCM or silence fallback).
    // Writes the resampled/synced PCM into `out->pcm` (reusing its heap capacity).
    void process_audio(const int16_t* in_pcm,
                       size_t in_frames,
                       uint64_t wall_mono_ns,
                       bool is_silence,
                       SyncedAudioOutput* out);

    // Maps a raw video CLOCK_MONOTONIC timestamp into the unified audio-master sync domain
    // and updates the signed A/V sync offset telemetry (target |offset| < 40 ms).
    uint64_t align_video_pts(uint64_t video_raw_pts_ns, double* offset_ms_out = nullptr);

    // Resets all clock state (for unit tests or stream restart).
    void reset();

    AvSyncStats stats() const;

private:
    struct DriftSample {
        uint64_t wall_ns = 0;
        double raw_audio_ns = 0.0;
    };

    void update_drift_estimator_locked(uint64_t wall_ns, size_t in_frames, bool is_silence);
    void resample_pcm_locked(const int16_t* in_pcm,
                             size_t in_frames,
                             double ratio,
                             std::vector<int16_t>* out_pcm);

    AvSyncConfig cfg_;
    double ns_per_sample_ = 0.0;

    mutable std::mutex mtx_;
    bool initialized_ = false;
    bool in_silence_hold_ = false;
    uint64_t anchor_wall_ns_ = 0;
    uint64_t last_wall_ns_ = 0;
    uint64_t last_hw_wall_ns_ = 0;
    double raw_hw_audio_ns_ = 0.0;

    // Sliding OLS window for crystal drift estimation (hardware PCM frames only).
    std::deque<DriftSample> drift_window_;
    double drift_ppm_ = 0.0;
    double resample_ratio_ = 1.0;

    // Resampler persistent state across 20 ms frame boundaries (zero clicks/pops).
    double frac_pos_ = 0.0;
    bool has_prev_sample_ = false;
    std::vector<int16_t> prev_sample_;

    // Audio-master cumulative output clock and monotonic guards.
    uint64_t total_in_samples_ = 0;
    uint64_t total_out_samples_ = 0;
    uint64_t last_audio_pts_ns_ = 0;
    uint64_t last_audio_end_pts_ns_ = 0;
    uint64_t last_audio_wall_ns_ = 0;
    uint64_t last_video_pts_ns_ = 0;

    double av_sync_offset_ms_ = 0.0;
    double max_abs_offset_ms_ = 0.0;

    uint64_t audio_frames_in_ = 0;
    uint64_t audio_frames_silence_ = 0;
    uint64_t video_frames_aligned_ = 0;
    uint64_t audio_pts_regressions_ = 0;
    uint64_t video_pts_regressions_ = 0;
    uint64_t window_resets_ = 0;
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_AV_SYNC_HPP_
