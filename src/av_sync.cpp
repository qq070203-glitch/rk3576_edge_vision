#include "av_sync.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace edge_vision {

namespace {

constexpr double kNsPerSec = 1e9;
constexpr double kNsPerMs = 1e6;
constexpr double kMaxPhysicalDriftPpm = 5000.0;
constexpr double kDriftEwmaAlpha = 0.25;
// Gaps larger than 120 ms between consecutive hardware frames indicate XRUN/replug
// discontinuity; reset the OLS regression window while preserving last valid drift_ppm.
constexpr uint64_t kMaxContinuousGapNs = 120000000ULL;

int16_t clamp_s16(double v) {
    if (v > 32767.0) return 32767;
    if (v < -32768.0) return -32768;
    return static_cast<int16_t>(std::lrint(v));
}

} // namespace

AvSyncController::AvSyncController(const AvSyncConfig& cfg)
    : cfg_(cfg) {
    if (cfg_.sample_rate < 8000U) cfg_.sample_rate = 8000U;
    if (cfg_.channels < 1U) cfg_.channels = 1U;
    if (cfg_.max_comp_ppm < 100.0) cfg_.max_comp_ppm = 100.0;
    if (cfg_.max_comp_ppm > 5000.0) cfg_.max_comp_ppm = 5000.0;
    if (cfg_.deadband_ms < 0.0) cfg_.deadband_ms = 0.0;
    if (cfg_.kp_ppm_per_ms < 1.0) cfg_.kp_ppm_per_ms = 1.0;
    if (cfg_.drift_window_frames < 20U) cfg_.drift_window_frames = 20U;
    if (cfg_.drift_min_frames < 10U) cfg_.drift_min_frames = 10U;
    if (cfg_.drift_min_frames > cfg_.drift_window_frames) {
        cfg_.drift_min_frames = cfg_.drift_window_frames;
    }

    ns_per_sample_ = kNsPerSec / static_cast<double>(cfg_.sample_rate);
    prev_sample_.assign(cfg_.channels, 0);
}

void AvSyncController::reset() {
    std::lock_guard<std::mutex> lk(mtx_);
    initialized_ = false;
    in_silence_hold_ = false;
    anchor_wall_ns_ = 0;
    last_wall_ns_ = 0;
    last_hw_wall_ns_ = 0;
    raw_hw_audio_ns_ = 0.0;
    drift_window_.clear();
    drift_ppm_ = 0.0;
    resample_ratio_ = 1.0;
    frac_pos_ = 0.0;
    has_prev_sample_ = false;
    std::fill(prev_sample_.begin(), prev_sample_.end(), static_cast<int16_t>(0));
    total_in_samples_ = 0;
    total_out_samples_ = 0;
    last_audio_pts_ns_ = 0;
    last_audio_end_pts_ns_ = 0;
    last_audio_wall_ns_ = 0;
    last_video_pts_ns_ = 0;
    av_sync_offset_ms_ = 0.0;
    max_abs_offset_ms_ = 0.0;
    audio_frames_in_ = 0;
    audio_frames_silence_ = 0;
    video_frames_aligned_ = 0;
    audio_pts_regressions_ = 0;
    video_pts_regressions_ = 0;
    window_resets_ = 0;
}

void AvSyncController::update_drift_estimator_locked(uint64_t wall_ns,
                                                     size_t in_frames,
                                                     bool is_silence) {
    if (is_silence) {
        if (!in_silence_hold_) {
            in_silence_hold_ = true;
            if (!drift_window_.empty()) {
                drift_window_.clear();
                ++window_resets_;
            }
            last_hw_wall_ns_ = 0;
        }
        return;
    }

    const double frame_dur_ns = static_cast<double>(in_frames) * ns_per_sample_;

    // Reset OLS window on first hardware frame, recovery from silence, or large timing gap.
    if (in_silence_hold_ || last_hw_wall_ns_ == 0 ||
        wall_ns <= last_hw_wall_ns_ ||
        (wall_ns - last_hw_wall_ns_) > kMaxContinuousGapNs) {
        in_silence_hold_ = false;
        if (!drift_window_.empty()) {
            drift_window_.clear();
            ++window_resets_;
        }
        raw_hw_audio_ns_ = static_cast<double>(wall_ns);
        last_hw_wall_ns_ = wall_ns;
        drift_window_.push_back(DriftSample{wall_ns, raw_hw_audio_ns_});
        return;
    }

    raw_hw_audio_ns_ += frame_dur_ns;
    last_hw_wall_ns_ = wall_ns;
    drift_window_.push_back(DriftSample{wall_ns, raw_hw_audio_ns_});
    while (drift_window_.size() > cfg_.drift_window_frames) {
        drift_window_.pop_front();
    }

    if (drift_window_.size() < cfg_.drift_min_frames) {
        return;
    }

    // Ordinary Least Squares (OLS) linear regression on:
    //   x_i = (wall_i - wall_0) in seconds
    //   y_i = (raw_audio_i - wall_i) - (raw_audio_0 - wall_0) in microseconds (= ppm * sec)
    // Slope dy/dx directly yields crystal drift in ppm!
    const uint64_t x0 = drift_window_.front().wall_ns;
    const double y0 = drift_window_.front().raw_audio_ns - static_cast<double>(x0);

    const size_t n = drift_window_.size();
    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_xx = 0.0;
    double sum_xy = 0.0;

    for (const auto& s : drift_window_) {
        const double x = static_cast<double>(s.wall_ns - x0) / kNsPerSec;
        const double y = ((s.raw_audio_ns - static_cast<double>(s.wall_ns)) - y0) / 1e3; // us
        sum_x += x;
        sum_y += y;
        sum_xx += x * x;
        sum_xy += x * y;
    }

    const double dn = static_cast<double>(n);
    const double denom = dn * sum_xx - sum_x * sum_x;
    if (denom <= 1e-9) {
        return;
    }

    double slope_ppm = (dn * sum_xy - sum_x * sum_y) / denom;
    slope_ppm = std::clamp(slope_ppm, -kMaxPhysicalDriftPpm, kMaxPhysicalDriftPpm);

    if (drift_window_.size() == cfg_.drift_min_frames && drift_ppm_ == 0.0) {
        drift_ppm_ = slope_ppm;
    } else {
        drift_ppm_ = (1.0 - kDriftEwmaAlpha) * drift_ppm_ + kDriftEwmaAlpha * slope_ppm;
    }
}

void AvSyncController::resample_pcm_locked(const int16_t* in_pcm,
                                           size_t in_frames,
                                           double ratio,
                                           std::vector<int16_t>* out_pcm) {
    out_pcm->clear();
    if (!in_pcm || in_frames == 0) {
        return;
    }

    const uint32_t ch = cfg_.channels;
    const size_t est_out = static_cast<size_t>(std::ceil(static_cast<double>(in_frames) / std::max(0.5, ratio))) + 4U;
    if (out_pcm->capacity() < est_out * ch) {
        out_pcm->reserve(est_out * ch);
    }

    // Fast path when compensation is disabled or ratio is unity and phase is aligned.
    if (!cfg_.enable_compensation || (std::fabs(ratio - 1.0) < 1e-9 && std::fabs(frac_pos_) < 1e-9)) {
        out_pcm->assign(in_pcm, in_pcm + in_frames * ch);
        for (uint32_t c = 0; c < ch; ++c) {
            prev_sample_[c] = in_pcm[(in_frames - 1U) * ch + c];
        }
        has_prev_sample_ = true;
        frac_pos_ = 0.0;
        return;
    }

    if (!has_prev_sample_) {
        for (uint32_t c = 0; c < ch; ++c) {
            prev_sample_[c] = in_pcm[c];
        }
        has_prev_sample_ = true;
        frac_pos_ = 0.0;
    }

    // Virtual buffer indexing:
    //   index 0         -> prev_sample_ (last sample of previous frame)
    //   index 1..N      -> in_pcm[0..N-1]
    // Current read position `pos` starts at `1.0 + frac_pos_` where `frac_pos_ in [0, 1)`
    // (or slightly negative if previous step landed in [N-1, N)).
    // Valid interpolation range for this block: pos <= static_cast<double>(in_frames).
    double pos = 1.0 + frac_pos_;
    const double limit = static_cast<double>(in_frames);

    while (pos <= limit + 1e-12) {
        const double clamped_pos = std::min(pos, limit);
        const size_t idx0 = static_cast<size_t>(std::floor(clamped_pos));
        const size_t idx1 = std::min(idx0 + 1U, in_frames);
        const double alpha = clamped_pos - static_cast<double>(idx0);

        for (uint32_t c = 0; c < ch; ++c) {
            const double s0 = (idx0 == 0)
                                  ? static_cast<double>(prev_sample_[c])
                                  : static_cast<double>(in_pcm[(idx0 - 1U) * ch + c]);
            const double s1 = (idx1 == 0)
                                  ? static_cast<double>(prev_sample_[c])
                                  : static_cast<double>(in_pcm[(idx1 - 1U) * ch + c]);
            out_pcm->push_back(clamp_s16(s0 + (s1 - s0) * alpha));
        }
        pos += ratio;
    }

    // Save tail sample and wrap residual fractional phase for seamless next-frame continuation.
    for (uint32_t c = 0; c < ch; ++c) {
        prev_sample_[c] = in_pcm[(in_frames - 1U) * ch + c];
    }
    frac_pos_ = (pos - limit) - 1.0;
    if (frac_pos_ < -0.999) frac_pos_ = -0.999;
    if (frac_pos_ > 0.999) frac_pos_ = 0.999;
}

void AvSyncController::process_audio(const int16_t* in_pcm,
                                     size_t in_frames,
                                     uint64_t wall_mono_ns,
                                     bool is_silence,
                                     SyncedAudioOutput* out) {
    std::lock_guard<std::mutex> lk(mtx_);

    ++audio_frames_in_;
    if (is_silence) {
        ++audio_frames_silence_;
    }
    total_in_samples_ += in_frames;

    if (!initialized_) {
        const uint64_t frame_dur_ns =
            static_cast<uint64_t>(std::llround(static_cast<double>(in_frames) * ns_per_sample_));
        anchor_wall_ns_ = (wall_mono_ns > frame_dur_ns) ? (wall_mono_ns - frame_dur_ns) : 0ULL;
        last_wall_ns_ = wall_mono_ns;
        last_audio_wall_ns_ = wall_mono_ns;
        initialized_ = true;
    }

    // 1. Update hardware crystal drift estimate (paused cleanly during silence fallback).
    update_drift_estimator_locked(wall_mono_ns, in_frames, is_silence);

    // 2. Compute current audio-master phase error vs wall clock BEFORE emitting this frame.
    //    Expected end-of-frame audio master time if uncompensated:
    //      pred_end_ns = anchor_wall_ns_ + (total_out_samples_ + in_frames) * ns_per_sample_
    //    Positive phase_err_ms means audio-master clock is AHEAD of wall/video clock
    //    (USB crystal too fast -> ratio > 1.0 to consume input faster / emit slightly fewer samples).
    const double pred_end_ns =
        static_cast<double>(anchor_wall_ns_) +
        static_cast<double>(total_out_samples_ + in_frames) * ns_per_sample_;
    const double phase_err_ms = (pred_end_ns - static_cast<double>(wall_mono_ns)) / kNsPerMs;

    double comp_ppm = 0.0;
    if (cfg_.enable_compensation) {
        double p_term = 0.0;
        if (std::fabs(phase_err_ms) > cfg_.deadband_ms) {
            const double excess = (phase_err_ms > 0.0)
                                      ? (phase_err_ms - cfg_.deadband_ms)
                                      : (phase_err_ms + cfg_.deadband_ms);
            p_term = cfg_.kp_ppm_per_ms * excess;
        }
        // Feedforward crystal drift (only active when not in silence fallback) + proportional pull-in.
        const double ff_term = is_silence ? 0.0 : drift_ppm_;
        comp_ppm = std::clamp(ff_term + p_term, -cfg_.max_comp_ppm, cfg_.max_comp_ppm);
    }
    resample_ratio_ = 1.0 + comp_ppm * 1e-6;

    // 3. Smoothly resample into caller's reusable buffer (zero heap realloc in steady state).
    const uint64_t out_sample_start = total_out_samples_;
    if (out) {
        resample_pcm_locked(in_pcm, in_frames, resample_ratio_, &out->pcm);
    }
    const size_t out_frames =
        (out && cfg_.channels > 0) ? (out->pcm.size() / cfg_.channels) : in_frames;
    total_out_samples_ += out_frames;

    // 4. Derive strictly monotonic audio-master PTS from cumulative output sample count.
    uint64_t audio_pts_ns =
        anchor_wall_ns_ +
        static_cast<uint64_t>(std::llround(static_cast<double>(out_sample_start) * ns_per_sample_));
    if (last_audio_pts_ns_ > 0 && audio_pts_ns <= last_audio_pts_ns_) {
        ++audio_pts_regressions_;
        audio_pts_ns = last_audio_pts_ns_ + 1ULL;
    }
    last_audio_pts_ns_ = audio_pts_ns;
    last_audio_end_pts_ns_ =
        anchor_wall_ns_ +
        static_cast<uint64_t>(std::llround(static_cast<double>(total_out_samples_) * ns_per_sample_));
    last_audio_wall_ns_ = wall_mono_ns;
    last_wall_ns_ = wall_mono_ns;

    // Signed A/V sync offset: video_clock(wall) - audio_master_clock
    av_sync_offset_ms_ =
        (static_cast<double>(wall_mono_ns) - static_cast<double>(last_audio_end_pts_ns_)) / kNsPerMs;
    const double abs_off = std::fabs(av_sync_offset_ms_);
    if (abs_off > max_abs_offset_ms_) {
        max_abs_offset_ms_ = abs_off;
    }

    if (out) {
        out->pts_mono_ns = audio_pts_ns;
        out->sample_rate = cfg_.sample_rate;
        out->channels = cfg_.channels;
        out->is_silence = is_silence;
        out->av_sync_offset_ms = av_sync_offset_ms_;
        out->drift_ppm = drift_ppm_;
        out->resample_ratio = resample_ratio_;
    }
}

uint64_t AvSyncController::align_video_pts(uint64_t video_raw_pts_ns, double* offset_ms_out) {
    std::lock_guard<std::mutex> lk(mtx_);

    ++video_frames_aligned_;
    uint64_t aligned_pts = video_raw_pts_ns;

    if (initialized_ && last_audio_wall_ns_ > 0 && last_audio_end_pts_ns_ > 0) {
        // Extrapolate audio-master clock to this video frame's capture wall timestamp.
        const double delta_wall_ns =
            static_cast<double>(static_cast<int64_t>(video_raw_pts_ns - last_audio_wall_ns_));
        const double est_audio_master_ns =
            static_cast<double>(last_audio_end_pts_ns_) + delta_wall_ns;
        av_sync_offset_ms_ =
            (static_cast<double>(video_raw_pts_ns) - est_audio_master_ns) / kNsPerMs;
        const double abs_off = std::fabs(av_sync_offset_ms_);
        if (abs_off > max_abs_offset_ms_) {
            max_abs_offset_ms_ = abs_off;
        }
        // Keep video PTS in the unified audio-master clock domain when compensation is active.
        // Because audio resampling smoothly locks audio_master to wall_clock, `video_raw_pts_ns`
        // and `est_audio_master_ns` stay within a few ms with zero hard step jumps.
        aligned_pts = video_raw_pts_ns;
    }

    if (last_video_pts_ns_ > 0 && aligned_pts <= last_video_pts_ns_) {
        ++video_pts_regressions_;
        aligned_pts = last_video_pts_ns_ + 1ULL;
    }
    last_video_pts_ns_ = aligned_pts;

    if (offset_ms_out) {
        *offset_ms_out = av_sync_offset_ms_;
    }
    return aligned_pts;
}

AvSyncStats AvSyncController::stats() const {
    std::lock_guard<std::mutex> lk(mtx_);
    AvSyncStats st;
    st.initialized = initialized_;
    st.compensation_enabled = cfg_.enable_compensation;
    st.in_silence_hold = in_silence_hold_;
    st.drift_ppm = drift_ppm_;
    st.drift_ms_per_min = drift_ppm_ * 0.06;
    st.resample_ratio = resample_ratio_;
    st.av_sync_offset_ms = av_sync_offset_ms_;
    st.max_abs_offset_ms = max_abs_offset_ms_;
    st.audio_frames_in = audio_frames_in_;
    st.audio_frames_silence = audio_frames_silence_;
    st.video_frames_aligned = video_frames_aligned_;
    st.total_in_samples = total_in_samples_;
    st.total_out_samples = total_out_samples_;
    st.audio_pts_regressions = audio_pts_regressions_;
    st.video_pts_regressions = video_pts_regressions_;
    st.window_resets = window_resets_;
    st.last_audio_pts_ns = last_audio_pts_ns_;
    st.last_video_pts_ns = last_video_pts_ns_;
    return st;
}

} // namespace edge_vision
