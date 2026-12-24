#include "audio_jitter_buffer.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace edge_vision {

namespace {

int16_t clamp_i16(double v) {
    if (v > 32767.0) return 32767;
    if (v < -32768.0) return -32768;
    return static_cast<int16_t>(std::llround(v));
}

} // namespace

AudioJitterBuffer::AudioJitterBuffer(const AudioJitterConfig& cfg) : cfg_(cfg) {
    sanitize_config();
    std::lock_guard<std::mutex> lk(mtx_);
    allocate_slots_locked();
    target_depth_frames_ = cfg_.initial_depth_frames;
}

void AudioJitterBuffer::sanitize_config() {
    if (cfg_.sample_rate < 8000U) cfg_.sample_rate = 8000U;
    if (cfg_.channels < 1U) cfg_.channels = 1U;
    if (cfg_.frame_samples < 64U) cfg_.frame_samples = 64U;
    if (cfg_.min_depth_frames < 1U) cfg_.min_depth_frames = 1U;
    if (cfg_.max_depth_frames < cfg_.min_depth_frames) {
        cfg_.max_depth_frames = cfg_.min_depth_frames;
    }
    if (cfg_.initial_depth_frames < cfg_.min_depth_frames) {
        cfg_.initial_depth_frames = cfg_.min_depth_frames;
    }
    if (cfg_.initial_depth_frames > cfg_.max_depth_frames) {
        cfg_.initial_depth_frames = cfg_.max_depth_frames;
    }
    if (cfg_.reorder_window_frames < cfg_.max_depth_frames + 2U) {
        cfg_.reorder_window_frames = cfg_.max_depth_frames + 2U;
    }
    if (cfg_.max_plc_frames > 10U) cfg_.max_plc_frames = 10U;
    if (cfg_.fade_samples > cfg_.frame_samples) cfg_.fade_samples = cfg_.frame_samples;
    if (cfg_.jitter_safety_factor < 1.0) cfg_.jitter_safety_factor = 1.0;
    if (cfg_.grow_confirm_packets < 1U) cfg_.grow_confirm_packets = 1U;
    if (cfg_.shrink_stable_frames < 10U) cfg_.shrink_stable_frames = 10U;
    if (cfg_.max_seq_jump < 64) cfg_.max_seq_jump = 64;

    samples_per_frame_ = static_cast<size_t>(cfg_.frame_samples) * static_cast<size_t>(cfg_.channels);
    frame_duration_ns_ = static_cast<uint64_t>(
        std::llround((static_cast<double>(cfg_.frame_samples) * 1e9) /
                     static_cast<double>(cfg_.sample_rate)));
    if (frame_duration_ns_ == 0ULL) frame_duration_ns_ = 20000000ULL;
}

void AudioJitterBuffer::allocate_slots_locked() {
    slots_.resize(cfg_.reorder_window_frames);
    for (auto& s : slots_) {
        s.occupied = false;
        s.seq = 0;
        s.arrival_mono_ns = 0;
        s.pcm.assign(samples_per_frame_, 0);
    }
    last_good_pcm_.assign(samples_per_frame_, 0);
    has_last_good_ = false;
}

void AudioJitterBuffer::clear_slots_locked() {
    for (auto& s : slots_) {
        s.occupied = false;
        s.seq = 0;
        s.arrival_mono_ns = 0;
    }
    occupied_count_ = 0;
}

size_t AudioJitterBuffer::slot_index(uint16_t seq) const {
    return static_cast<size_t>(seq) % cfg_.reorder_window_frames;
}

void AudioJitterBuffer::update_jitter_locked(uint16_t seq, uint64_t arrival_ns, uint64_t sender_ts_ns) {
    const double arrival_ms = static_cast<double>(arrival_ns) / 1e6;
    const double ideal_ms = (sender_ts_ns > 0ULL)
                                ? (static_cast<double>(sender_ts_ns) / 1e6)
                                : (static_cast<double>(static_cast<int32_t>(audio_seq_diff_u16(seq, playout_seq_))) *
                                   (static_cast<double>(frame_duration_ns_) / 1e6));
    const double transit_ms = (sender_ts_ns > 0ULL)
                                  ? (arrival_ms - ideal_ms)
                                  : (arrival_ms - (static_cast<double>(seq) *
                                                   static_cast<double>(frame_duration_ns_) / 1e6));

    // When sender_ts_ns == 0 and seq wraps around 65535 -> 0, skip the wrap transit jump once.
    if (has_prev_transit_) {
        const double d = std::fabs(transit_ms - prev_transit_ms_);
        const double wrap_guard_ms = 60000.0 * (static_cast<double>(frame_duration_ns_) / 1e6);
        if (d < wrap_guard_ms) {
            jitter_ms_ += (d - jitter_ms_) / 16.0;
        }
    }
    prev_transit_ms_ = transit_ms;
    has_prev_transit_ = true;
}

void AudioJitterBuffer::update_watermark_on_push_locked() {
    const double frame_ms = static_cast<double>(frame_duration_ns_) / 1e6;
    const double raw_target =
        std::ceil((cfg_.jitter_safety_factor * jitter_ms_) / frame_ms) + 1.0;
    const size_t desired = static_cast<size_t>(
        std::clamp(raw_target,
                   static_cast<double>(cfg_.min_depth_frames),
                   static_cast<double>(cfg_.max_depth_frames)));

    if (desired > target_depth_frames_) {
        ++grow_streak_;
        shrink_stable_count_ = 0;
        if (grow_streak_ >= cfg_.grow_confirm_packets) {
            target_depth_frames_ = desired;
            grow_streak_ = 0;
            ++depth_grows_;
        }
    } else {
        grow_streak_ = 0;
    }
}

void AudioJitterBuffer::update_watermark_on_pop_locked() {
    const double frame_ms = static_cast<double>(frame_duration_ns_) / 1e6;
    const double raw_target =
        std::ceil((cfg_.jitter_safety_factor * jitter_ms_) / frame_ms) + 1.0;
    const size_t desired = static_cast<size_t>(
        std::clamp(raw_target,
                   static_cast<double>(cfg_.min_depth_frames),
                   static_cast<double>(cfg_.max_depth_frames)));

    if (desired < target_depth_frames_) {
        ++shrink_stable_count_;
        if (shrink_stable_count_ >= cfg_.shrink_stable_frames) {
            target_depth_frames_ -= 1U;
            shrink_stable_count_ = 0;
            ++depth_shrinks_;
        }
    } else {
        shrink_stable_count_ = 0;
    }
}

uint64_t AudioJitterBuffer::next_monotonic_pts_locked() {
    uint64_t pts = next_pts_ns_;
    if (last_pts_ns_ > 0ULL && pts <= last_pts_ns_) {
        ++pts_regressions_;
        pts = last_pts_ns_ + 1ULL;
    }
    last_pts_ns_ = pts;
    next_pts_ns_ = pts + frame_duration_ns_;
    return pts;
}

void AudioJitterBuffer::apply_fade_in(int16_t* pcm, size_t frames) const {
    const size_t ramp = std::min<size_t>(frames, static_cast<size_t>(cfg_.fade_samples));
    if (ramp == 0U) return;
    for (size_t i = 0; i < ramp; ++i) {
        const double gain = static_cast<double>(i + 1U) / static_cast<double>(ramp);
        for (uint32_t c = 0; c < cfg_.channels; ++c) {
            const size_t idx = i * cfg_.channels + c;
            pcm[idx] = clamp_i16(static_cast<double>(pcm[idx]) * gain);
        }
    }
}

void AudioJitterBuffer::emit_concealed_locked(AudioJitterOutput* out) {
    if (out->pcm.capacity() < samples_per_frame_) {
        ++pcm_buffer_reallocs_;
    }
    out->pcm.resize(samples_per_frame_);
    out->is_concealed = true;

    const uint32_t loss_idx = consecutive_loss_;
    const bool do_plc = cfg_.enable_plc && has_last_good_ && loss_idx <= cfg_.max_plc_frames;

    if (do_plc) {
        out->is_silence = false;
        ++plc_frames_;
        // Exponential attenuation per consecutive lost frame so signal smoothly decays.
        const double base_gain = std::pow(0.5, static_cast<double>(loss_idx - 1U));
        const double end_gain = std::pow(0.5, static_cast<double>(loss_idx));
        const size_t ramp = std::min<size_t>(static_cast<size_t>(cfg_.frame_samples),
                                             static_cast<size_t>(cfg_.fade_samples));
        const bool is_fade_out_onset = (loss_idx >= cfg_.fade_out_loss_threshold && loss_idx == cfg_.fade_out_loss_threshold);
        for (size_t f = 0; f < cfg_.frame_samples; ++f) {
            double gain = end_gain;
            if (is_fade_out_onset && ramp > 0U && f < ramp) {
                const double t = static_cast<double>(f) / static_cast<double>(ramp);
                gain = base_gain + (end_gain - base_gain) * t;
            } else if (!is_fade_out_onset && f < ramp && ramp > 0U) {
                const double t = static_cast<double>(f) / static_cast<double>(ramp);
                gain = base_gain + (end_gain - base_gain) * t;
            }
            for (uint32_t c = 0; c < cfg_.channels; ++c) {
                const size_t idx = f * cfg_.channels + c;
                out->pcm[idx] = clamp_i16(static_cast<double>(last_good_pcm_[idx]) * gain);
            }
        }
    } else if (has_last_good_ && loss_idx == 1U && cfg_.fade_samples > 0U) {
        // PLC disabled: apply short-window fade-out to zero before pure silence.
        out->is_silence = false;
        ++silence_frames_;
        std::fill(out->pcm.begin(), out->pcm.end(), 0);
        const size_t ramp = std::min<size_t>(static_cast<size_t>(cfg_.frame_samples),
                                             static_cast<size_t>(cfg_.fade_samples));
        for (size_t f = 0; f < ramp; ++f) {
            const double gain = 1.0 - (static_cast<double>(f + 1U) / static_cast<double>(ramp));
            for (uint32_t c = 0; c < cfg_.channels; ++c) {
                const size_t idx = f * cfg_.channels + c;
                out->pcm[idx] = clamp_i16(static_cast<double>(last_good_pcm_[idx]) * gain);
            }
        }
    } else {
        out->is_silence = true;
        ++silence_frames_;
        std::fill(out->pcm.begin(), out->pcm.end(), 0);
    }
}

AudioJitterStatus AudioJitterBuffer::push(const AudioJitterPacket& pkt) {
    if (!pkt.pcm || pkt.frame_samples != cfg_.frame_samples) {
        return AudioJitterStatus::INVALID;
    }

    std::lock_guard<std::mutex> lk(mtx_);
    ++packets_received_;

    if (!initialized_) {
        initialized_ = true;
        primed_ = false;
        in_loss_ = false;
        consecutive_loss_ = 0;
        playout_seq_ = pkt.seq;
        highest_seq_ = pkt.seq;
        next_pts_ns_ = (pkt.arrival_mono_ns > 0ULL) ? pkt.arrival_mono_ns : frame_duration_ns_;
        Slot& slot = slots_[slot_index(pkt.seq)];
        slot.occupied = true;
        slot.seq = pkt.seq;
        slot.arrival_mono_ns = pkt.arrival_mono_ns;
        std::memcpy(slot.pcm.data(), pkt.pcm, samples_per_frame_ * sizeof(int16_t));
        occupied_count_ = 1U;
        ++packets_accepted_;
        update_jitter_locked(pkt.seq, pkt.arrival_mono_ns, pkt.sender_ts_ns);
        return AudioJitterStatus::OK;
    }

    const int32_t diff_from_playout = audio_seq_diff_u16(pkt.seq, playout_seq_);
    const int32_t diff_from_highest = audio_seq_diff_u16(pkt.seq, highest_seq_);

    // Extreme jump protection: resync buffer cleanly instead of wedging window.
    if (std::abs(diff_from_playout) > cfg_.max_seq_jump) {
        clear_slots_locked();
        playout_seq_ = pkt.seq;
        highest_seq_ = pkt.seq;
        primed_ = false;
        has_prev_transit_ = false;
        ++resync_count_;
        Slot& slot = slots_[slot_index(pkt.seq)];
        slot.occupied = true;
        slot.seq = pkt.seq;
        slot.arrival_mono_ns = pkt.arrival_mono_ns;
        std::memcpy(slot.pcm.data(), pkt.pcm, samples_per_frame_ * sizeof(int16_t));
        occupied_count_ = 1U;
        ++packets_accepted_;
        return AudioJitterStatus::RESYNC;
    }

    // Late packet: already past playout cursor.
    if (diff_from_playout < 0) {
        ++packets_late_;
        return AudioJitterStatus::LATE;
    }

    AudioJitterStatus status = AudioJitterStatus::OK;

    // If packet is beyond our fixed reorder window, advance playout_seq_ to make room.
    if (static_cast<size_t>(diff_from_playout) >= cfg_.reorder_window_frames) {
        const size_t advance =
            static_cast<size_t>(diff_from_playout) - cfg_.reorder_window_frames + 1U;
        for (size_t i = 0; i < advance; ++i) {
            Slot& old = slots_[slot_index(playout_seq_)];
            if (old.occupied) {
                old.occupied = false;
                if (occupied_count_ > 0U) --occupied_count_;
                ++overflow_evictions_;
            } else {
                ++packets_lost_;
            }
            playout_seq_ = static_cast<uint16_t>(playout_seq_ + 1U);
        }
        status = AudioJitterStatus::OVERFLOW_EVICT;
    }

    Slot& slot = slots_[slot_index(pkt.seq)];
    if (slot.occupied && slot.seq == pkt.seq) {
        ++packets_duplicate_;
        return AudioJitterStatus::DUPLICATE;
    }

    // Out-of-order arrival within valid window (behind highest_seq_ seen so far).
    if (diff_from_highest < 0) {
        ++packets_reordered_;
    } else if (diff_from_highest > 0) {
        highest_seq_ = pkt.seq;
    }

    update_jitter_locked(pkt.seq, pkt.arrival_mono_ns, pkt.sender_ts_ns);
    update_watermark_on_push_locked();

    slot.occupied = true;
    slot.seq = pkt.seq;
    slot.arrival_mono_ns = pkt.arrival_mono_ns;
    std::memcpy(slot.pcm.data(), pkt.pcm, samples_per_frame_ * sizeof(int16_t));
    ++occupied_count_;
    ++packets_accepted_;

    return status;
}

bool AudioJitterBuffer::pop(uint64_t now_mono_ns, AudioJitterOutput* out) {
    if (!out) return false;

    std::lock_guard<std::mutex> lk(mtx_);
    if (!initialized_) return false;

    if (!primed_) {
        if (occupied_count_ < target_depth_frames_) {
            return false;
        }
        primed_ = true;
        if (next_pts_ns_ == 0ULL && now_mono_ns > 0ULL) {
            next_pts_ns_ = now_mono_ns;
        }
    }

    out->sample_rate = cfg_.sample_rate;
    out->channels = cfg_.channels;
    out->seq = playout_seq_;
    out->pts_mono_ns = next_monotonic_pts_locked();

    Slot& slot = slots_[slot_index(playout_seq_)];
    if (slot.occupied && slot.seq == playout_seq_) {
        if (out->pcm.capacity() < samples_per_frame_) {
            ++pcm_buffer_reallocs_;
        }
        out->pcm.resize(samples_per_frame_);
        std::memcpy(out->pcm.data(), slot.pcm.data(), samples_per_frame_ * sizeof(int16_t));
        std::memcpy(last_good_pcm_.data(), slot.pcm.data(), samples_per_frame_ * sizeof(int16_t));
        has_last_good_ = true;

        slot.occupied = false;
        if (occupied_count_ > 0U) --occupied_count_;

        if (in_loss_) {
            // Short-window fade-in on packet recovery to eliminate click/pop artifacts.
            apply_fade_in(out->pcm.data(), cfg_.frame_samples);
            in_loss_ = false;
            consecutive_loss_ = 0;
        }
        out->is_concealed = false;
        out->is_silence = false;
        update_watermark_on_pop_locked();
    } else {
        ++packets_lost_;
        ++underrun_events_;
        in_loss_ = true;
        ++consecutive_loss_;
        emit_concealed_locked(out);
    }

    playout_seq_ = static_cast<uint16_t>(playout_seq_ + 1U);
    ++frames_popped_;
    return true;
}

void AudioJitterBuffer::reset() {
    std::lock_guard<std::mutex> lk(mtx_);
    clear_slots_locked();
    std::fill(last_good_pcm_.begin(), last_good_pcm_.end(), 0);
    has_last_good_ = false;
    initialized_ = false;
    primed_ = false;
    in_loss_ = false;
    consecutive_loss_ = 0;
    playout_seq_ = 0;
    highest_seq_ = 0;
    has_prev_transit_ = false;
    prev_transit_ms_ = 0.0;
    jitter_ms_ = 0.0;
    target_depth_frames_ = cfg_.initial_depth_frames;
    grow_streak_ = 0;
    shrink_stable_count_ = 0;
    next_pts_ns_ = 0;
    last_pts_ns_ = 0;
    packets_received_ = 0;
    packets_accepted_ = 0;
    packets_duplicate_ = 0;
    packets_reordered_ = 0;
    packets_late_ = 0;
    packets_lost_ = 0;
    plc_frames_ = 0;
    silence_frames_ = 0;
    underrun_events_ = 0;
    resync_count_ = 0;
    overflow_evictions_ = 0;
    depth_grows_ = 0;
    depth_shrinks_ = 0;
    pts_regressions_ = 0;
    pcm_buffer_reallocs_ = 0;
    frames_popped_ = 0;
}

AudioJitterStats AudioJitterBuffer::stats() const {
    std::lock_guard<std::mutex> lk(mtx_);
    AudioJitterStats st;
    st.active = initialized_;
    st.audio_udp_jitter_ms = initialized_ ? static_cast<float>(jitter_ms_) : 0.0f;
    const uint64_t expected = packets_accepted_ + packets_lost_;
    st.audio_udp_loss_pct = (initialized_ && expected > 0ULL)
                                ? static_cast<float>((static_cast<double>(packets_lost_) * 100.0) /
                                                     static_cast<double>(expected))
                                : 0.0f;
    st.current_depth_frames = occupied_count_;
    st.target_depth_frames = target_depth_frames_;
    st.packets_received = packets_received_;
    st.packets_accepted = packets_accepted_;
    st.packets_duplicate = packets_duplicate_;
    st.packets_reordered = packets_reordered_;
    st.packets_late = packets_late_;
    st.packets_lost = packets_lost_;
    st.plc_frames = plc_frames_;
    st.silence_frames = silence_frames_;
    st.underrun_events = underrun_events_;
    st.resync_count = resync_count_;
    st.overflow_evictions = overflow_evictions_;
    st.depth_grows = depth_grows_;
    st.depth_shrinks = depth_shrinks_;
    st.pts_regressions = pts_regressions_;
    st.pcm_buffer_reallocs = pcm_buffer_reallocs_;
    st.frames_popped = frames_popped_;
    st.last_pts_ns = last_pts_ns_;
    return st;
}

} // namespace edge_vision
