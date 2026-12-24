#ifndef RK3576_EDGE_VISION_AUDIO_JITTER_BUFFER_HPP_
#define RK3576_EDGE_VISION_AUDIO_JITTER_BUFFER_HPP_

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <vector>

namespace edge_vision {

struct AudioJitterConfig {
    uint32_t sample_rate = 16000;
    uint32_t channels = 1;
    uint32_t frame_samples = 320; // 20 ms @ 16 kHz

    // Dynamic watermark depth bounds (in audio frames).
    size_t min_depth_frames = 2;       // 40 ms
    size_t initial_depth_frames = 3;   // 60 ms
    size_t max_depth_frames = 12;      // 240 ms
    size_t reorder_window_frames = 16; // Fixed ring capacity (>= max_depth_frames)

    // PLC / click-free fade-out & fade-in settings.
    bool enable_plc = true;
    uint32_t fade_out_loss_threshold = 1; // Fade out starting on first lost frame
    uint32_t max_plc_frames = 3;          // Decay to silence after N consecutive losses
    uint32_t fade_samples = 64;           // 4 ms short-window ramp @ 16 kHz

    // Adaptive watermark tuning (asymmetric: fast grow, slow shrink).
    double jitter_safety_factor = 3.0;
    uint32_t grow_confirm_packets = 1;
    uint32_t shrink_stable_frames = 100; // ~2.0 s @ 50 Hz before stepping down 1 frame
    int32_t max_seq_jump = 3000;         // Resync window on extreme jump
};

struct AudioJitterPacket {
    uint16_t seq = 0;
    uint64_t arrival_mono_ns = 0;
    uint64_t sender_ts_ns = 0; // Optional; 0 derives ideal spacing from seq * frame_duration_ns
    const int16_t* pcm = nullptr;
    size_t frame_samples = 0;
};

struct AudioJitterOutput {
    uint64_t pts_mono_ns = 0;
    uint16_t seq = 0;
    uint32_t sample_rate = 16000;
    uint32_t channels = 1;
    bool is_concealed = false;
    bool is_silence = false;
    std::vector<int16_t> pcm; // Reusable buffer (S16_LE interleaved)
};

enum class AudioJitterStatus {
    OK = 0,
    DUPLICATE,
    LATE,
    RESYNC,
    INVALID,
    OVERFLOW_EVICT
};

struct AudioJitterStats {
    bool active = false;
    float audio_udp_jitter_ms = 0.0f; // RFC3550 smoothed interarrival jitter (ms)
    float audio_udp_loss_pct = 0.0f;  // Packet loss % over expected packets
    size_t current_depth_frames = 0;
    size_t target_depth_frames = 0;
    uint64_t packets_received = 0;
    uint64_t packets_accepted = 0;
    uint64_t packets_duplicate = 0;
    uint64_t packets_reordered = 0;
    uint64_t packets_late = 0;
    uint64_t packets_lost = 0;
    uint64_t plc_frames = 0;
    uint64_t silence_frames = 0;
    uint64_t underrun_events = 0;
    uint64_t resync_count = 0;
    uint64_t overflow_evictions = 0;
    uint64_t depth_grows = 0;
    uint64_t depth_shrinks = 0;
    uint64_t pts_regressions = 0;
    uint64_t pcm_buffer_reallocs = 0;
    uint64_t frames_popped = 0;
    uint64_t last_pts_ns = 0;
};

// Wrap-around safe signed difference for 16-bit sequence numbers (a - b).
inline int32_t audio_seq_diff_u16(uint16_t a, uint16_t b) {
    const uint16_t d = static_cast<uint16_t>(a - b);
    return (d & 0x8000U) ? (static_cast<int32_t>(d) - 65536) : static_cast<int32_t>(d);
}

// Standalone Audio UDP Jitter Buffer (Step 4.3):
// - Wrap-around safe 16-bit sequence tracking (normal, duplicate, in-window reorder,
//   late drop, loss detection, and extreme-jump resync).
// - Asymmetric dynamic watermark control (fast grow on jitter spike, slow shrink after
//   stable window) using RFC3550 smoothed interarrival jitter.
// - Click-free loss concealment: short-window fade-out on loss onset -> attenuated PLC
//   -> silence after max_plc_frames, and short-window fade-in on packet recovery.
// - Fixed pre-allocated slot ring (zero steady-state heap reallocations).
// - Thread-safe with a single fine-grained mutex.
class AudioJitterBuffer {
public:
    explicit AudioJitterBuffer(const AudioJitterConfig& cfg = AudioJitterConfig{});

    // Inserts a received packet into the reorder ring and updates jitter/watermark telemetry.
    AudioJitterStatus push(const AudioJitterPacket& pkt);

    // Pops the next playout frame in strictly monotonic PTS order.
    // Returns false only while initially priming (before target_depth_frames is reached).
    bool pop(uint64_t now_mono_ns, AudioJitterOutput* out);

    // Resets all buffer state and telemetry counters.
    void reset();

    AudioJitterStats stats() const;

private:
    struct Slot {
        bool occupied = false;
        uint16_t seq = 0;
        uint64_t arrival_mono_ns = 0;
        std::vector<int16_t> pcm;
    };

    void sanitize_config();
    void allocate_slots_locked();
    void clear_slots_locked();
    void update_jitter_locked(uint16_t seq, uint64_t arrival_ns, uint64_t sender_ts_ns);
    void update_watermark_on_push_locked();
    void update_watermark_on_pop_locked();
    uint64_t next_monotonic_pts_locked();
    size_t slot_index(uint16_t seq) const;
    void apply_fade_in(int16_t* pcm, size_t frames) const;
    void emit_concealed_locked(AudioJitterOutput* out);

    AudioJitterConfig cfg_;
    uint64_t frame_duration_ns_ = 20000000ULL;
    size_t samples_per_frame_ = 320;

    mutable std::mutex mtx_;
    std::vector<Slot> slots_;
    std::vector<int16_t> last_good_pcm_;
    bool has_last_good_ = false;

    bool initialized_ = false;
    bool primed_ = false;
    bool in_loss_ = false;
    uint32_t consecutive_loss_ = 0;
    uint16_t playout_seq_ = 0;
    uint16_t highest_seq_ = 0;
    size_t occupied_count_ = 0;

    // Jitter estimator (RFC3550 smoothed interarrival jitter).
    bool has_prev_transit_ = false;
    double prev_transit_ms_ = 0.0;
    double jitter_ms_ = 0.0;

    // Adaptive watermark state.
    size_t target_depth_frames_ = 3;
    uint32_t grow_streak_ = 0;
    uint32_t shrink_stable_count_ = 0;

    // Strictly monotonic playout clock.
    uint64_t next_pts_ns_ = 0;
    uint64_t last_pts_ns_ = 0;

    // Telemetry counters.
    uint64_t packets_received_ = 0;
    uint64_t packets_accepted_ = 0;
    uint64_t packets_duplicate_ = 0;
    uint64_t packets_reordered_ = 0;
    uint64_t packets_late_ = 0;
    uint64_t packets_lost_ = 0;
    uint64_t plc_frames_ = 0;
    uint64_t silence_frames_ = 0;
    uint64_t underrun_events_ = 0;
    uint64_t resync_count_ = 0;
    uint64_t overflow_evictions_ = 0;
    uint64_t depth_grows_ = 0;
    uint64_t depth_shrinks_ = 0;
    uint64_t pts_regressions_ = 0;
    uint64_t pcm_buffer_reallocs_ = 0;
    uint64_t frames_popped_ = 0;
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_AUDIO_JITTER_BUFFER_HPP_
