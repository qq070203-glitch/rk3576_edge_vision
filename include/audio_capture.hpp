#ifndef RK3576_EDGE_VISION_AUDIO_CAPTURE_HPP_
#define RK3576_EDGE_VISION_AUDIO_CAPTURE_HPP_

#include "config.hpp"
#include "ipc_schema.h"

#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace edge_vision {

struct AudioFrame {
    uint64_t pts_mono_ns = 0;
    uint32_t sample_rate = 16000;
    uint32_t channels = 1;
    bool is_silence = false;
    std::vector<int16_t> pcm;
};

struct AudioDeviceInfo {
    int card = -1;
    int device = 0;
    std::string id;
    std::string name;
    std::string long_name;
    std::string driver;
    std::string pcm_device; // e.g. "plughw:<card>,<dev>"
    bool has_capture = true;
};

struct AudioHwParams {
    uint32_t sample_rate = 16000;
    uint32_t channels = 1;
    uint32_t period_frames = 320;
    uint32_t buffer_frames = 1280;
};

struct AudioStats {
    bool alsa_hw_active = false;
    IpcAudioMode mode = IPC_AUDIO_OFF;
    std::string backend_name;
    std::string resolved_device;
    std::string matched_card_id;
    std::string matched_card_name;
    std::string matched_card_driver;
    uint32_t actual_sample_rate = 0;
    uint32_t actual_channels = 0;
    uint32_t actual_period_frames = 0;
    uint32_t actual_buffer_frames = 0;
    uint64_t pcm_frames = 0;
    uint64_t silence_frames = 0;
    uint64_t xrun_cnt = 0;
    uint64_t suspend_cnt = 0;
    uint64_t unplug_cnt = 0;
    uint64_t reconnect_ok_cnt = 0;
    uint64_t max_xrun_recover_us = 0;
    uint64_t last_xrun_recover_us = 0;
    uint64_t max_reconnect_ms = 0;
    uint64_t last_reconnect_ms = 0;
    uint64_t pts_regressions = 0;
    uint64_t max_pts_gap_ms = 0;
    uint64_t pcm_buffer_reallocs = 0;
};

// Normalizes ALSA card/device names (trim, collapse whitespace, ASCII lowercase)
// so minor leading/trailing spaces or USB suffixes do not break matching.
std::string normalize_audio_name(const std::string& raw);

// Dynamically matches a capture device by target name (exact normalized match first,
// then normalized substring match against name / long_name / id).
// Never silently falls back to an unrelated card.
bool match_audio_device_by_name(const std::vector<AudioDeviceInfo>& devices,
                                const std::string& target_name,
                                AudioDeviceInfo* matched_out);

// Abstract backend so ALSA dynamic matching, XRUN (-EPIPE/-ESTRPIPE), and USB
// hotplug (-ENODEV + reconnect) can be deterministically verified on x86_64 host
// as well as real RK3576 USB soundcard.
class AudioBackend {
public:
    virtual ~AudioBackend() = default;
    virtual bool is_real_hardware() const { return false; }
    virtual std::string backend_name() const { return "mock"; }
    virtual std::vector<AudioDeviceInfo> enumerate_capture_devices() { return {}; }
    virtual int open(const std::string& device, const AudioHwParams& req,
                     AudioHwParams* actual_out) = 0;
    // Returns frames read (>0), or negative errno (-EPIPE, -ESTRPIPE, -ENODEV, -EIO).
    virtual int read_frames(int16_t* dst, uint32_t frames) = 0;
    virtual int prepare() = 0;
    virtual int resume() = 0;
    virtual void close() = 0;
};

class AudioCapture {
public:
    using FrameCallback = std::function<void(const AudioFrame&)>;

    explicit AudioCapture(const EdgeVisionConfig& cfg,
                          std::unique_ptr<AudioBackend> backend = nullptr,
                          FrameCallback cb = nullptr);
    ~AudioCapture();

    void start();
    void stop();

    IpcAudioMode mode() const { return mode_.load(std::memory_order_acquire); }
    uint64_t xrun_count() const { return xrun_count_.load(std::memory_order_relaxed); }
    uint64_t silence_frames_emitted() const { return silence_frames_.load(std::memory_order_relaxed); }
    uint64_t pcm_frames_emitted() const { return pcm_frames_.load(std::memory_order_relaxed); }
    uint64_t unplug_count() const { return unplug_count_.load(std::memory_order_relaxed); }
    uint64_t reconnect_ok_count() const { return reconnect_ok_count_.load(std::memory_order_relaxed); }
    AudioStats stats() const;

private:
    void capture_loop();
    std::unique_ptr<AudioBackend> create_default_backend();
    int resolve_and_open(AudioDeviceInfo* matched_out, AudioHwParams* actual_out,
                         std::string* resolved_dev_out);
    uint64_t next_monotonic_pts();
    void emit_silence_frame();
    void interruptible_sleep_ms(uint32_t ms);

    bool enabled_;
    std::string device_;
    std::string device_name_;
    uint32_t sample_rate_;
    uint32_t channels_;
    uint32_t period_frames_;
    uint32_t buffer_frames_;
    uint32_t reconnect_interval_ms_;
    std::unique_ptr<AudioBackend> backend_;
    FrameCallback cb_;

    std::atomic<bool> stop_flag_{false};
    std::atomic<bool> alsa_hw_active_{false};
    std::atomic<IpcAudioMode> mode_{IPC_AUDIO_OFF};
    std::atomic<uint64_t> xrun_count_{0};
    std::atomic<uint64_t> suspend_count_{0};
    std::atomic<uint64_t> unplug_count_{0};
    std::atomic<uint64_t> reconnect_ok_count_{0};
    std::atomic<uint64_t> silence_frames_{0};
    std::atomic<uint64_t> pcm_frames_{0};
    std::atomic<uint64_t> max_xrun_recover_us_{0};
    std::atomic<uint64_t> last_xrun_recover_us_{0};
    std::atomic<uint64_t> max_reconnect_ms_{0};
    std::atomic<uint64_t> last_reconnect_ms_{0};
    std::atomic<uint64_t> pts_regressions_{0};
    std::atomic<uint64_t> max_pts_gap_ms_{0};
    std::atomic<uint64_t> pcm_buffer_reallocs_{0};

    uint64_t last_pts_ns_ = 0;
    AudioFrame reusable_frame_;

    mutable std::mutex meta_mtx_;
    std::string backend_name_ = "none";
    std::string resolved_device_;
    std::string matched_card_id_;
    std::string matched_card_name_;
    std::string matched_card_driver_;
    AudioHwParams actual_hw_{};

    std::mutex wait_mtx_;
    std::condition_variable wait_cv_;
    std::thread thread_;
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_AUDIO_CAPTURE_HPP_
