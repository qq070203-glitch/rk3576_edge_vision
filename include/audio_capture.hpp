#ifndef RK3576_EDGE_VISION_AUDIO_CAPTURE_HPP_
#define RK3576_EDGE_VISION_AUDIO_CAPTURE_HPP_

#include "config.hpp"
#include "ipc_schema.h"

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <functional>
#include <memory>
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

// Abstract backend so USB ALSA XRUN (-EPIPE) and disconnect (-ENODEV) can be
// deterministically verified on x86_64 host as well as real RK3576 USB soundcard.
class AudioBackend {
public:
    virtual ~AudioBackend() = default;
    virtual int open(const std::string& device, uint32_t sample_rate,
                     uint32_t channels, uint32_t period_frames) = 0;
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

private:
    void capture_loop();
    std::unique_ptr<AudioBackend> create_default_backend();

    bool enabled_;
    std::string device_;
    uint32_t sample_rate_;
    uint32_t channels_;
    uint32_t period_frames_;
    std::unique_ptr<AudioBackend> backend_;
    FrameCallback cb_;

    std::atomic<bool> stop_flag_{false};
    std::atomic<IpcAudioMode> mode_{IPC_AUDIO_OFF};
    std::atomic<uint64_t> xrun_count_{0};
    std::atomic<uint64_t> silence_frames_{0};
    std::atomic<uint64_t> pcm_frames_{0};
    std::thread thread_;
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_AUDIO_CAPTURE_HPP_
