#include "audio_capture.hpp"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

#ifdef HAVE_ALSA
#include <alsa/asoundlib.h>
#endif

namespace edge_vision {

namespace {

uint64_t mono_ns() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

#ifdef HAVE_ALSA
class AlsaAudioBackend final : public AudioBackend {
public:
    ~AlsaAudioBackend() override { close(); }

    int open(const std::string& device, uint32_t sample_rate,
             uint32_t channels, uint32_t period_frames) override {
        int err = snd_pcm_open(&handle_, device.c_str(), SND_PCM_STREAM_CAPTURE, 0);
        if (err < 0) return err;

        snd_pcm_hw_params_t* hw = nullptr;
        snd_pcm_hw_params_alloca(&hw);
        err = snd_pcm_hw_params_any(handle_, hw);
        if (err < 0) { close(); return err; }

        err = snd_pcm_hw_params_set_access(handle_, hw, SND_PCM_ACCESS_RW_INTERLEAVED);
        if (err < 0) { close(); return err; }

        err = snd_pcm_hw_params_set_format(handle_, hw, SND_PCM_FORMAT_S16_LE);
        if (err < 0) { close(); return err; }

        unsigned int rate = sample_rate;
        err = snd_pcm_hw_params_set_rate_near(handle_, hw, &rate, nullptr);
        if (err < 0) { close(); return err; }

        err = snd_pcm_hw_params_set_channels(handle_, hw, channels);
        if (err < 0) { close(); return err; }

        snd_pcm_uframes_t period = period_frames;
        snd_pcm_hw_params_set_period_size_near(handle_, hw, &period, nullptr);

        err = snd_pcm_hw_params(handle_, hw);
        if (err < 0) { close(); return err; }

        return snd_pcm_prepare(handle_);
    }

    int read_frames(int16_t* dst, uint32_t frames) override {
        if (!handle_) return -ENODEV;
        snd_pcm_sframes_t n = snd_pcm_readi(handle_, dst, frames);
        return static_cast<int>(n);
    }

    int prepare() override {
        if (!handle_) return -ENODEV;
        return snd_pcm_prepare(handle_);
    }

    int resume() override {
        if (!handle_) return -ENODEV;
        return snd_pcm_resume(handle_);
    }

    void close() override {
        if (handle_) {
            snd_pcm_close(handle_);
            handle_ = nullptr;
        }
    }

private:
    snd_pcm_t* handle_ = nullptr;
};
#endif

} // namespace

AudioCapture::AudioCapture(const EdgeVisionConfig& cfg,
                           std::unique_ptr<AudioBackend> backend,
                           FrameCallback cb)
    : enabled_(cfg.enable_audio),
      device_(cfg.alsa_device),
      sample_rate_(cfg.audio_sample_rate),
      channels_(cfg.audio_channels),
      period_frames_(cfg.audio_period_frames),
      backend_(std::move(backend)),
      cb_(std::move(cb)) {}

AudioCapture::~AudioCapture() {
    stop();
}

std::unique_ptr<AudioBackend> AudioCapture::create_default_backend() {
#ifdef HAVE_ALSA
    return std::make_unique<AlsaAudioBackend>();
#else
    return nullptr;
#endif
}

void AudioCapture::start() {
    if (!enabled_) {
        mode_.store(IPC_AUDIO_OFF, std::memory_order_release);
        return;
    }
    if (thread_.joinable()) return;
    if (!backend_) {
        backend_ = create_default_backend();
    }
    stop_flag_.store(false, std::memory_order_release);
    thread_ = std::thread(&AudioCapture::capture_loop, this);
}

void AudioCapture::stop() {
    stop_flag_.store(true, std::memory_order_release);
    if (thread_.joinable()) thread_.join();
    if (backend_) backend_->close();
}

void AudioCapture::capture_loop() {
    if (!backend_) {
        mode_.store(IPC_AUDIO_DEGRADED_VIDEO_ONLY, std::memory_order_release);
        return;
    }

    int open_rc = backend_->open(device_, sample_rate_, channels_, period_frames_);
    if (open_rc < 0) {
        std::fprintf(stderr, "[audio] WARN: ALSA open(%s) failed (%d); degrading to video-only mode\n",
                     device_.c_str(), open_rc);
        backend_->close();
        mode_.store(IPC_AUDIO_DEGRADED_VIDEO_ONLY, std::memory_order_release);
        return;
    }

    mode_.store(IPC_AUDIO_ACTIVE, std::memory_order_release);
    std::vector<int16_t> buf(static_cast<size_t>(period_frames_) * channels_, 0);
    int consecutive_errors = 0;

    while (!stop_flag_.load(std::memory_order_acquire)) {
        int n = backend_->read_frames(buf.data(), period_frames_);
        if (n > 0) {
            consecutive_errors = 0;
            pcm_frames_.fetch_add(1, std::memory_order_relaxed);
            if (cb_) {
                AudioFrame af;
                af.pts_mono_ns = mono_ns();
                af.sample_rate = sample_rate_;
                af.channels = channels_;
                af.is_silence = false;
                af.pcm.assign(buf.begin(), buf.begin() + static_cast<ptrdiff_t>(n * static_cast<int>(channels_)));
                cb_(af);
            }
            continue;
        }

        if (n == -EPIPE) {
            // ALSA XRUN: recover with snd_pcm_prepare() and inject silence frame
            xrun_count_.fetch_add(1, std::memory_order_relaxed);
            int prep_rc = backend_->prepare();
            AudioFrame silence;
            silence.pts_mono_ns = mono_ns();
            silence.sample_rate = sample_rate_;
            silence.channels = channels_;
            silence.is_silence = true;
            silence.pcm.assign(buf.size(), 0);
            silence_frames_.fetch_add(1, std::memory_order_relaxed);
            if (cb_) cb_(silence);

            if (prep_rc < 0 && ++consecutive_errors >= 5) {
                std::fprintf(stderr, "[audio] WARN: prepare failed repeatedly (%d); video-only fallback\n", prep_rc);
                backend_->close();
                mode_.store(IPC_AUDIO_DEGRADED_VIDEO_ONLY, std::memory_order_release);
                return;
            }
            continue;
        }

        if (n == -ESTRPIPE) {
            int res_rc = backend_->resume();
            if (res_rc == -EAGAIN) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            } else if (res_rc < 0) {
                backend_->prepare();
            }
            continue;
        }

        if (n == -ENODEV || n == -EIO || n == -ESHUTDOWN || ++consecutive_errors >= 5) {
            std::fprintf(stderr, "[audio] WARN: USB soundcard disconnected/error (%d); degrading to video-only mode\n", n);
            backend_->close();
            mode_.store(IPC_AUDIO_DEGRADED_VIDEO_ONLY, std::memory_order_release);
            return;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    backend_->close();
}

} // namespace edge_vision
