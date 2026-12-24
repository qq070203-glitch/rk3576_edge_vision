#include "audio_capture.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>
#include <time.h>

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

void atomic_update_max(std::atomic<uint64_t>& target, uint64_t val) {
    uint64_t cur = target.load(std::memory_order_relaxed);
    while (val > cur && !target.compare_exchange_weak(cur, val, std::memory_order_relaxed)) {
    }
}

#ifdef HAVE_ALSA
class AlsaAudioBackend final : public AudioBackend {
public:
    ~AlsaAudioBackend() override { close(); }

    bool is_real_hardware() const override { return true; }
    std::string backend_name() const override { return "alsa"; }

    std::vector<AudioDeviceInfo> enumerate_capture_devices() override {
        std::vector<AudioDeviceInfo> result;
        int card = -1;
        while (snd_card_next(&card) >= 0 && card >= 0) {
            char ctl_name[32];
            std::snprintf(ctl_name, sizeof(ctl_name), "hw:%d", card);

            snd_ctl_t* ctl = nullptr;
            if (snd_ctl_open(&ctl, ctl_name, 0) < 0 || !ctl) {
                continue;
            }

            snd_ctl_card_info_t* card_info = nullptr;
            snd_ctl_card_info_alloca(&card_info);
            if (snd_ctl_card_info(ctl, card_info) == 0) {
                const char* cid = snd_ctl_card_info_get_id(card_info);
                const char* cname = snd_ctl_card_info_get_name(card_info);
                const char* clong = snd_ctl_card_info_get_longname(card_info);
                const char* cdrv = snd_ctl_card_info_get_driver(card_info);

                int dev = -1;
                while (snd_ctl_pcm_next_device(ctl, &dev) >= 0 && dev >= 0) {
                    snd_pcm_info_t* pcm_info = nullptr;
                    snd_pcm_info_alloca(&pcm_info);
                    snd_pcm_info_set_device(pcm_info, static_cast<unsigned int>(dev));
                    snd_pcm_info_set_subdevice(pcm_info, 0);
                    snd_pcm_info_set_stream(pcm_info, SND_PCM_STREAM_CAPTURE);
                    if (snd_ctl_pcm_info(ctl, pcm_info) == 0) {
                        AudioDeviceInfo info;
                        info.card = card;
                        info.device = dev;
                        info.id = cid ? cid : "";
                        info.name = cname ? cname : "";
                        info.long_name = clong ? clong : "";
                        info.driver = cdrv ? cdrv : "";
                        info.pcm_device = "plughw:" + std::to_string(card) + "," + std::to_string(dev);
                        info.has_capture = true;
                        result.push_back(std::move(info));
                    }
                }
            }
            snd_ctl_close(ctl);
        }
        return result;
    }

    int open(const std::string& device, const AudioHwParams& req,
             AudioHwParams* actual_out) override {
        close();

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

        unsigned int rate = req.sample_rate;
        err = snd_pcm_hw_params_set_rate_near(handle_, hw, &rate, nullptr);
        if (err < 0) { close(); return err; }

        unsigned int channels = req.channels;
        err = snd_pcm_hw_params_set_channels(handle_, hw, channels);
        if (err < 0) { close(); return err; }

        snd_pcm_uframes_t period = req.period_frames;
        err = snd_pcm_hw_params_set_period_size_near(handle_, hw, &period, nullptr);
        if (err < 0) { close(); return err; }

        snd_pcm_uframes_t buffer = std::max<snd_pcm_uframes_t>(req.buffer_frames, period * 2);
        err = snd_pcm_hw_params_set_buffer_size_near(handle_, hw, &buffer);
        if (err < 0) { close(); return err; }

        err = snd_pcm_hw_params(handle_, hw);
        if (err < 0) { close(); return err; }

        // Configure software parameters for predictable wake-up and XRUN threshold.
        snd_pcm_sw_params_t* sw = nullptr;
        snd_pcm_sw_params_alloca(&sw);
        if (snd_pcm_sw_params_current(handle_, sw) == 0) {
            (void)snd_pcm_sw_params_set_avail_min(handle_, sw, period);
            (void)snd_pcm_sw_params_set_start_threshold(handle_, sw, period);
            (void)snd_pcm_sw_params(handle_, sw);
        }

        if (actual_out) {
            actual_out->sample_rate = rate;
            actual_out->channels = channels;
            actual_out->period_frames = static_cast<uint32_t>(period);
            actual_out->buffer_frames = static_cast<uint32_t>(buffer);
        }

        err = snd_pcm_prepare(handle_);
        if (err < 0) { close(); return err; }
        return 0;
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

std::string normalize_audio_name(const std::string& raw) {
    std::string out;
    out.reserve(raw.size());
    bool in_space = true;
    for (unsigned char c : raw) {
        if (std::isspace(c)) {
            if (!in_space) {
                out.push_back(' ');
                in_space = true;
            }
        } else {
            out.push_back(static_cast<char>(std::tolower(c)));
            in_space = false;
        }
    }
    if (!out.empty() && out.back() == ' ') {
        out.pop_back();
    }
    return out;
}

bool match_audio_device_by_name(const std::vector<AudioDeviceInfo>& devices,
                                const std::string& target_name,
                                AudioDeviceInfo* matched_out) {
    const std::string needle = normalize_audio_name(target_name);
    if (needle.empty()) return false;

    // Pass 1: exact normalized match on card name or card id.
    for (const auto& d : devices) {
        if (!d.has_capture) continue;
        if (normalize_audio_name(d.name) == needle ||
            normalize_audio_name(d.id) == needle) {
            if (matched_out) *matched_out = d;
            return true;
        }
    }

    // Pass 2: normalized substring match on card name, long_name, or id
    // (handles USB descriptor suffixes / whitespace variations).
    for (const auto& d : devices) {
        if (!d.has_capture) continue;
        const std::string n_name = normalize_audio_name(d.name);
        const std::string n_long = normalize_audio_name(d.long_name);
        const std::string n_id = normalize_audio_name(d.id);
        if (n_name.find(needle) != std::string::npos ||
            n_long.find(needle) != std::string::npos ||
            n_id.find(needle) != std::string::npos) {
            if (matched_out) *matched_out = d;
            return true;
        }
    }

    return false;
}

AudioCapture::AudioCapture(const EdgeVisionConfig& cfg,
                           std::unique_ptr<AudioBackend> backend,
                           FrameCallback cb)
    : enabled_(cfg.enable_audio),
      device_(cfg.alsa_device),
      device_name_(cfg.alsa_device_name),
      sample_rate_(cfg.audio_sample_rate),
      channels_(cfg.audio_channels),
      period_frames_(cfg.audio_period_frames),
      buffer_frames_(cfg.audio_buffer_frames),
      reconnect_interval_ms_(cfg.audio_reconnect_interval_ms),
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

AudioStats AudioCapture::stats() const {
    AudioStats st;
    st.alsa_hw_active = alsa_hw_active_.load(std::memory_order_acquire);
    st.mode = mode_.load(std::memory_order_acquire);
    st.pcm_frames = pcm_frames_.load(std::memory_order_relaxed);
    st.silence_frames = silence_frames_.load(std::memory_order_relaxed);
    st.xrun_cnt = xrun_count_.load(std::memory_order_relaxed);
    st.suspend_cnt = suspend_count_.load(std::memory_order_relaxed);
    st.unplug_cnt = unplug_count_.load(std::memory_order_relaxed);
    st.reconnect_ok_cnt = reconnect_ok_count_.load(std::memory_order_relaxed);
    st.max_xrun_recover_us = max_xrun_recover_us_.load(std::memory_order_relaxed);
    st.last_xrun_recover_us = last_xrun_recover_us_.load(std::memory_order_relaxed);
    st.max_reconnect_ms = max_reconnect_ms_.load(std::memory_order_relaxed);
    st.last_reconnect_ms = last_reconnect_ms_.load(std::memory_order_relaxed);
    st.pts_regressions = pts_regressions_.load(std::memory_order_relaxed);
    st.max_pts_gap_ms = max_pts_gap_ms_.load(std::memory_order_relaxed);
    st.pcm_buffer_reallocs = pcm_buffer_reallocs_.load(std::memory_order_relaxed);

    std::lock_guard<std::mutex> lk(meta_mtx_);
    st.backend_name = backend_name_;
    st.resolved_device = resolved_device_;
    st.matched_card_id = matched_card_id_;
    st.matched_card_name = matched_card_name_;
    st.matched_card_driver = matched_card_driver_;
    st.actual_sample_rate = actual_hw_.sample_rate;
    st.actual_channels = actual_hw_.channels;
    st.actual_period_frames = actual_hw_.period_frames;
    st.actual_buffer_frames = actual_hw_.buffer_frames;
    return st;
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
    {
        std::lock_guard<std::mutex> lk(meta_mtx_);
        backend_name_ = backend_ ? backend_->backend_name() : "none";
    }
    stop_flag_.store(false, std::memory_order_release);
    thread_ = std::thread(&AudioCapture::capture_loop, this);
}

void AudioCapture::stop() {
    stop_flag_.store(true, std::memory_order_release);
    wait_cv_.notify_all();
    if (thread_.joinable()) thread_.join();
    if (backend_) backend_->close();
    alsa_hw_active_.store(false, std::memory_order_release);
}

uint64_t AudioCapture::next_monotonic_pts() {
    uint64_t now = mono_ns();
    if (last_pts_ns_ > 0) {
        if (now < last_pts_ns_) {
            pts_regressions_.fetch_add(1, std::memory_order_relaxed);
            now = last_pts_ns_ + 1ULL;
        } else if (now == last_pts_ns_) {
            now = last_pts_ns_ + 1ULL;
        }
        uint64_t gap_ms = (now - last_pts_ns_) / 1000000ULL;
        atomic_update_max(max_pts_gap_ms_, gap_ms);
    }
    last_pts_ns_ = now;
    return now;
}

void AudioCapture::emit_silence_frame() {
    const size_t target_samples = static_cast<size_t>(period_frames_) * channels_;
    const int16_t* prev_ptr = reusable_frame_.pcm.data();
    const bool had_cap = reusable_frame_.pcm.capacity() > 0;
    reusable_frame_.pts_mono_ns = next_monotonic_pts();
    reusable_frame_.sample_rate = sample_rate_;
    reusable_frame_.channels = channels_;
    reusable_frame_.is_silence = true;
    reusable_frame_.pcm.assign(target_samples, 0);
    if (had_cap && reusable_frame_.pcm.data() != prev_ptr) {
        pcm_buffer_reallocs_.fetch_add(1, std::memory_order_relaxed);
    }
    silence_frames_.fetch_add(1, std::memory_order_relaxed);
    if (cb_) cb_(reusable_frame_);
}

void AudioCapture::interruptible_sleep_ms(uint32_t ms) {
    std::unique_lock<std::mutex> lk(wait_mtx_);
    wait_cv_.wait_for(lk, std::chrono::milliseconds(ms), [this]() {
        return stop_flag_.load(std::memory_order_acquire);
    });
}

int AudioCapture::resolve_and_open(AudioDeviceInfo* matched_out,
                                   AudioHwParams* actual_out,
                                   std::string* resolved_dev_out) {
    if (!backend_) return -ENODEV;

    std::string target_pcm;
    AudioDeviceInfo matched{};

    const bool use_name_match =
        (device_.empty() || device_ == "auto" || device_.rfind("name:", 0) == 0);

    if (use_name_match) {
        const std::string needle =
            (device_.rfind("name:", 0) == 0) ? device_.substr(5) : device_name_;
        auto devices = backend_->enumerate_capture_devices();
        if (!match_audio_device_by_name(devices, needle, &matched)) {
            return -ENODEV;
        }
        target_pcm = matched.pcm_device;
    } else {
        target_pcm = device_;
        matched.pcm_device = device_;
        matched.name = device_;
    }

    AudioHwParams req;
    req.sample_rate = sample_rate_;
    req.channels = channels_;
    req.period_frames = period_frames_;
    req.buffer_frames = buffer_frames_;

    AudioHwParams actual = req;
    int rc = backend_->open(target_pcm, req, &actual);
    if (rc < 0) {
        backend_->close();
        return rc;
    }

    if (matched_out) *matched_out = matched;
    if (actual_out) *actual_out = actual;
    if (resolved_dev_out) *resolved_dev_out = target_pcm;
    return 0;
}

void AudioCapture::capture_loop() {
    const uint32_t period_ms = std::max<uint32_t>(
        1U, static_cast<uint32_t>((static_cast<uint64_t>(period_frames_) * 1000ULL) /
                                  std::max<uint32_t>(1U, sample_rate_)));
    // Pre-allocate reusable PCM frame buffer once to eliminate 50 Hz per-frame heap allocations.
    reusable_frame_.pcm.reserve(static_cast<size_t>(period_frames_) * std::max<uint32_t>(1U, channels_));

    if (!backend_) {
        std::fprintf(stderr,
                     "[audio] ERROR: no ALSA backend compiled/available; entering degraded silence mode (NOT real capture)\n");
        alsa_hw_active_.store(false, std::memory_order_release);
        mode_.store(IPC_AUDIO_DEGRADED_VIDEO_ONLY, std::memory_order_release);
        auto next_tick = std::chrono::steady_clock::now();
        while (!stop_flag_.load(std::memory_order_acquire)) {
            emit_silence_frame();
            next_tick += std::chrono::milliseconds(period_ms);
            std::unique_lock<std::mutex> lk(wait_mtx_);
            wait_cv_.wait_until(lk, next_tick, [this]() {
                return stop_flag_.load(std::memory_order_acquire);
            });
        }
        return;
    }

    bool active = false;
    bool had_connected_once = false;
    uint64_t disconnected_since_ns = 0;
    uint64_t last_reconnect_try_ns = 0;
    uint64_t open_fail_logs = 0;
    int consecutive_errors = 0;
    std::string active_dev;
    std::vector<int16_t> buf(static_cast<size_t>(period_frames_) * channels_, 0);

    auto try_activate = [&](bool is_reconnect) -> bool {
        AudioDeviceInfo matched{};
        AudioHwParams actual{};
        std::string resolved_dev;
        int rc = resolve_and_open(&matched, &actual, &resolved_dev);
        if (rc < 0) {
            if (open_fail_logs == 0 || (open_fail_logs % 20 == 0)) {
                std::fprintf(stderr,
                             "[audio] WARN: ALSA capture open/match failed (mode=%s target='%s' backend=%s err=%d:%s); "
                             "staying in degraded silence mode\n",
                             device_.c_str(), device_name_.c_str(),
                             backend_->backend_name().c_str(), rc, std::strerror(-rc));
            }
            ++open_fail_logs;
            return false;
        }

        open_fail_logs = 0;
        consecutive_errors = 0;
        active_dev = resolved_dev;
        if (actual.period_frames > 0 && actual.period_frames != period_frames_) {
            const size_t new_samples = static_cast<size_t>(actual.period_frames) * actual.channels;
            buf.assign(new_samples, 0);
            if (reusable_frame_.pcm.capacity() < new_samples) {
                reusable_frame_.pcm.reserve(new_samples);
            }
        }

        {
            std::lock_guard<std::mutex> lk(meta_mtx_);
            backend_name_ = backend_->backend_name();
            resolved_device_ = resolved_dev;
            matched_card_id_ = matched.id;
            matched_card_name_ = matched.name;
            matched_card_driver_ = matched.driver;
            actual_hw_ = actual;
        }

        alsa_hw_active_.store(backend_->is_real_hardware(), std::memory_order_release);
        mode_.store(IPC_AUDIO_ACTIVE, std::memory_order_release);

        if (is_reconnect && disconnected_since_ns > 0) {
            uint64_t rec_ms = (mono_ns() - disconnected_since_ns) / 1000000ULL;
            last_reconnect_ms_.store(rec_ms, std::memory_order_relaxed);
            atomic_update_max(max_reconnect_ms_, rec_ms);
            uint64_t rec_cnt = reconnect_ok_count_.fetch_add(1, std::memory_order_relaxed) + 1ULL;
            std::fprintf(stderr,
                         "[audio] INFO: audio capture RECONNECTED #%lu in %lu ms "
                         "(backend=%s dev=%s card=%d id='%s' name='%s' driver='%s' "
                         "rate=%u ch=%u period=%u buffer=%u)\n",
                         static_cast<unsigned long>(rec_cnt),
                         static_cast<unsigned long>(rec_ms),
                         backend_->backend_name().c_str(),
                         resolved_dev.c_str(),
                         matched.card,
                         matched.id.c_str(),
                         matched.name.c_str(),
                         matched.driver.c_str(),
                         actual.sample_rate,
                         actual.channels,
                         actual.period_frames,
                         actual.buffer_frames);
        } else {
            std::fprintf(stderr,
                         "[audio] INFO: audio capture ACTIVE "
                         "(backend=%s hw=%d dev=%s card=%d id='%s' name='%s' driver='%s' "
                         "rate=%u ch=%u period=%u buffer=%u)\n",
                         backend_->backend_name().c_str(),
                         backend_->is_real_hardware() ? 1 : 0,
                         resolved_dev.c_str(),
                         matched.card,
                         matched.id.c_str(),
                         matched.name.c_str(),
                         matched.driver.c_str(),
                         actual.sample_rate,
                         actual.channels,
                         actual.period_frames,
                         actual.buffer_frames);
        }

        had_connected_once = true;
        return true;
    };

    auto enter_degraded = [&](int err_code, const char* reason) {
        backend_->close();
        alsa_hw_active_.store(false, std::memory_order_release);
        mode_.store(IPC_AUDIO_DEGRADED_VIDEO_ONLY, std::memory_order_release);
        active = false;
        disconnected_since_ns = mono_ns();
        last_reconnect_try_ns = disconnected_since_ns;
        uint64_t ucnt = unplug_count_.fetch_add(1, std::memory_order_relaxed) + 1ULL;
        std::fprintf(stderr,
                     "[audio] WARN: %s (dev=%s err=%d:%s unplug_cnt=%lu); "
                     "entering degraded silence fallback & auto-reconnect\n",
                     reason, active_dev.c_str(), err_code,
                     (err_code < 0 ? std::strerror(-err_code) : "ok"),
                     static_cast<unsigned long>(ucnt));
    };

    // Initial open attempt
    if (try_activate(/*is_reconnect=*/false)) {
        active = true;
    } else {
        alsa_hw_active_.store(false, std::memory_order_release);
        mode_.store(IPC_AUDIO_DEGRADED_VIDEO_ONLY, std::memory_order_release);
        disconnected_since_ns = mono_ns();
        last_reconnect_try_ns = disconnected_since_ns;
    }

    auto next_silence_tick = std::chrono::steady_clock::now();

    while (!stop_flag_.load(std::memory_order_acquire)) {
        if (!active) {
            emit_silence_frame();

            uint64_t now_ns = mono_ns();
            if (now_ns - last_reconnect_try_ns >=
                static_cast<uint64_t>(reconnect_interval_ms_) * 1000000ULL) {
                last_reconnect_try_ns = now_ns;
                if (try_activate(/*is_reconnect=*/had_connected_once)) {
                    active = true;
                    continue;
                }
            }

            next_silence_tick += std::chrono::milliseconds(period_ms);
            auto now_tp = std::chrono::steady_clock::now();
            if (next_silence_tick < now_tp) {
                next_silence_tick = now_tp + std::chrono::milliseconds(period_ms);
            }
            std::unique_lock<std::mutex> lk(wait_mtx_);
            wait_cv_.wait_until(lk, next_silence_tick, [this]() {
                return stop_flag_.load(std::memory_order_acquire);
            });
            continue;
        }

        const uint32_t req_frames = static_cast<uint32_t>(buf.size() / std::max<uint32_t>(1U, channels_));
        int n = backend_->read_frames(buf.data(), req_frames);
        if (n > 0) {
            consecutive_errors = 0;
            pcm_frames_.fetch_add(1, std::memory_order_relaxed);
            uint64_t pts = next_monotonic_pts();
            if (cb_) {
                const int16_t* prev_ptr = reusable_frame_.pcm.data();
                const bool had_cap = reusable_frame_.pcm.capacity() > 0;
                reusable_frame_.pts_mono_ns = pts;
                reusable_frame_.sample_rate = sample_rate_;
                reusable_frame_.channels = channels_;
                reusable_frame_.is_silence = false;
                reusable_frame_.pcm.assign(
                    buf.begin(),
                    buf.begin() + static_cast<ptrdiff_t>(n * static_cast<int>(channels_)));
                if (had_cap && reusable_frame_.pcm.data() != prev_ptr) {
                    pcm_buffer_reallocs_.fetch_add(1, std::memory_order_relaxed);
                }
                cb_(reusable_frame_);
            }
            continue;
        }

        if (n == -EPIPE) {
            uint64_t t0 = mono_ns();
            uint64_t xcnt = xrun_count_.fetch_add(1, std::memory_order_relaxed) + 1ULL;
            int prep_rc = backend_->prepare();
            uint64_t recover_us = (mono_ns() - t0) / 1000ULL;
            last_xrun_recover_us_.store(recover_us, std::memory_order_relaxed);
            atomic_update_max(max_xrun_recover_us_, recover_us);

            emit_silence_frame();
            std::fprintf(stderr,
                         "[audio] WARN: ALSA XRUN (-EPIPE) #%lu dev=%s prepare_rc=%d recover_us=%lu\n",
                         static_cast<unsigned long>(xcnt), active_dev.c_str(),
                         prep_rc, static_cast<unsigned long>(recover_us));

            if (prep_rc < 0) {
                if (prep_rc == -ENODEV || prep_rc == -EIO || ++consecutive_errors >= 3) {
                    enter_degraded(prep_rc, "ALSA prepare failed after XRUN");
                    next_silence_tick = std::chrono::steady_clock::now();
                }
            } else {
                consecutive_errors = 0;
            }
            continue;
        }

        if (n == -ESTRPIPE) {
            suspend_count_.fetch_add(1, std::memory_order_relaxed);
            int res_rc = backend_->resume();
            if (res_rc == -EAGAIN) {
                emit_silence_frame();
                interruptible_sleep_ms(10);
            } else if (res_rc < 0) {
                int prep_rc = backend_->prepare();
                emit_silence_frame();
                if (prep_rc < 0 && (prep_rc == -ENODEV || ++consecutive_errors >= 3)) {
                    enter_degraded(prep_rc, "ALSA resume/prepare failed after ESTRPIPE");
                    next_silence_tick = std::chrono::steady_clock::now();
                }
            } else {
                consecutive_errors = 0;
            }
            continue;
        }

        if (n == -ENODEV || n == -EIO || n == -ESHUTDOWN || ++consecutive_errors >= 5) {
            enter_degraded(n, "USB soundcard disconnected/error");
            next_silence_tick = std::chrono::steady_clock::now();
            continue;
        }

        interruptible_sleep_ms(5);
    }

    backend_->close();
    alsa_hw_active_.store(false, std::memory_order_release);
}

} // namespace edge_vision
