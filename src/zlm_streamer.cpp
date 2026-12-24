#include "zlm_streamer.hpp"

#include <cstdio>

namespace edge_vision {

namespace {

void set_err(std::string* err_out, const std::string& msg) {
    if (err_out) *err_out = msg;
}

#ifdef HAVE_ZLM
size_t find_start_code(const uint8_t* data, size_t len, size_t pos, size_t* sc_len) {
    for (size_t i = pos; i + 3 <= len; ++i) {
        if (data[i] == 0 && data[i + 1] == 0) {
            if (data[i + 2] == 1) {
                if (sc_len) *sc_len = 3;
                return i;
            }
            if (i + 4 <= len && data[i + 2] == 0 && data[i + 3] == 1) {
                if (sc_len) *sc_len = 4;
                return i;
            }
        }
    }
    if (sc_len) *sc_len = 0;
    return len;
}
#endif

} // namespace

ZlmStreamer::~ZlmStreamer() {
    stop();
}

bool ZlmStreamer::start(uint16_t rtsp_port, const std::string& app, const std::string& stream,
                        VideoCodec codec, int width, int height, float fps, uint32_t bitrate_kbps,
                        std::string* err_out) {
    stop();
#ifndef HAVE_ZLM
    (void)rtsp_port;
    (void)app;
    (void)stream;
    (void)codec;
    (void)width;
    (void)height;
    (void)fps;
    (void)bitrate_kbps;
    set_err(err_out, "built without HAVE_ZLM");
    return false;
#else
    static const char* kZlmIni =
        "[protocol]\n"
        "enable_rtsp=1\n"
        "enable_rtmp=0\n"
        "enable_hls=0\n"
        "enable_hls_fmp4=0\n"
        "enable_mp4=0\n"
        "enable_ts=0\n"
        "enable_fmp4=0\n"
        "enable_audio=0\n"
        "add_mute_audio=0\n";

    mk_config cfg{};
    cfg.thread_num = 2;
    cfg.log_level = 2; // Warn/Error only
    cfg.log_mask = LOG_CONSOLE;
    cfg.log_file_path = nullptr;
    cfg.log_file_days = 0;
    cfg.ini_is_path = 0;
    cfg.ini = kZlmIni;
    cfg.ssl_is_path = 0;
    cfg.ssl = nullptr;
    cfg.ssl_pwd = nullptr;
    mk_env_init(&cfg);

    uint16_t bound = mk_rtsp_server_start(rtsp_port, 0);
    if (bound == 0) {
        set_err(err_out, "mk_rtsp_server_start(" + std::to_string(rtsp_port) + ") failed");
        mk_stop_all_server();
        return false;
    }

    media_ = mk_media_create("__defaultVhost__", app.c_str(), stream.c_str(), 0.0f, 0, 0);
    if (!media_) {
        set_err(err_out, "mk_media_create failed");
        mk_stop_all_server();
        return false;
    }

    int mk_codec = (codec == VideoCodec::H265) ? MKCodecH265 : MKCodecH264;
    if (!mk_media_init_video(media_, mk_codec, width, height, fps,
                             static_cast<int>(bitrate_kbps * 1000U))) {
        set_err(err_out, "mk_media_init_video failed");
        mk_media_release(media_);
        media_ = nullptr;
        mk_stop_all_server();
        return false;
    }
    mk_media_init_complete(media_);

    codec_ = codec;
    bound_port_ = bound;
    app_ = app;
    stream_ = stream;
    base_pts_ns_ = 0;
    running_ = true;

    std::fprintf(stderr, "[zlm] RTSP server listening on rtsp://0.0.0.0:%u/%s/%s (%s %dx%d)\n",
                 bound_port_, app_.c_str(), stream_.c_str(),
                 codec_ == VideoCodec::H265 ? "H.265" : "H.264", width, height);
    return true;
#endif
}

void ZlmStreamer::stop() {
    if (!running_) return;
    running_ = false;
#ifdef HAVE_ZLM
    if (media_) {
        mk_media_release(media_);
        media_ = nullptr;
    }
    mk_stop_all_server();
#endif
    bound_port_ = 0;
}

std::string ZlmStreamer::rtsp_url(const std::string& host) const {
    if (!running_ || bound_port_ == 0) return "";
    return "rtsp://" + host + ":" + std::to_string(bound_port_) + "/" + app_ + "/" + stream_;
}

bool ZlmStreamer::push_annexb(const uint8_t* data, size_t len, uint64_t pts_mono_ns) {
#ifndef HAVE_ZLM
    (void)data;
    (void)len;
    (void)pts_mono_ns;
    return false;
#else
    if (!running_ || !media_ || !data || len < 4) return false;

    if (base_pts_ns_ == 0) {
        base_pts_ns_ = pts_mono_ns;
    }
    uint64_t pts_ms = (pts_mono_ns >= base_pts_ns_)
                          ? ((pts_mono_ns - base_pts_ns_) / 1000000ULL)
                          : 0ULL;

    size_t sc_len = 0;
    size_t cur = find_start_code(data, len, 0, &sc_len);
    uint64_t pushed_here = 0;

    while (cur < len) {
        size_t next_sc_len = 0;
        size_t next = find_start_code(data, len, cur + sc_len, &next_sc_len);
        size_t nalu_len = next - cur;
        if (nalu_len > sc_len) {
            int ok = (codec_ == VideoCodec::H265)
                         ? mk_media_input_h265(media_, data + cur, static_cast<int>(nalu_len),
                                               pts_ms, pts_ms)
                         : mk_media_input_h264(media_, data + cur, static_cast<int>(nalu_len),
                                               pts_ms, pts_ms);
            if (ok) {
                ++pushed_here;
                bytes_pushed_.fetch_add(nalu_len, std::memory_order_relaxed);
            }
        }
        cur = next;
        sc_len = next_sc_len;
    }

    if (pushed_here > 0) {
        nalus_pushed_.fetch_add(pushed_here, std::memory_order_relaxed);
        frames_pushed_.fetch_add(1, std::memory_order_relaxed);
        return true;
    }
    return false;
#endif
}

ZlmStreamerStats ZlmStreamer::stats() const {
    ZlmStreamerStats st{};
    st.frames_pushed = frames_pushed_.load(std::memory_order_relaxed);
    st.nalus_pushed = nalus_pushed_.load(std::memory_order_relaxed);
    st.bytes_pushed = bytes_pushed_.load(std::memory_order_relaxed);
    st.bound_port = bound_port_;
    return st;
}

} // namespace edge_vision
