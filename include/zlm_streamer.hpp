#ifndef RK3576_EDGE_VISION_ZLM_STREAMER_HPP_
#define RK3576_EDGE_VISION_ZLM_STREAMER_HPP_

#include "config.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>

#ifdef HAVE_ZLM
#include <mk_mediakit.h>
#endif

namespace edge_vision {

struct ZlmStreamerStats {
    uint64_t frames_pushed = 0;
    uint64_t nalus_pushed = 0;
    uint64_t bytes_pushed = 0;
    uint16_t bound_port = 0;
};

// Embedded ZLMediaKit C SDK (libmk_api) RTSP streamer.
// Feeds RK MPP H.264 / H.265 Annex-B NALUs directly into ZLMediaKit's
// RTSP server (no hand-rolled RTSP/RTP stack). Compiles as a stub without HAVE_ZLM.
class ZlmStreamer {
public:
    ZlmStreamer() = default;
    ~ZlmStreamer();

    ZlmStreamer(const ZlmStreamer&) = delete;
    ZlmStreamer& operator=(const ZlmStreamer&) = delete;

    bool start(uint16_t rtsp_port, const std::string& app, const std::string& stream,
               VideoCodec codec, int width, int height, float fps, uint32_t bitrate_kbps,
               std::string* err_out = nullptr);
    void stop();

    bool is_running() const { return running_; }
    uint16_t bound_port() const { return bound_port_; }
    std::string rtsp_url(const std::string& host = "0.0.0.0") const;

    // Splits Annex-B buffer into individual NALUs and feeds ZLMediaKit.
    bool push_annexb(const uint8_t* data, size_t len, uint64_t pts_mono_ns);

    ZlmStreamerStats stats() const;

private:
    bool running_ = false;
    VideoCodec codec_ = VideoCodec::H264;
    uint16_t bound_port_ = 0;
    std::string app_;
    std::string stream_;
    uint64_t base_pts_ns_ = 0;

    std::atomic<uint64_t> frames_pushed_{0};
    std::atomic<uint64_t> nalus_pushed_{0};
    std::atomic<uint64_t> bytes_pushed_{0};

#ifdef HAVE_ZLM
    mk_media media_ = nullptr;
#endif
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_ZLM_STREAMER_HPP_
