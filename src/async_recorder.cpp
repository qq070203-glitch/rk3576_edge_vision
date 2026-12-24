#include "async_recorder.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#ifdef HAVE_FFMPEG
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/avutil.h>
#include <libavutil/opt.h>
}
#endif

namespace edge_vision {

namespace {

uint64_t mono_ns() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

bool mkdir_p(const std::string& path) {
    if (path.empty()) return false;
    std::string cur;
    for (size_t i = 0; i < path.size(); ++i) {
        cur.push_back(path[i]);
        if (path[i] == '/' || i + 1 == path.size()) {
            if (cur == "/" || cur == ".") continue;
            if (mkdir(cur.c_str(), 0755) != 0 && errno != EEXIST) {
                return false;
            }
        }
    }
    return true;
}

bool ends_with(const std::string& s, const std::string& suffix) {
    return s.size() >= suffix.size() &&
           s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}

#ifndef HAVE_FFMPEG
bool write_all_fd(int fd, const uint8_t* data, size_t len) {
    size_t off = 0;
    while (off < len) {
        ssize_t n = write(fd, data + off, len - off);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        off += static_cast<size_t>(n);
    }
    return true;
}
#endif

#ifdef HAVE_FFMPEG
// Extracts Annex-B parameter sets (SPS/PPS for H.264, VPS/SPS/PPS for H.265)
// from an IDR packet if codec_header was not explicitly provided.
std::vector<uint8_t> extract_annexb_param_sets(const std::vector<uint8_t>& data, VideoCodec codec) {
    std::vector<uint8_t> out;
    if (data.size() < 5) return out;

    auto find_sc = [&](size_t from, size_t* sc_len) -> size_t {
        for (size_t i = from; i + 3 < data.size(); ++i) {
            if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1) {
                *sc_len = 3;
                return i;
            }
            if (i + 4 < data.size() &&
                data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 0 && data[i + 3] == 1) {
                *sc_len = 4;
                return i;
            }
        }
        return data.size();
    };

    size_t sc_len = 0;
    size_t pos = find_sc(0, &sc_len);
    while (pos < data.size()) {
        size_t body = pos + sc_len;
        size_t next_sc_len = 0;
        size_t next = find_sc(body, &next_sc_len);
        if (body < next) {
            uint8_t hdr = data[body];
            bool is_param = false;
            if (codec == VideoCodec::H264) {
                uint8_t nt = hdr & 0x1F;
                is_param = (nt == 7 || nt == 8); // SPS / PPS
            } else {
                uint8_t nt = (hdr >> 1) & 0x3F;
                is_param = (nt == 32 || nt == 33 || nt == 34); // VPS / SPS / PPS
            }
            if (is_param) {
                out.insert(out.end(), data.begin() + static_cast<std::ptrdiff_t>(pos),
                           data.begin() + static_cast<std::ptrdiff_t>(next));
            }
        }
        pos = next;
        sc_len = next_sc_len;
    }
    return out;
}
#endif

} // namespace

// =========================================================================
// PrerecordRing (IDR-Aligned In-Memory Circular Buffer)
// =========================================================================

PrerecordRing::PrerecordRing(int prerecord_seconds, size_t max_packets)
    : window_ns_(static_cast<uint64_t>(std::max(1, prerecord_seconds)) * 1000000000ULL),
      max_packets_(std::max<size_t>(16, max_packets)) {}

void PrerecordRing::push(const EncodedPacket& pkt) {
    std::lock_guard<std::mutex> lock(mutex_);
    packets_.push_back(pkt);

    // Drop frames strictly older than window_ns_, keeping the IDR boundary intact when possible.
    while (!packets_.empty() && pkt.pts_mono_ns > packets_.front().pts_mono_ns &&
           (pkt.pts_mono_ns - packets_.front().pts_mono_ns) > window_ns_) {
        packets_.pop_front();
    }
    while (packets_.size() > max_packets_) {
        packets_.pop_front();
    }
}

std::vector<EncodedPacket> PrerecordRing::snapshot_idr_aligned() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<EncodedPacket> out;
    if (packets_.empty()) return out;

    size_t idr_idx = packets_.size();
    for (size_t i = 0; i < packets_.size(); ++i) {
        if (!packets_[i].is_audio && packets_[i].is_idr) {
            idr_idx = i;
            break;
        }
    }
    if (idr_idx >= packets_.size()) {
        // No video IDR keyframe in ring yet: never emit non-decodable P/B-only lead-in.
        return out;
    }

    const uint64_t idr_pts_ns = packets_[idr_idx].pts_mono_ns;
    out.reserve(packets_.size() - idr_idx);
    // Align pre-record snapshot to the first video IDR: include all video packets from idr_idx
    // onwards, and only audio packets with pts_mono_ns >= idr_pts_ns so audio never precedes
    // session base_pts_ns (prevents negative PTS / av_interleaved_write_frame errors).
    for (size_t i = 0; i < packets_.size(); ++i) {
        const auto& p = packets_[i];
        if (!p.is_audio) {
            if (i >= idr_idx) {
                out.push_back(p);
            }
        } else if (p.pts_mono_ns >= idr_pts_ns) {
            out.push_back(p);
        }
    }
    return out;
}

size_t PrerecordRing::packet_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return packets_.size();
}

void PrerecordRing::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    packets_.clear();
}

// =========================================================================
// AsyncRecorder::MuxSession (FFmpeg libavformat or Host Stub)
// =========================================================================

struct AsyncRecorder::MuxSession {
    bool open = false;
    uint64_t event_id = 0;
    uint32_t seq_idx = 0;
    std::string final_name;
    std::string final_path;
    std::string tmp_path;
    uint64_t end_mono_ns = 0;
    uint64_t opened_mono_ns = 0;
    uint64_t base_pts_ns = 0;
    int64_t last_pts_90k = -1;
    int64_t last_audio_pts = -1;
    uint64_t last_video_rel_ns = 0;
    uint64_t last_audio_rel_ns = 0;
    bool has_video_rel = false;
    bool has_audio_rel = false;
    uint64_t frames_written = 0;
    uint64_t video_frames_in = 0;
    uint64_t audio_frames_in = 0;
    uint64_t audio_packets_out = 0;
    uint64_t bytes_written = 0;
    std::vector<int16_t> audio_pcm_fifo;
    uint64_t audio_fifo_base_pts_ns = 0;

#ifdef HAVE_FFMPEG
    AVFormatContext* fmt_ctx = nullptr;
    AVStream* video_st = nullptr;
    AVStream* audio_st = nullptr;
    AVCodecContext* audio_enc_ctx = nullptr;
    AVFrame* audio_frame = nullptr;
    AVPacket* avpkt = nullptr;
    AVPacket* audio_avpkt = nullptr;
#else
    int stub_fd = -1;
#endif
};

// =========================================================================
// AsyncRecorder
// =========================================================================

AsyncRecorder::AsyncRecorder(const EdgeVisionConfig& cfg, TsMirrorFn mirror_cb)
    : enabled_(cfg.enable_prerecord),
      format_(cfg.record_format),
      record_dir_(cfg.record_dir),
      pool_files_(std::max(2, cfg.record_pool_files)),
      fdatasync_ns_(static_cast<uint64_t>(std::max(1, cfg.record_fdatasync_sec)) * 1000000000ULL),
      queue_capacity_(std::max<size_t>(4, cfg.record_queue_capacity)),
      postrecord_ns_(static_cast<uint64_t>(std::max(1, cfg.postrecord_seconds)) * 1000000000ULL),
      prerecord_(cfg.prerecord_seconds,
                 static_cast<size_t>(std::max(1, cfg.prerecord_seconds) *
                                         (std::max(1, cfg.active_fps) + 60) +
                                     120)),
      mirror_cb_(std::move(mirror_cb)),
      codec_(cfg.codec),
      width_(cfg.width),
      height_(cfg.height),
      fps_(std::max(1, cfg.active_fps)),
      audio_enabled_(cfg.enable_audio),
      audio_sample_rate_(std::max<uint32_t>(8000U, cfg.audio_sample_rate)),
      audio_channels_(std::max<uint32_t>(1U, cfg.audio_channels)),
      audio_period_frames_(std::max<uint32_t>(64U, cfg.audio_period_frames)) {}

AsyncRecorder::~AsyncRecorder() {
    stop();
}

void AsyncRecorder::set_video_params(VideoCodec codec, int width, int height,
                                     const std::vector<uint8_t>& codec_header) {
    std::lock_guard<std::mutex> lk(meta_mutex_);
    codec_ = codec;
    if (width > 0) width_ = width;
    if (height > 0) height_ = height;
    if (!codec_header.empty()) {
        codec_header_ = codec_header;
    }
}

bool AsyncRecorder::fsync_file_path(const std::string& path) {
    int fd = open(path.c_str(), O_RDONLY);
    if (fd < 0) {
        fsync_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    int rc = fsync(fd);
    close(fd);
    if (rc != 0) {
        fsync_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    file_fsync_count_.fetch_add(1, std::memory_order_relaxed);
    return true;
}

bool AsyncRecorder::fsync_parent_dir() {
    int dir_fd = open(record_dir_.c_str(), O_RDONLY | O_DIRECTORY);
    if (dir_fd < 0) {
        fsync_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    int rc = fsync(dir_fd);
    close(dir_fd);
    if (rc != 0) {
        fsync_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    dir_fsync_count_.fetch_add(1, std::memory_order_relaxed);
    return true;
}

bool AsyncRecorder::cleanup_stale_tmp_files() {
    if (!mkdir_p(record_dir_)) return false;

    DIR* d = opendir(record_dir_.c_str());
    if (!d) return false;

    uint64_t removed = 0;
    while (struct dirent* ent = readdir(d)) {
        std::string name(ent->d_name);
        if (name == "." || name == "..") continue;
        if (ends_with(name, ".tmp")) {
            std::string full = record_dir_ + "/" + name;
            if (unlink(full.c_str()) == 0) {
                ++removed;
            }
        }
    }
    closedir(d);

    if (removed > 0) {
        tmp_cleaned_count_.fetch_add(removed, std::memory_order_relaxed);
        fsync_parent_dir();
    }
    return true;
}

void AsyncRecorder::enforce_retention_quota() {
    DIR* d = opendir(record_dir_.c_str());
    if (!d) return;

    const std::string ext = (format_ == RecordFormat::FMP4) ? ".mp4" : ".ts";
    std::vector<std::pair<time_t, std::string>> files;

    while (struct dirent* ent = readdir(d)) {
        std::string name(ent->d_name);
        if (name.rfind("alarm_", 0) == 0 && ends_with(name, ext)) {
            std::string full = record_dir_ + "/" + name;
            struct stat st {};
            if (stat(full.c_str(), &st) == 0) {
                files.emplace_back(st.st_mtime, std::move(full));
            }
        }
    }
    closedir(d);

    if (static_cast<int>(files.size()) <= pool_files_) return;

    std::sort(files.begin(), files.end(),
              [](const auto& a, const auto& b) {
                  if (a.first != b.first) return a.first < b.first;
                  return a.second < b.second;
              });

    size_t to_remove = files.size() - static_cast<size_t>(pool_files_);
    bool any_removed = false;
    for (size_t i = 0; i < to_remove; ++i) {
        if (unlink(files[i].second.c_str()) == 0) {
            any_removed = true;
        }
    }
    if (any_removed) {
        fsync_parent_dir();
    }
}

bool AsyncRecorder::open_mux_session(MuxSession& sess, uint64_t event_id, uint32_t seq_idx,
                                     const EncodedPacket* first_video_pkt) {
    abort_mux_session(sess);

    const char* ext = (format_ == RecordFormat::FMP4) ? "mp4" : "ts";
    char fname[128];
    std::snprintf(fname, sizeof(fname), "alarm_%04lu_%03u.%s",
                  static_cast<unsigned long>(event_id), seq_idx, ext);
    sess.event_id = event_id;
    sess.seq_idx = seq_idx;
    sess.final_name = fname;
    sess.final_path = record_dir_ + "/" + sess.final_name;
    sess.tmp_path = sess.final_path + ".tmp";
    sess.opened_mono_ns = mono_ns();
    sess.base_pts_ns = first_video_pkt ? first_video_pkt->pts_mono_ns : 0;
    sess.last_pts_90k = -1;
    sess.last_audio_pts = -1;
    sess.last_video_rel_ns = 0;
    sess.last_audio_rel_ns = 0;
    sess.has_video_rel = false;
    sess.has_audio_rel = false;
    sess.frames_written = 0;
    sess.video_frames_in = 0;
    sess.audio_frames_in = 0;
    sess.audio_packets_out = 0;
    sess.bytes_written = 0;
    sess.audio_pcm_fifo.clear();
    sess.audio_pcm_fifo.reserve(4096U * audio_channels_);
    sess.audio_fifo_base_pts_ns = 0;

    VideoCodec codec;
    int width;
    int height;
    std::vector<uint8_t> header;
    {
        std::lock_guard<std::mutex> lk(meta_mutex_);
        codec = codec_;
        width = width_;
        height = height_;
        header = codec_header_;
    }

#ifdef HAVE_FFMPEG
    const char* fmt_name = (format_ == RecordFormat::FMP4) ? "mp4" : "mpegts";
    int rc = avformat_alloc_output_context2(&sess.fmt_ctx, nullptr, fmt_name, sess.tmp_path.c_str());
    if (rc < 0 || !sess.fmt_ctx) {
        mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        std::fprintf(stderr, "[recorder] ERROR: avformat_alloc_output_context2(%s) failed: %d\n",
                     fmt_name, rc);
        return false;
    }

    sess.video_st = avformat_new_stream(sess.fmt_ctx, nullptr);
    if (!sess.video_st) {
        mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        abort_mux_session(sess);
        return false;
    }

    AVCodecParameters* par = sess.video_st->codecpar;
    par->codec_type = AVMEDIA_TYPE_VIDEO;
    par->codec_id = (codec == VideoCodec::H265) ? AV_CODEC_ID_HEVC : AV_CODEC_ID_H264;
    par->width = width;
    par->height = height;
    par->format = AV_PIX_FMT_NV12;
    par->codec_tag = 0;

    if (header.empty() && first_video_pkt && !first_video_pkt->data.empty()) {
        header = extract_annexb_param_sets(first_video_pkt->data, codec);
    }
    if (!header.empty()) {
        par->extradata = static_cast<uint8_t*>(
            av_mallocz(header.size() + AV_INPUT_BUFFER_PADDING_SIZE));
        if (par->extradata) {
            std::memcpy(par->extradata, header.data(), header.size());
            par->extradata_size = static_cast<int>(header.size());
        }
    }

    sess.video_st->time_base = AVRational{1, 90000};
    sess.video_st->avg_frame_rate = AVRational{fps_, 1};

    // Optional audio track (FFmpeg built-in AAC encoder; compatible with both fMP4 & MPEG-TS).
    bool audio_ready = false;
    if (audio_enabled_) {
        const AVCodec* aac_codec = avcodec_find_encoder(AV_CODEC_ID_AAC);
        if (aac_codec) {
            sess.audio_enc_ctx = avcodec_alloc_context3(aac_codec);
            if (sess.audio_enc_ctx) {
                sess.audio_enc_ctx->sample_rate = static_cast<int>(audio_sample_rate_);
                sess.audio_enc_ctx->bit_rate = 32000;
                sess.audio_enc_ctx->sample_fmt = AV_SAMPLE_FMT_FLTP;
                if (aac_codec->sample_fmts) {
                    bool fltp_ok = false;
                    for (const enum AVSampleFormat* sf = aac_codec->sample_fmts;
                         *sf != AV_SAMPLE_FMT_NONE; ++sf) {
                        if (*sf == AV_SAMPLE_FMT_FLTP) {
                            fltp_ok = true;
                            break;
                        }
                    }
                    if (!fltp_ok) {
                        sess.audio_enc_ctx->sample_fmt = aac_codec->sample_fmts[0];
                    }
                }
#if LIBAVCODEC_VERSION_INT >= AV_VERSION_INT(59, 24, 100)
                av_channel_layout_default(&sess.audio_enc_ctx->ch_layout,
                                          static_cast<int>(audio_channels_));
#else
                sess.audio_enc_ctx->channels = static_cast<int>(audio_channels_);
                sess.audio_enc_ctx->channel_layout =
                    static_cast<uint64_t>(av_get_default_channel_layout(static_cast<int>(audio_channels_)));
#endif
                sess.audio_enc_ctx->time_base = AVRational{1, static_cast<int>(audio_sample_rate_)};
                if (sess.fmt_ctx->oformat->flags & AVFMT_GLOBALHEADER) {
                    sess.audio_enc_ctx->flags |= AV_CODEC_FLAG_GLOBAL_HEADER;
                }
                int a_rc = avcodec_open2(sess.audio_enc_ctx, aac_codec, nullptr);
                if (a_rc >= 0) {
                    sess.audio_st = avformat_new_stream(sess.fmt_ctx, nullptr);
                    if (sess.audio_st &&
                        avcodec_parameters_from_context(sess.audio_st->codecpar, sess.audio_enc_ctx) >= 0) {
                        sess.audio_st->time_base = AVRational{1, static_cast<int>(audio_sample_rate_)};
                        sess.audio_frame = av_frame_alloc();
                        sess.audio_avpkt = av_packet_alloc();
                        if (sess.audio_frame && sess.audio_avpkt) {
                            sess.audio_frame->nb_samples =
                                (sess.audio_enc_ctx->frame_size > 0) ? sess.audio_enc_ctx->frame_size : 1024;
                            sess.audio_frame->format = sess.audio_enc_ctx->sample_fmt;
                            sess.audio_frame->sample_rate = sess.audio_enc_ctx->sample_rate;
#if LIBAVCODEC_VERSION_INT >= AV_VERSION_INT(59, 24, 100)
                            av_channel_layout_copy(&sess.audio_frame->ch_layout,
                                                   &sess.audio_enc_ctx->ch_layout);
#else
                            sess.audio_frame->channels = sess.audio_enc_ctx->channels;
                            sess.audio_frame->channel_layout = sess.audio_enc_ctx->channel_layout;
#endif
                            if (av_frame_get_buffer(sess.audio_frame, 0) >= 0) {
                                audio_ready = true;
                            }
                        }
                    }
                } else {
                    std::fprintf(stderr, "[recorder] WARN: avcodec_open2(AAC) failed: %d; recording video-only\n", a_rc);
                }
            }
            if (!audio_ready) {
                if (sess.audio_avpkt) av_packet_free(&sess.audio_avpkt);
                if (sess.audio_frame) av_frame_free(&sess.audio_frame);
                if (sess.audio_enc_ctx) avcodec_free_context(&sess.audio_enc_ctx);
                sess.audio_st = nullptr;
            }
        } else {
            std::fprintf(stderr, "[recorder] WARN: AV_CODEC_ID_AAC encoder unavailable; recording video-only\n");
        }
    }
    audio_track_active_.store(audio_ready, std::memory_order_relaxed);

    if (!(sess.fmt_ctx->oformat->flags & AVFMT_NOFILE)) {
        rc = avio_open(&sess.fmt_ctx->pb, sess.tmp_path.c_str(), AVIO_FLAG_WRITE);
        if (rc < 0) {
            mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
            std::fprintf(stderr, "[recorder] ERROR: avio_open(%s) failed: %d\n",
                         sess.tmp_path.c_str(), rc);
            abort_mux_session(sess);
            return false;
        }
    }

    AVDictionary* opts = nullptr;
    if (format_ == RecordFormat::FMP4) {
        // Fragmented MP4: immediately playable & power-loss resilient per GOP fragment.
        av_dict_set(&opts, "movflags", "frag_keyframe+empty_moov+default_base_moof", 0);
    }
    rc = avformat_write_header(sess.fmt_ctx, &opts);
    av_dict_free(&opts);
    if (rc < 0) {
        mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        std::fprintf(stderr, "[recorder] ERROR: avformat_write_header(%s) failed: %d\n",
                     sess.tmp_path.c_str(), rc);
        abort_mux_session(sess);
        return false;
    }

    sess.avpkt = av_packet_alloc();
    if (!sess.avpkt) {
        mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        abort_mux_session(sess);
        return false;
    }
#else
    (void)codec;
    (void)width;
    (void)height;
    (void)header;
    sess.stub_fd = open(sess.tmp_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (sess.stub_fd < 0) {
        mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    const char magic[8] = {'R', 'K', 'S', 'T', 'U', 'B', '0', '1'};
    write_all_fd(sess.stub_fd, reinterpret_cast<const uint8_t*>(magic), sizeof(magic));
    sess.bytes_written += sizeof(magic);
    audio_track_active_.store(audio_enabled_, std::memory_order_relaxed);
#endif

    sess.open = true;
    active_segment_idx_.store(seq_idx, std::memory_order_relaxed);
    return true;
}

bool AsyncRecorder::encode_and_mux_audio_frame(MuxSession& sess,
                                               const int16_t* samples,
                                               int nb_samples,
                                               int64_t pts_samples) {
#ifdef HAVE_FFMPEG
    if (!sess.audio_enc_ctx || !sess.audio_st || !sess.audio_frame || !sess.audio_avpkt || !samples || nb_samples <= 0) {
        return true;
    }

    if (av_frame_make_writable(sess.audio_frame) < 0) {
        mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }

    sess.audio_frame->nb_samples = nb_samples;
    if (sess.last_audio_pts >= 0 && pts_samples <= sess.last_audio_pts) {
        audio_pts_regressions_.fetch_add(1, std::memory_order_relaxed);
        pts_samples = sess.last_audio_pts + nb_samples;
    }
    sess.last_audio_pts = pts_samples;
    sess.audio_frame->pts = pts_samples;

    const int ch = static_cast<int>(audio_channels_);
    if (sess.audio_enc_ctx->sample_fmt == AV_SAMPLE_FMT_FLTP) {
        for (int c = 0; c < ch; ++c) {
            auto* dst = reinterpret_cast<float*>(sess.audio_frame->data[c]);
            for (int i = 0; i < nb_samples; ++i) {
                dst[i] = static_cast<float>(samples[i * ch + c]) / 32768.0f;
            }
        }
    } else if (sess.audio_enc_ctx->sample_fmt == AV_SAMPLE_FMT_S16) {
        std::memcpy(sess.audio_frame->data[0], samples,
                    static_cast<size_t>(nb_samples * ch) * sizeof(int16_t));
    } else {
        // Fallback: zero-fill unsupported format safely
        for (int c = 0; c < ch; ++c) {
            if (sess.audio_frame->data[c]) {
                std::memset(sess.audio_frame->data[c], 0, static_cast<size_t>(nb_samples) * sizeof(float));
            }
        }
    }

    int rc = avcodec_send_frame(sess.audio_enc_ctx, sess.audio_frame);
    if (rc < 0) {
        mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }

    while (true) {
        av_packet_unref(sess.audio_avpkt);
        rc = avcodec_receive_packet(sess.audio_enc_ctx, sess.audio_avpkt);
        if (rc == AVERROR(EAGAIN) || rc == AVERROR_EOF) {
            break;
        }
        if (rc < 0) {
            mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        sess.audio_avpkt->stream_index = sess.audio_st->index;
        av_packet_rescale_ts(sess.audio_avpkt, sess.audio_enc_ctx->time_base, sess.audio_st->time_base);
        const int pkt_bytes = sess.audio_avpkt->size;
        int wrc = av_interleaved_write_frame(sess.fmt_ctx, sess.audio_avpkt);
        if (wrc < 0) {
            mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        ++sess.audio_packets_out;
        audio_packets_muxed_.fetch_add(1, std::memory_order_relaxed);
        sess.bytes_written += static_cast<uint64_t>(std::max(0, pkt_bytes));
    }
    return true;
#else
    (void)sess;
    (void)samples;
    (void)nb_samples;
    (void)pts_samples;
    return true;
#endif
}

void AsyncRecorder::flush_audio_encoder(MuxSession& sess) {
#ifdef HAVE_FFMPEG
    if (!sess.audio_enc_ctx || !sess.audio_st || !sess.audio_frame || !sess.audio_avpkt || !sess.fmt_ctx) {
        return;
    }

    const int ch = static_cast<int>(audio_channels_);
    const int frame_samples =
        (sess.audio_enc_ctx->frame_size > 0) ? sess.audio_enc_ctx->frame_size : 1024;

    // Zero-pad any remaining tail PCM samples in the 1024-sample FIFO so tail audio is never lost.
    if (!sess.audio_pcm_fifo.empty()) {
        const size_t target_elems = static_cast<size_t>(frame_samples * ch);
        if (sess.audio_pcm_fifo.size() < target_elems) {
            sess.audio_pcm_fifo.resize(target_elems, 0);
        }
        const uint64_t rel_ns =
            (sess.audio_fifo_base_pts_ns >= sess.base_pts_ns)
                ? (sess.audio_fifo_base_pts_ns - sess.base_pts_ns)
                : 0ULL;
        const int64_t pts_samples = static_cast<int64_t>(
            (rel_ns * static_cast<uint64_t>(audio_sample_rate_)) / 1000000000ULL);
        encode_and_mux_audio_frame(sess, sess.audio_pcm_fifo.data(), frame_samples, pts_samples);
        sess.audio_pcm_fifo.clear();
    }

    // Explicit EOF flush of AAC encoder.
    if (avcodec_send_frame(sess.audio_enc_ctx, nullptr) >= 0) {
        while (true) {
            av_packet_unref(sess.audio_avpkt);
            int rc = avcodec_receive_packet(sess.audio_enc_ctx, sess.audio_avpkt);
            if (rc == AVERROR(EAGAIN) || rc == AVERROR_EOF || rc < 0) {
                break;
            }
            sess.audio_avpkt->stream_index = sess.audio_st->index;
            av_packet_rescale_ts(sess.audio_avpkt, sess.audio_enc_ctx->time_base, sess.audio_st->time_base);
            const int pkt_bytes = sess.audio_avpkt->size;
            if (av_interleaved_write_frame(sess.fmt_ctx, sess.audio_avpkt) >= 0) {
                ++sess.audio_packets_out;
                audio_packets_muxed_.fetch_add(1, std::memory_order_relaxed);
                sess.bytes_written += static_cast<uint64_t>(std::max(0, pkt_bytes));
            }
        }
    }
#else
    (void)sess;
#endif
}

void AsyncRecorder::release_mux_resources(MuxSession& sess) {
#ifdef HAVE_FFMPEG
    if (sess.audio_avpkt) {
        av_packet_free(&sess.audio_avpkt);
    }
    if (sess.audio_frame) {
        av_frame_free(&sess.audio_frame);
    }
    if (sess.audio_enc_ctx) {
        avcodec_free_context(&sess.audio_enc_ctx);
    }
    if (sess.avpkt) {
        av_packet_free(&sess.avpkt);
    }
    if (sess.fmt_ctx) {
        if (sess.fmt_ctx->pb) {
            avio_closep(&sess.fmt_ctx->pb);
        }
        avformat_free_context(sess.fmt_ctx);
        sess.fmt_ctx = nullptr;
        sess.video_st = nullptr;
        sess.audio_st = nullptr;
    }
#else
    if (sess.stub_fd >= 0) {
        close(sess.stub_fd);
        sess.stub_fd = -1;
    }
#endif
    sess.audio_pcm_fifo.clear();
}

bool AsyncRecorder::write_mux_packet(MuxSession& sess, const EncodedPacket& pkt) {
    if (!sess.open || pkt.data.empty()) return true;

    if (pkt.is_audio) {
        if (!audio_enabled_) return true;
        // Never allow an audio packet preceding session base_pts_ns (guards against negative PTS
        // and av_interleaved_write_frame interleaving errors at pre-record splice start).
        if (sess.base_pts_ns > 0 && pkt.pts_mono_ns < sess.base_pts_ns) {
            pre_base_audio_dropped_.fetch_add(1, std::memory_order_relaxed);
            return true;
        }
        const uint64_t rel_ns =
            (pkt.pts_mono_ns >= sess.base_pts_ns) ? (pkt.pts_mono_ns - sess.base_pts_ns) : 0ULL;
        sess.last_audio_rel_ns = rel_ns;
        sess.has_audio_rel = true;
        if (sess.has_video_rel) {
            const int64_t off_us =
                static_cast<int64_t>(static_cast<int64_t>(sess.last_video_rel_ns) -
                                     static_cast<int64_t>(sess.last_audio_rel_ns)) /
                1000LL;
            last_session_av_offset_us_.store(off_us, std::memory_order_relaxed);
        }

        const size_t total_samples = pkt.data.size() / sizeof(int16_t);
        if (total_samples == 0) return true;
        ++sess.audio_frames_in;
        audio_frames_written_.fetch_add(1, std::memory_order_relaxed);

#ifdef HAVE_FFMPEG
        if (!sess.audio_enc_ctx || !sess.audio_st) return true;
        const auto* pcm_ptr = reinterpret_cast<const int16_t*>(pkt.data.data());
        if (sess.audio_pcm_fifo.empty()) {
            sess.audio_fifo_base_pts_ns = pkt.pts_mono_ns;
        }
        sess.audio_pcm_fifo.insert(sess.audio_pcm_fifo.end(), pcm_ptr, pcm_ptr + total_samples);

        const int ch = static_cast<int>(audio_channels_);
        const int frame_samples =
            (sess.audio_enc_ctx->frame_size > 0) ? sess.audio_enc_ctx->frame_size : 1024;
        const size_t frame_elems = static_cast<size_t>(frame_samples * ch);
        const uint64_t frame_dur_ns =
            (static_cast<uint64_t>(frame_samples) * 1000000000ULL) / audio_sample_rate_;

        while (sess.audio_pcm_fifo.size() >= frame_elems) {
            const uint64_t fifo_rel_ns =
                (sess.audio_fifo_base_pts_ns >= sess.base_pts_ns)
                    ? (sess.audio_fifo_base_pts_ns - sess.base_pts_ns)
                    : 0ULL;
            const int64_t pts_samples = static_cast<int64_t>(
                (fifo_rel_ns * static_cast<uint64_t>(audio_sample_rate_)) / 1000000000ULL);
            if (!encode_and_mux_audio_frame(sess, sess.audio_pcm_fifo.data(), frame_samples, pts_samples)) {
                return false;
            }
            sess.audio_pcm_fifo.erase(sess.audio_pcm_fifo.begin(),
                                      sess.audio_pcm_fifo.begin() + static_cast<ptrdiff_t>(frame_elems));
            sess.audio_fifo_base_pts_ns += frame_dur_ns;
        }
        return true;
#else
        const int64_t pts_samples = static_cast<int64_t>(
            (rel_ns * static_cast<uint64_t>(audio_sample_rate_)) / 1000000000ULL);
        if (sess.last_audio_pts >= 0 && pts_samples <= sess.last_audio_pts) {
            audio_pts_regressions_.fetch_add(1, std::memory_order_relaxed);
        }
        sess.last_audio_pts = std::max(pts_samples, sess.last_audio_pts + 1);
        uint32_t len_be = static_cast<uint32_t>(pkt.data.size());
        uint8_t hdr[5] = {
            static_cast<uint8_t>((len_be >> 24) & 0xFF),
            static_cast<uint8_t>((len_be >> 16) & 0xFF),
            static_cast<uint8_t>((len_be >> 8) & 0xFF),
            static_cast<uint8_t>(len_be & 0xFF),
            static_cast<uint8_t>(2) // audio marker
        };
        if (!write_all_fd(sess.stub_fd, hdr, sizeof(hdr)) ||
            !write_all_fd(sess.stub_fd, pkt.data.data(), pkt.data.size())) {
            mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        ++sess.audio_packets_out;
        audio_packets_muxed_.fetch_add(1, std::memory_order_relaxed);
        sess.bytes_written += pkt.data.size();
        return true;
#endif
    }

    if (sess.base_pts_ns == 0 && pkt.pts_mono_ns > 0) {
        sess.base_pts_ns = pkt.pts_mono_ns;
    }
    uint64_t rel_ns = (pkt.pts_mono_ns >= sess.base_pts_ns) ? (pkt.pts_mono_ns - sess.base_pts_ns) : 0;
    sess.last_video_rel_ns = rel_ns;
    sess.has_video_rel = true;
    if (sess.has_audio_rel) {
        const int64_t off_us =
            static_cast<int64_t>(static_cast<int64_t>(sess.last_video_rel_ns) -
                                 static_cast<int64_t>(sess.last_audio_rel_ns)) /
            1000LL;
        last_session_av_offset_us_.store(off_us, std::memory_order_relaxed);
    }
    int64_t pts_90k = static_cast<int64_t>((rel_ns * 90ULL) / 1000000ULL);
    const int64_t default_step = std::max<int64_t>(1, 90000 / std::max(1, fps_));
    if (sess.last_pts_90k >= 0 && pts_90k <= sess.last_pts_90k) {
        video_pts_regressions_.fetch_add(1, std::memory_order_relaxed);
        pts_90k = sess.last_pts_90k + default_step;
    }
    sess.last_pts_90k = pts_90k;

#ifdef HAVE_FFMPEG
    av_packet_unref(sess.avpkt);
    if (av_new_packet(sess.avpkt, static_cast<int>(pkt.data.size())) < 0) {
        mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    std::memcpy(sess.avpkt->data, pkt.data.data(), pkt.data.size());
    sess.avpkt->stream_index = sess.video_st->index;
    sess.avpkt->pts = pts_90k;
    sess.avpkt->dts = pts_90k;
    sess.avpkt->duration = default_step;
    if (pkt.is_idr) {
        sess.avpkt->flags |= AV_PKT_FLAG_KEY;
    }
    av_packet_rescale_ts(sess.avpkt, AVRational{1, 90000}, sess.video_st->time_base);

    int rc = av_interleaved_write_frame(sess.fmt_ctx, sess.avpkt);
    if (rc < 0) {
        mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
#else
    uint32_t len_be = static_cast<uint32_t>(pkt.data.size());
    uint8_t hdr[5] = {
        static_cast<uint8_t>((len_be >> 24) & 0xFF),
        static_cast<uint8_t>((len_be >> 16) & 0xFF),
        static_cast<uint8_t>((len_be >> 8) & 0xFF),
        static_cast<uint8_t>(len_be & 0xFF),
        static_cast<uint8_t>(pkt.is_idr ? 1 : 0)
    };
    if (!write_all_fd(sess.stub_fd, hdr, sizeof(hdr)) ||
        !write_all_fd(sess.stub_fd, pkt.data.data(), pkt.data.size())) {
        mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
#endif

    ++sess.frames_written;
    ++sess.video_frames_in;
    video_frames_written_.fetch_add(1, std::memory_order_relaxed);
    sess.bytes_written += pkt.data.size();
    if (mirror_cb_) {
        mirror_cb_(pkt.data.data(), pkt.data.size());
    }
    return true;
}

bool AsyncRecorder::finalize_mux_session(MuxSession& sess) {
    if (!sess.open) return false;
    const uint64_t t0 = mono_ns();

#ifdef HAVE_FFMPEG
    // Explicitly flush AAC 1024-sample FIFO and encoder BEFORE writing container trailer.
    flush_audio_encoder(sess);
    if (sess.fmt_ctx) {
        int tr = av_write_trailer(sess.fmt_ctx);
        if (tr < 0) {
            mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        }
        if (sess.fmt_ctx->pb) {
            avio_flush(sess.fmt_ctx->pb);
        }
    }
#endif
    release_mux_resources(sess);
    sess.open = false;

    if (sess.frames_written == 0) {
        unlink(sess.tmp_path.c_str());
        return false;
    }

    // Dual fsync durability protocol:
    // 1) fsync(target tmp file) -> data blocks & inode metadata persisted
    // 2) rename(tmp -> final)   -> atomic directory entry replacement
    // 3) fsync(parent dir_fd)   -> directory entry persisted across power loss
    bool file_synced = fsync_file_path(sess.tmp_path);
    if (rename(sess.tmp_path.c_str(), sess.final_path.c_str()) != 0) {
        mux_err_cnt_.fetch_add(1, std::memory_order_relaxed);
        unlink(sess.tmp_path.c_str());
        return false;
    }
    bool dir_synced = fsync_parent_dir();

    const uint32_t elapsed_ms = static_cast<uint32_t>((mono_ns() - t0) / 1000000ULL);
    last_write_ms_.store(elapsed_ms, std::memory_order_relaxed);
    uint32_t prev_max = max_write_ms_.load(std::memory_order_relaxed);
    while (elapsed_ms > prev_max &&
           !max_write_ms_.compare_exchange_weak(prev_max, elapsed_ms, std::memory_order_relaxed)) {}

    files_committed_.fetch_add(1, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lk(meta_mutex_);
        last_committed_file_ = sess.final_name;
    }

    enforce_retention_quota();

    std::fprintf(stderr,
                 "[recorder] committed %s (v_frames=%lu a_frames=%lu a_pkts=%lu bytes=%luB finalize_ms=%u fsync_ok=%d/%d)\n",
                 sess.final_name.c_str(),
                 static_cast<unsigned long>(sess.video_frames_in),
                 static_cast<unsigned long>(sess.audio_frames_in),
                 static_cast<unsigned long>(sess.audio_packets_out),
                 static_cast<unsigned long>(sess.bytes_written),
                 elapsed_ms, file_synced ? 1 : 0, dir_synced ? 1 : 0);
    return file_synced && dir_synced;
}

void AsyncRecorder::abort_mux_session(MuxSession& sess) {
    release_mux_resources(sess);
    if (!sess.tmp_path.empty()) {
        unlink(sess.tmp_path.c_str());
    }
    sess.open = false;
}

bool AsyncRecorder::start() {
    if (!enabled_ || io_thread_.joinable()) return true;
    if (!cleanup_stale_tmp_files()) {
        std::fprintf(stderr, "[recorder] ERROR: failed to prepare record_dir '%s'\n",
                     record_dir_.c_str());
        return false;
    }

    stop_flag_.store(false, std::memory_order_release);
    recording_active_.store(false, std::memory_order_release);
    io_thread_ = std::thread(&AsyncRecorder::io_loop, this);
    return true;
}

void AsyncRecorder::stop() {
    if (!io_thread_.joinable()) return;
    stop_flag_.store(true, std::memory_order_release);
    q_cv_.notify_all();
    io_thread_.join();
    recording_active_.store(false, std::memory_order_release);
}

bool AsyncRecorder::enqueue_nonblocking(EncodedPacket pkt) {
    if (!enabled_) return true;

    // Always maintain the in-memory IDR-aligned pre-record ring (RAM-only, zero flash wear).
    prerecord_.push(pkt);

    // Only push to the bounded disk queue when an alarm recording session is active.
    if (!recording_active_.load(std::memory_order_acquire)) {
        return true;
    }

    std::lock_guard<std::mutex> lock(q_mutex_);
    if (queue_.size() >= queue_capacity_) {
        dropped_frames_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    queue_.push_back(std::move(pkt));
    queue_depth_.store(static_cast<uint32_t>(queue_.size()), std::memory_order_relaxed);
    q_cv_.notify_one();
    return true;
}

void AsyncRecorder::on_alarm_trigger(uint64_t event_id, uint64_t trigger_mono_ns) {
    if (!enabled_) return;
    const uint64_t now = trigger_mono_ns > 0 ? trigger_mono_ns : mono_ns();
    {
        std::lock_guard<std::mutex> lock(q_mutex_);
        pending_alarm_ = true;
        pending_alarm_id_ = (event_id > 0) ? event_id : ++auto_alarm_seq_;
        pending_alarm_mono_ns_ = now;
    }
    recording_active_.store(true, std::memory_order_release);
    q_cv_.notify_one();
}

void AsyncRecorder::trigger_alarm_flush() {
    on_alarm_trigger(0, mono_ns());
}

RecorderStats AsyncRecorder::stats() const {
    RecorderStats st;
    st.queue_depth = queue_depth_.load(std::memory_order_relaxed);
    st.dropped_frames = dropped_frames_.load(std::memory_order_relaxed);
    st.files_committed = files_committed_.load(std::memory_order_relaxed);
    st.file_fsync_count = file_fsync_count_.load(std::memory_order_relaxed);
    st.dir_fsync_count = dir_fsync_count_.load(std::memory_order_relaxed);
    st.fsync_err_cnt = fsync_err_cnt_.load(std::memory_order_relaxed);
    st.mux_err_cnt = mux_err_cnt_.load(std::memory_order_relaxed);
    st.tmp_cleaned_count = tmp_cleaned_count_.load(std::memory_order_relaxed);
    st.last_write_ms = last_write_ms_.load(std::memory_order_relaxed);
    st.max_write_ms = max_write_ms_.load(std::memory_order_relaxed);
    st.active_segment_idx = active_segment_idx_.load(std::memory_order_relaxed);
#ifdef HAVE_FFMPEG
    st.ffmpeg_active = true;
#else
    st.ffmpeg_active = false;
#endif
    st.recording_active = recording_active_.load(std::memory_order_acquire);
    st.audio_track_active = audio_track_active_.load(std::memory_order_relaxed);
    st.video_frames_written = video_frames_written_.load(std::memory_order_relaxed);
    st.audio_frames_written = audio_frames_written_.load(std::memory_order_relaxed);
    st.audio_packets_muxed = audio_packets_muxed_.load(std::memory_order_relaxed);
    st.video_pts_regressions = video_pts_regressions_.load(std::memory_order_relaxed);
    st.audio_pts_regressions = audio_pts_regressions_.load(std::memory_order_relaxed);
    st.pre_base_audio_dropped = pre_base_audio_dropped_.load(std::memory_order_relaxed);
    st.max_splice_jump_ms = static_cast<double>(max_splice_jump_us_.load(std::memory_order_relaxed)) / 1000.0;
    st.last_session_av_offset_ms =
        static_cast<double>(last_session_av_offset_us_.load(std::memory_order_relaxed)) / 1000.0;
    return st;
}

std::string AsyncRecorder::last_committed_file() const {
    std::lock_guard<std::mutex> lk(meta_mutex_);
    return last_committed_file_;
}

void AsyncRecorder::io_loop() {
    MuxSession sess;
    uint32_t session_seq = 0;
    uint64_t last_flush_ns = mono_ns();
    // Independent monotonic dedup cursors for video and audio so higher-rate audio (50 Hz)
    // and video (5-30 fps) never drop each other at the pre-record -> live splice boundary.
    uint64_t last_written_video_pts_ns = 0;
    uint64_t last_written_audio_pts_ns = 0;
    bool awaiting_video_splice = false;
    bool awaiting_audio_splice = false;
    const uint64_t nominal_video_step_ns = 1000000000ULL / static_cast<uint64_t>(std::max(1, fps_));
    const uint64_t nominal_audio_step_ns =
        (static_cast<uint64_t>(audio_period_frames_) * 1000000000ULL) /
        static_cast<uint64_t>(std::max<uint32_t>(1U, audio_sample_rate_));

    auto record_splice_jump = [&](uint64_t prev_pts_ns, uint64_t cur_pts_ns, uint64_t nominal_step_ns) {
        if (prev_pts_ns == 0 || cur_pts_ns <= prev_pts_ns) return;
        const uint64_t gap_ns = cur_pts_ns - prev_pts_ns;
        const uint64_t extra_ns = (gap_ns > nominal_step_ns) ? (gap_ns - nominal_step_ns) : 0ULL;
        const uint64_t extra_us = extra_ns / 1000ULL;
        uint64_t prev_max = max_splice_jump_us_.load(std::memory_order_relaxed);
        while (extra_us > prev_max &&
               !max_splice_jump_us_.compare_exchange_weak(prev_max, extra_us, std::memory_order_relaxed)) {}
    };

    auto write_dedup_packet = [&](const EncodedPacket& p, bool check_splice) {
        if (p.is_audio) {
            if (p.pts_mono_ns == 0 || p.pts_mono_ns > last_written_audio_pts_ns) {
                if (check_splice && awaiting_audio_splice) {
                    record_splice_jump(last_written_audio_pts_ns, p.pts_mono_ns, nominal_audio_step_ns);
                    awaiting_audio_splice = false;
                }
                write_mux_packet(sess, p);
                if (p.pts_mono_ns > last_written_audio_pts_ns) {
                    last_written_audio_pts_ns = p.pts_mono_ns;
                }
            }
        } else {
            if (p.pts_mono_ns == 0 || p.pts_mono_ns > last_written_video_pts_ns) {
                if (check_splice && awaiting_video_splice) {
                    record_splice_jump(last_written_video_pts_ns, p.pts_mono_ns, nominal_video_step_ns);
                    awaiting_video_splice = false;
                }
                write_mux_packet(sess, p);
                if (p.pts_mono_ns > last_written_video_pts_ns) {
                    last_written_video_pts_ns = p.pts_mono_ns;
                }
            }
        }
    };

    while (!stop_flag_.load(std::memory_order_acquire)) {
        bool alarm_triggered = false;
        uint64_t alarm_id = 0;
        uint64_t alarm_ns = 0;
        EncodedPacket pkt;
        bool has_pkt = false;

        {
            std::unique_lock<std::mutex> lock(q_mutex_);
            q_cv_.wait_until(lock, std::chrono::system_clock::now() + std::chrono::milliseconds(100), [&] {
                return pending_alarm_ || !queue_.empty() ||
                       stop_flag_.load(std::memory_order_acquire);
            });
            if (pending_alarm_) {
                alarm_triggered = true;
                alarm_id = pending_alarm_id_;
                alarm_ns = pending_alarm_mono_ns_;
                pending_alarm_ = false;
            }
            if (!queue_.empty()) {
                pkt = std::move(queue_.front());
                queue_.pop_front();
                queue_depth_.store(static_cast<uint32_t>(queue_.size()), std::memory_order_relaxed);
                has_pkt = true;
            }
        }

        if (alarm_triggered) {
            const uint64_t target_end = alarm_ns + postrecord_ns_;
            if (sess.open) {
                // Extend active post-record window seamlessly on consecutive alarms.
                if (target_end > sess.end_mono_ns) {
                    sess.end_mono_ns = target_end;
                }
            } else {
                // Take IDR-aligned pre-record snapshot OUTSIDE q_mutex_ (acyclic lock graph).
                auto pre = prerecord_.snapshot_idr_aligned();
                const EncodedPacket* first_vid = nullptr;
                for (const auto& p : pre) {
                    if (!p.is_audio && p.is_idr) {
                        first_vid = &p;
                        break;
                    }
                }
                if (first_vid) {
                    if (open_mux_session(sess, alarm_id, session_seq++, first_vid)) {
                        sess.end_mono_ns = target_end;
                        last_written_video_pts_ns = 0;
                        last_written_audio_pts_ns = 0;
                        for (const auto& p : pre) {
                            write_dedup_packet(p, /*check_splice=*/false);
                        }
                        awaiting_video_splice = (last_written_video_pts_ns > 0);
                        awaiting_audio_splice = (last_written_audio_pts_ns > 0);
                        last_flush_ns = mono_ns();
                    }
                } else {
                    // No IDR in pre-record ring yet; wait for next live IDR packet to open session.
                    sess.event_id = alarm_id;
                    sess.end_mono_ns = target_end;
                }
            }
        }

        if (has_pkt) {
            if (!sess.open && sess.end_mono_ns > 0 && !pkt.is_audio && pkt.is_idr) {
                if (open_mux_session(sess, sess.event_id, session_seq++, &pkt)) {
                    last_written_video_pts_ns = 0;
                    last_written_audio_pts_ns = 0;
                    awaiting_video_splice = false;
                    awaiting_audio_splice = false;
                    last_flush_ns = mono_ns();
                }
            }
            if (sess.open) {
                // Skip packets already spliced from the pre-record snapshot (per-track dedup).
                write_dedup_packet(pkt, /*check_splice=*/true);
            }
        }

        const uint64_t now = mono_ns();
        if (sess.open && (now - last_flush_ns) >= fdatasync_ns_) {
#ifdef HAVE_FFMPEG
            if (sess.fmt_ctx && sess.fmt_ctx->pb) {
                avio_flush(sess.fmt_ctx->pb);
            }
#endif
            last_flush_ns = now;
        }

        if (sess.end_mono_ns > 0 && now >= sess.end_mono_ns) {
            if (sess.open) {
                finalize_mux_session(sess);
            }
            sess.end_mono_ns = 0;
            bool still_pending = false;
            {
                std::lock_guard<std::mutex> lock(q_mutex_);
                still_pending = pending_alarm_;
                if (!still_pending) {
                    queue_.clear();
                    queue_depth_.store(0, std::memory_order_relaxed);
                }
            }
            if (!still_pending) {
                recording_active_.store(false, std::memory_order_release);
            }
        }
    }

    // Drain any queued packets for an open session on clean shutdown, then dual-fsync finalize.
    if (sess.open) {
        std::deque<EncodedPacket> tail;
        {
            std::lock_guard<std::mutex> lock(q_mutex_);
            tail.swap(queue_);
            queue_depth_.store(0, std::memory_order_relaxed);
        }
        for (const auto& p : tail) {
            write_dedup_packet(p, /*check_splice=*/true);
        }
        finalize_mux_session(sess);
    } else {
        std::lock_guard<std::mutex> lock(q_mutex_);
        queue_.clear();
        queue_depth_.store(0, std::memory_order_relaxed);
    }
    recording_active_.store(false, std::memory_order_release);
}

} // namespace edge_vision
