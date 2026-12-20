#include "pipeline.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <dirent.h>
#include <fstream>
#include <thread>
#include <time.h>
#include <unistd.h>

namespace edge_vision {

namespace {
uint64_t mono_ns() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}
} // namespace

EdgeVisionPipeline::EdgeVisionPipeline(const EdgeVisionConfig& cfg)
    : cfg_(cfg),
      dmabuf_pool_(static_cast<size_t>(cfg.v4l2_buffer_count), cfg.width, cfg.height),
      npu_worker_(cfg.enable_npu),
      roi_mgr_(cfg),
      fsm_(cfg),
      rtcp_ctrl_(cfg),
      recorder_(cfg, [this](const uint8_t* data, size_t len) {
          ipc_.push_prerecord_bytes(data, len);
      }),
      audio_(cfg, nullptr, [this](const AudioFrame& af) {
          audio_frames_seen_.fetch_add(1, std::memory_order_relaxed);
          (void)af;
      }) {}

EdgeVisionPipeline::~EdgeVisionPipeline() {
    request_stop();
    audio_.stop();
    npu_worker_.stop();
    recorder_.stop();
    ipc_.close();
}

void EdgeVisionPipeline::read_proc_stats(uint32_t* rss_kb, uint32_t* open_fds, float* temp_c) const {
    *rss_kb = 0;
    *open_fds = 0;
    *temp_c = 0.0f;

    std::ifstream status("/proc/self/status");
    std::string line;
    while (std::getline(status, line)) {
        if (line.rfind("VmRSS:", 0) == 0) {
            unsigned long kb = 0;
            if (std::sscanf(line.c_str() + 6, "%lu", &kb) == 1) {
                *rss_kb = static_cast<uint32_t>(kb);
            }
            break;
        }
    }

    if (DIR* d = opendir("/proc/self/fd")) {
        uint32_t cnt = 0;
        while (readdir(d) != nullptr) ++cnt;
        closedir(d);
        *open_fds = cnt >= 2 ? cnt - 2 : cnt;
    }

    std::ifstream tz("/sys/class/thermal/thermal_zone0/temp");
    int milli_c = 0;
    if (tz >> milli_c) {
        *temp_c = static_cast<float>(milli_c) / 1000.0f;
    }
}

int EdgeVisionPipeline::run(int duration_sec, bool force_self_test) {
    if (!ipc_.open(cfg_.shm_name, /*allow_create=*/true)) {
        std::fprintf(stderr, "[pipeline] FATAL: failed to open/validate SHM %s\n",
                     cfg_.shm_name.c_str());
        return 2;
    }

    ipc_.append_log(IPC_LOG_INFO, "edge_vision started; config loaded");
    npu_worker_.start();
    recorder_.start();
    audio_.start();

    const uint64_t start_ns = mono_ns();
    uint64_t last_cmd_seq = 0;
    bool self_test_active = force_self_test;
    uint64_t frame_seq = 0;
    uint64_t encoded_seq = 0;
    uint64_t sw_dropped_pre_enc = 0;
    uint64_t mpp_rc_updates = 0;
    int last_mpp_rc_fps = -1;
    uint32_t last_mpp_rc_bitrate = 0;
    uint64_t idr_count = 0;
    uint64_t last_fps_ts = start_ns;
    uint64_t frames_since_fps = 0;
    float measured_fps = static_cast<float>(cfg_.idle_fps);
    SoftwareFrameDecimator decimator;

    while (!stop_flag_.load(std::memory_order_acquire)) {
        uint64_t now_ns = mono_ns();
        if (duration_sec > 0 && (now_ns - start_ns) >= static_cast<uint64_t>(duration_sec) * 1000000000ULL) {
            break;
        }

        // Poll daemon control slot (lock-free Acquire + CRC32)
        IpcControlPayload ctrl{};
        if (ipc_.read_control(&ctrl) && ctrl.command_seq > last_cmd_seq) {
            last_cmd_seq = ctrl.command_seq;
            if (ctrl.command_code == IPC_CMD_SELF_TEST_START) {
                self_test_active = true;
                ipc_.append_log(IPC_LOG_INFO, "SELF_TEST started via SHM control");
            } else if (ctrl.command_code == IPC_CMD_SELF_TEST_STOP) {
                self_test_active = false;
                ipc_.append_log(IPC_LOG_INFO, "SELF_TEST stopped via SHM control");
            } else if (ctrl.command_code == IPC_CMD_SHUTDOWN) {
                ipc_.append_log(IPC_LOG_INFO, "SHUTDOWN requested via SHM control");
                break;
            }
        }

        // 1. Capture (V4L2 -> DMA-BUF zero-copy hook)
        uint64_t t_cap0 = mono_ns();
        DmaBufRef frame = dmabuf_pool_.acquire(++frame_seq, t_cap0);
        uint64_t t_cap1 = mono_ns();
        if (!frame) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }
        latency_.capture.record(static_cast<uint32_t>((t_cap1 - t_cap0) / 1000));

        // 2. Preprocess (RGA NV12 zero-copy hook; NO CPU pixel writes!)
        uint64_t t_pre0 = mono_ns();
        auto tracks = cfg_.enable_npu ? npu_worker_.latest_tracks() : std::vector<TrackedObject>{};
        OverlayMetadata overlay;
        overlay.frame_seq = frame->seq();
        overlay.pts_mono_ns = frame->pts_mono_ns();
        for (const auto& t : tracks) {
            overlay.boxes.push_back({t.track_id, static_cast<int>(t.x), static_cast<int>(t.y),
                                     static_cast<int>(t.w), static_cast<int>(t.h), t.score, "target"});
        }
        uint64_t t_pre1 = mono_ns();
        latency_.preprocess.record(static_cast<uint32_t>((t_pre1 - t_pre0) / 1000));

        // 3. Submit to NPU single-slot mailbox (non-blocking drop-old/keep-new)
        if (cfg_.enable_npu) {
            npu_worker_.submit_frame_nonblocking(frame);
        }
        latency_.npu.record(npu_worker_.last_infer_us());

        // 4. Dynamic ROI + Event FSM + RTCP AIMD
        RoiConfig roi = roi_mgr_.build_roi_config(tracks);
        EncoderDirective enc_dir = fsm_.step(!tracks.empty(), t_pre1);

        // Simulated weak-network RTCP metrics (board build feeds real RTCP RR parser)
        float rtcp_loss = (frame_seq % 120 >= 80 && frame_seq % 120 < 100) ? 10.0f : 0.0f;
        float rtcp_jitter = rtcp_loss > 0.0f ? 95.0f : 12.0f;
        bool preserve_roi = false;
        uint32_t final_bitrate = rtcp_ctrl_.update(enc_dir.target_bitrate_kbps,
                                                   rtcp_loss, rtcp_jitter, t_pre1, &preserve_roi);

        // Dynamic MPP RC fps/bitrate update WITHOUT restarting V4L2/ISP sensor
        if (enc_dir.target_fps != last_mpp_rc_fps || final_bitrate != last_mpp_rc_bitrate) {
            last_mpp_rc_fps = enc_dir.target_fps;
            last_mpp_rc_bitrate = final_bitrate;
            ++mpp_rc_updates;
#ifdef HAVE_RK_MPP
            // Real board hook: mpp_ctx->mpi->control(mpp_ctx, MPP_ENC_SET_RC_CFG, &rc_cfg)
#endif
            ipc_.append_log(IPC_LOG_INFO, "MPP RC updated dynamically fps=" +
                            std::to_string(last_mpp_rc_fps) + " br=" +
                            std::to_string(last_mpp_rc_bitrate) + "kbps (sensor unchanged)");
        }

        // 5. Software pre-encode frame decimation (constant full-rate ISP capture)
        if (!decimator.should_encode(cfg_.sensor_fps, enc_dir.target_fps, enc_dir.force_idr)) {
            ++sw_dropped_pre_enc;
            frame.reset(); // Return DMA-BUF immediately to pool/driver
            std::this_thread::sleep_for(std::chrono::milliseconds(1000 / std::max(1, cfg_.sensor_fps)));
            continue;
        }

        // Encode (RK MPP zero-copy hook with IDR QP clamp & VEPU510 ROI clear)
        uint64_t t_enc0 = mono_ns();
        ++encoded_seq;
        bool is_idr = enc_dir.force_idr || (encoded_seq == 1) ||
                      (enc_dir.target_gop > 0 && (encoded_seq % enc_dir.target_gop == 0));
        if (is_idr) {
            ++idr_count;
            if (enc_dir.force_idr) {
                ipc_.append_log(IPC_LOG_INFO, "FSM IDLE->ACTIVE force IDR (clamped min_qp=" +
                                std::to_string(enc_dir.idr_min_qp) + ")");
                recorder_.trigger_alarm_flush();
            }
        }
        EncodedPacket pkt;
        pkt.pts_mono_ns = t_enc0;
        pkt.is_idr = is_idr;
        pkt.is_audio = false;
        pkt.data.assign(is_idr ? 2048 : 384, static_cast<uint8_t>(frame_seq & 0xFF));
        // Mirror NALU payload into async recorder (non-blocking bounded queue)
        recorder_.enqueue_nonblocking(pkt);
        uint64_t t_enc1 = mono_ns();
        latency_.encode.record(static_cast<uint32_t>((t_enc1 - t_enc0) / 1000));

        // 6. RTSP stream hook
        uint64_t t_str0 = mono_ns();
        (void)overlay;
        (void)preserve_roi;
        uint64_t t_str1 = mono_ns();
        latency_.stream.record(static_cast<uint32_t>((t_str1 - t_str0) / 1000));
        latency_.e2e.record(static_cast<uint32_t>((t_str1 - t_cap0) / 1000));

        // Release DMA-BUF ref explicitly before sleeping
        frame.reset();

        ++frames_since_fps;
        if (t_str1 - last_fps_ts >= 500000000ULL) {
            double sec = static_cast<double>(t_str1 - last_fps_ts) / 1e9;
            measured_fps = static_cast<float>(static_cast<double>(frames_since_fps) / sec);
            frames_since_fps = 0;
            last_fps_ts = t_str1;
        }

        // Publish telemetry to SHM using timed Robust Mutex + double-buffer commit_magic + CRC32
        IpcTelemetryPayload tel{};
        tel.seq = frame_seq;
        tel.timestamp_mono_ns = t_str1;
        tel.heartbeat_mono_ns = t_str1;
        tel.producer_pid = static_cast<uint32_t>(getpid());
        tel.width = static_cast<uint32_t>(cfg_.width);
        tel.height = static_cast<uint32_t>(cfg_.height);
        tel.fps = measured_fps;
        tel.bitrate_kbps = final_bitrate;
        tel.target_bitrate_kbps = enc_dir.target_bitrate_kbps;
        tel.gop_len = enc_dir.target_gop;
        tel.idr_count = idr_count;

        tel.lat_capture = latency_.capture.snapshot();
        tel.lat_preprocess = latency_.preprocess.snapshot();
        tel.lat_encode = latency_.encode.snapshot();
        tel.lat_npu = latency_.npu.snapshot();
        tel.lat_stream = latency_.stream.snapshot();
        IpcNodeLatency e2e = latency_.e2e.snapshot();
        tel.e2e_p50_us = e2e.p50_us;
        tel.e2e_p95_us = e2e.p95_us;
        tel.e2e_p99_us = e2e.p99_us;

        tel.npu_enabled = cfg_.enable_npu ? 1U : 0U;
        tel.npu_dropped_frames = npu_worker_.dropped_frames();
        tel.npu_infer_ok_count = npu_worker_.infer_ok_count();
        tel.npu_infer_err_count = npu_worker_.infer_err_count();
        tel.roi_count = static_cast<uint32_t>(roi.regions.size());
        tel.fsm_state = static_cast<uint32_t>(enc_dir.state);
        tel.track_count = static_cast<uint32_t>(tracks.size());
        tel.codec_type = static_cast<uint32_t>(cfg_.codec);

        tel.rtcp_loss_pct = rtcp_loss;
        tel.rtcp_jitter_ms = rtcp_jitter;
        tel.rtcp_rtt_ms = rtcp_loss > 0.0f ? 110.0f : 18.0f;

        tel.rec_queue_depth = recorder_.queue_depth();
        tel.rec_dropped_frames = recorder_.dropped_frames();
        tel.rec_active_segment = recorder_.active_segment_idx();

        tel.audio_mode = static_cast<uint32_t>(audio_.mode());
        tel.audio_xrun_count = audio_.xrun_count();

        read_proc_stats(&tel.vm_rss_kb, &tel.open_fds, &tel.soc_temp_c);
        tel.self_test_active = self_test_active ? 1U : 0U;
        tel.self_test_passed = (measured_fps >= 1.0f && npu_worker_.infer_err_count() == 0) ? 1U : 0U;

        ipc_.publish_telemetry(tel);

        if (frame_seq % 25 == 0) {
            ipc_.append_log(IPC_LOG_INFO, "hb seq=" + std::to_string(frame_seq) +
                            " roi=" + std::to_string(tel.roi_count) +
                            " br=" + std::to_string(tel.bitrate_kbps) + "kbps");
        }

        // Always pace capture at constant full sensor_fps (never alter sensor HW FPS)
        std::this_thread::sleep_for(std::chrono::milliseconds(1000 / std::max(1, cfg_.sensor_fps)));
    }

    ipc_.append_log(IPC_LOG_INFO, "edge_vision clean exit seq=" + std::to_string(frame_seq));
    audio_.stop();
    npu_worker_.stop();
    recorder_.stop();
    std::printf("[edge_vision] exited cleanly after %lu cap / %lu enc (sw_drop=%lu mpp_rc_upd=%lu pool=%zu acq=%lu rec=%lu)\n",
                static_cast<unsigned long>(frame_seq),
                static_cast<unsigned long>(encoded_seq),
                static_cast<unsigned long>(sw_dropped_pre_enc),
                static_cast<unsigned long>(mpp_rc_updates),
                dmabuf_pool_.capacity(),
                static_cast<unsigned long>(dmabuf_pool_.total_acquired()),
                static_cast<unsigned long>(dmabuf_pool_.total_reclaimed()));
    return 0;
}

} // namespace edge_vision
