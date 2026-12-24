#include "pipeline.hpp"

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <dirent.h>
#include <fstream>
#include <mutex>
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
      npu_worker_(NpuPoolConfig{
          cfg.enable_npu,
          cfg.rknn_num_cores,
          cfg.rknn_model_path,
          cfg.rknn_conf_thresh,
          cfg.rknn_nms_thresh
      }),
      byte_tracker_(ByteTrackConfig{
          cfg.active_fps,
          cfg.tracker_track_buffer,
          cfg.tracker_track_thresh,
          cfg.tracker_high_thresh,
          cfg.tracker_match_thresh
      }),
      roi_ctrl_(std::make_unique<RoiController>(cfg)),
      fsm_(cfg),
      recorder_(cfg, nullptr), // In-process async disk pre-record (no SHM prerecord_ring)
      audio_(cfg, nullptr, [this](const AudioFrame& af) {
          audio_frames_seen_.fetch_add(1, std::memory_order_relaxed);
          (void)af;
      }) {}

EdgeVisionPipeline::~EdgeVisionPipeline() {
    request_stop();
    audio_.stop();
    npu_worker_.stop();
    recorder_.stop();
    zlm_streamer_.stop();
    mpp_encoder_.close();
    v4l2_capture_.stop();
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

    use_v4l2_ = false;
    if (cfg_.video_device != "mock") {
        std::string dev = (cfg_.video_device == "auto") ? "/dev/video-camera0" : cfg_.video_device;
        std::string v4l2_err;
        if (cfg_.video_device == "auto") {
            if (::access(dev.c_str(), R_OK | W_OK) == 0) {
                if (v4l2_capture_.start(dev, cfg_.width, cfg_.height, cfg_.v4l2_buffer_count, &v4l2_err)) {
                    use_v4l2_ = true;
                } else {
                    std::fprintf(stderr, "[pipeline] WARN: V4L2 auto-open %s failed (%s); falling back to mock pool\n",
                                 dev.c_str(), v4l2_err.c_str());
                }
            }
        } else {
            if (v4l2_capture_.start(dev, cfg_.width, cfg_.height, cfg_.v4l2_buffer_count, &v4l2_err)) {
                use_v4l2_ = true;
            } else {
                std::fprintf(stderr, "[pipeline] FATAL: failed to start V4L2 device %s: %s\n",
                             dev.c_str(), v4l2_err.c_str());
                ipc_.append_log(IPC_LOG_ERROR, "V4L2 start failed: " + v4l2_err);
                return 3;
            }
        }
    }
    if (use_v4l2_) {
        cfg_.width = v4l2_capture_.actual_width();
        cfg_.height = v4l2_capture_.actual_height();
        roi_ctrl_ = std::make_unique<RoiController>(cfg_);
        ipc_.append_log(IPC_LOG_INFO, "V4L2 MPLANE DMA-BUF active: " + v4l2_capture_.device_path() +
                        " " + std::to_string(cfg_.width) + "x" + std::to_string(cfg_.height) +
                        " bufs=" + std::to_string(v4l2_capture_.buffer_count()));
    } else {
        roi_ctrl_ = std::make_unique<RoiController>(cfg_);
        ipc_.append_log(IPC_LOG_INFO, "capture source: mock DmaBufPool");
    }

    use_mpp_ = false;
    if (use_v4l2_) {
        std::string mpp_err;
        if (mpp_encoder_.init(cfg_, cfg_.width, cfg_.height,
                              v4l2_capture_.hor_stride(), v4l2_capture_.ver_stride(), &mpp_err)) {
            use_mpp_ = true;
            ipc_.append_log(IPC_LOG_INFO, std::string("RK MPP HW encoder active: ") +
                            (cfg_.codec == VideoCodec::H265 ? "H.265" : "H.264") +
                            " hdr=" + std::to_string(mpp_encoder_.codec_header().size()) + "B");
        } else {
            std::fprintf(stderr, "[pipeline] WARN: MPP HW encoder unavailable (%s); using stub packets\n",
                         mpp_err.c_str());
        }
    }

    std::string rga_ver;
    rga_ok_ = use_v4l2_ && !cfg_.enable_npu && RgaPreprocessor::is_available(&rga_ver);
    bool rga_dmabuf_ok = false;
    if (rga_ok_) {
        std::string rga_init_err;
        if (rga_.init_dmabuf_dst(640, 640, 3, &rga_init_err)) {
            rga_dmabuf_ok = true;
            ipc_.append_log(IPC_LOG_INFO, "RK RGA HW fd->fd DMA-BUF zero-copy active (640x640 RGB888)");
            std::fprintf(stderr, "[rga] initialized fd->fd zero-copy dst DMA-BUF fd=%d (640x640 RGB888)\n",
                         rga_.dst_dmabuf_fd());
        } else {
            std::fprintf(stderr, "[rga] WARN: DMA-BUF dst alloc failed (%s); falling back to CPU dst\n",
                         rga_init_err.c_str());
        }
    }

    use_zlm_ = false;
    if (cfg_.enable_rtsp && use_mpp_) {
        std::string zlm_err;
        if (zlm_streamer_.start(cfg_.rtsp_port, cfg_.rtsp_app, cfg_.rtsp_stream,
                                cfg_.codec, cfg_.width, cfg_.height,
                                static_cast<float>(cfg_.active_fps), cfg_.active_bitrate_kbps,
                                &zlm_err)) {
            use_zlm_ = true;
            ipc_.append_log(IPC_LOG_INFO, "ZLMediaKit RTSP active: " + zlm_streamer_.rtsp_url());
        } else {
            std::fprintf(stderr, "[pipeline] WARN: ZLMediaKit RTSP unavailable (%s)\n",
                         zlm_err.c_str());
        }
    }

    FILE* dump_fp = nullptr;
    if (!cfg_.dump_stream_path.empty()) {
        dump_fp = std::fopen(cfg_.dump_stream_path.c_str(), "wb");
        if (!dump_fp) {
            std::fprintf(stderr, "[pipeline] WARN: failed to open dump stream %s\n",
                         cfg_.dump_stream_path.c_str());
        }
    }
    std::vector<uint8_t> rga_rgb_buf;
    uint64_t rga_ok_frames = 0;
    uint64_t rga_err_frames = 0;

    // Dedicated V4L2 capture thread with 1-slot drop-old/keep-new backpressure mailbox.
    // Ensures downstream encode/stream hiccups never stall ISP VIDIOC_DQBUF.
    struct CaptureMailbox {
        std::mutex mtx;
        std::condition_variable cv;
        DmaBufRef slot;
        std::atomic<bool> stop{false};
        std::atomic<uint64_t> cap_seq{0};
        std::atomic<uint64_t> bp_drops{0};
    } cap_mb;
    std::thread cap_thread;
    if (use_v4l2_) {
        cap_thread = std::thread([&]() {
            while (!stop_flag_.load(std::memory_order_acquire) &&
                   !cap_mb.stop.load(std::memory_order_acquire)) {
                uint64_t seq = cap_mb.cap_seq.fetch_add(1, std::memory_order_relaxed) + 1;
                DmaBufRef f = v4l2_capture_.capture_frame(seq, 100);
                if (!f) {
                    cap_mb.cap_seq.fetch_sub(1, std::memory_order_relaxed);
                    continue;
                }
                DmaBufRef evicted;
                {
                    std::lock_guard<std::mutex> lk(cap_mb.mtx);
                    if (cap_mb.slot) {
                        evicted = std::move(cap_mb.slot);
                        cap_mb.bp_drops.fetch_add(1, std::memory_order_relaxed);
                    }
                    cap_mb.slot = std::move(f);
                }
                // Release evicted frame OUTSIDE mutex so VIDIOC_QBUF never stalls under lock.
                evicted.reset();
                cap_mb.cv.notify_one();
            }
        });
    }

    npu_worker_.start();
    recorder_.set_video_params(cfg_.codec, cfg_.width, cfg_.height,
                               use_mpp_ ? mpp_encoder_.codec_header() : std::vector<uint8_t>{});
    recorder_.start();
    audio_.start();

    const uint64_t start_ns = mono_ns();
    uint64_t last_cmd_seq = 0;
    bool self_test_active = force_self_test;
    uint64_t frame_seq = 0;
    uint64_t encoded_seq = 0;
    uint64_t sw_dropped_pre_enc = 0;
    uint64_t mpp_rc_updates = 0;
    int last_mpp_rc_fps = cfg_.enable_event_bitrate ? cfg_.idle_fps : cfg_.active_fps;
    uint32_t last_mpp_rc_bitrate = cfg_.enable_event_bitrate ? cfg_.idle_bitrate_kbps : cfg_.active_bitrate_kbps;
    uint64_t idr_count = 0;
    uint64_t alarm_event_id = 0;
    bool alarm_active_state = false;
    bool synthetic_alarm_fired = false;
    uint64_t last_det_recv_ns = 0;
    int last_det_src_w = cfg_.width;
    int last_det_src_h = cfg_.height;
    uint64_t last_cap_pts_ns = 0;
    uint64_t pts_regressions = 0;
    uint64_t max_pts_gap_ms = 0;
    uint64_t last_fps_ts = start_ns;
    uint64_t frames_since_fps = 0;
    uint64_t stream_frames_since_fps = 0;
    float measured_fps = static_cast<float>(cfg_.idle_fps);
    float measured_stream_fps = 0.0f; // Updated when ZLMediaKit push hook reports output frames
    SoftwareFrameDecimator decimator;

    while (!stop_flag_.load(std::memory_order_acquire)) {
        uint64_t now_ns = mono_ns();
        if (duration_sec > 0 && (now_ns - start_ns) >= static_cast<uint64_t>(duration_sec) * 1000000000ULL) {
            break;
        }

        // Poll daemon control_ring (lock-free seqlock + bounded retries + CRC32)
        IpcControlPayload ctrl{};
        if (ipc_.read_control(&ctrl) == 0 && ctrl.command_seq > last_cmd_seq) {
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

        // 1. Capture (V4L2 MPLANE decoupled thread -> DMA-BUF zero-copy, or mock pool on host)
        uint64_t t_cap0 = mono_ns();
        DmaBufRef frame;
        if (use_v4l2_) {
            std::unique_lock<std::mutex> lk(cap_mb.mtx);
            cap_mb.cv.wait_for(lk, std::chrono::milliseconds(100), [&]() {
                return static_cast<bool>(cap_mb.slot) ||
                       stop_flag_.load(std::memory_order_acquire);
            });
            if (cap_mb.slot) {
                frame = std::move(cap_mb.slot);
                frame_seq = frame->seq();
            }
        } else {
            frame = dmabuf_pool_.acquire(++frame_seq, t_cap0);
        }
        uint64_t t_cap1 = mono_ns();
        if (!frame) {
            if (!use_v4l2_) {
                --frame_seq;
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            continue;
        }
        latency_.capture.record(static_cast<uint32_t>((t_cap1 - t_cap0) / 1000));

        // Verify strict monotonic PTS progression
        uint64_t cur_pts = frame->pts_mono_ns();
        if (last_cap_pts_ns > 0 && cur_pts > 0) {
            if (cur_pts <= last_cap_pts_ns) {
                ++pts_regressions;
            } else {
                uint64_t gap_ms = (cur_pts - last_cap_pts_ns) / 1000000ULL;
                if (gap_ms > max_pts_gap_ms) max_pts_gap_ms = gap_ms;
            }
        }
        if (cur_pts > 0) last_cap_pts_ns = cur_pts;

        // 2. Preprocess (when NPU is enabled, each NPU worker core runs its own
        //    private RGA fd->fd conversion asynchronously off the main thread).
        uint64_t t_pre0 = mono_ns();
        if (rga_ok_ && !cfg_.enable_npu) {
            std::string rga_err;
            bool ok = rga_dmabuf_ok
                          ? rga_.nv12_dmabuf_to_rgb888_dmabuf(*frame, &rga_err)
                          : rga_.nv12_dmabuf_to_rgb888(*frame, 640, 640, &rga_rgb_buf, &rga_err);
            if (ok) {
                ++rga_ok_frames;
            } else {
                ++rga_err_frames;
                if (rga_err_frames == 1) {
                    std::fprintf(stderr, "[rga] WARN: %s\n", rga_err.c_str());
                }
            }
        }
        // Consume NPU latest_detection() monotonically by frame_seq via ByteTrack (lock-free).
        std::vector<TrackedObject> tracks;
        if (cfg_.enable_npu) {
            DetectionResult det = npu_worker_.latest_detection();
            bool consumed_new = false;
            tracks = byte_tracker_.update(det.frame_seq, det.pts_mono_ns, det.boxes, &consumed_new);
            if (consumed_new) {
                last_det_recv_ns = mono_ns();
                if (det.src_width > 0 && det.src_height > 0) {
                    last_det_src_w = det.src_width;
                    last_det_src_h = det.src_height;
                }
            }
        }
        OverlayMetadata overlay;
        overlay.frame_seq = frame->seq();
        overlay.pts_mono_ns = frame->pts_mono_ns();
        for (const auto& t : tracks) {
            overlay.boxes.push_back({t.track_id, static_cast<int>(t.x), static_cast<int>(t.y),
                                     static_cast<int>(t.w), static_cast<int>(t.h), t.score, "target"});
        }
        uint64_t t_pre1 = mono_ns();
        latency_.preprocess.record(static_cast<uint32_t>((t_pre1 - t_pre0) / 1000));

        // 3. Branch dispatch to dual-core NPU single-slot mailbox (strictly non-blocking)
        if (cfg_.enable_npu) {
            npu_worker_.try_push(frame);
        }

        // Optional deterministic alarm trigger for board/CI pre-record verification (--trigger-alarm-sec)
        bool synthetic_trigger_now = false;
        if (cfg_.trigger_alarm_sec > 0 && !synthetic_alarm_fired &&
            (t_pre1 - start_ns) >= static_cast<uint64_t>(cfg_.trigger_alarm_sec) * 1000000000ULL) {
            synthetic_alarm_fired = true;
            synthetic_trigger_now = true;
        }

        // 4. Event-driven bitrate FSM (no RTCP ABR) & lightweight alarm state hook
        EncoderDirective enc_dir = fsm_.step(!tracks.empty(), t_pre1);
        if (synthetic_trigger_now) {
            enc_dir.alarm_triggered = true;
        }
        if (alarm_active_state && enc_dir.state == IPC_FSM_IDLE) {
            alarm_active_state = false;
            if (alarm_event_cb_) {
                AlarmTriggerEvent clear_ev{};
                clear_ev.event_id = alarm_event_id;
                clear_ev.trigger_mono_ns = t_pre1;
                clear_ev.frame_seq = frame->seq();
                clear_ev.active = false;
                alarm_event_cb_(clear_ev);
            }
        }
        const uint32_t final_bitrate = enc_dir.target_bitrate_kbps;

        // Dynamic MPP RC fps/bitrate update WITHOUT restarting V4L2/ISP sensor
        if (enc_dir.target_fps != last_mpp_rc_fps || final_bitrate != last_mpp_rc_bitrate) {
            last_mpp_rc_fps = enc_dir.target_fps;
            last_mpp_rc_bitrate = final_bitrate;
            ++mpp_rc_updates;
            if (use_mpp_) {
                mpp_encoder_.update_rc(last_mpp_rc_fps, last_mpp_rc_bitrate,
                                       enc_dir.target_gop, enc_dir.idr_min_qp, enc_dir.idr_max_qp);
            }
            ipc_.append_log(IPC_LOG_INFO, "MPP RC updated dynamically fps=" +
                            std::to_string(last_mpp_rc_fps) + " br=" +
                            std::to_string(last_mpp_rc_bitrate) + "kbps (sensor unchanged)");
        }

        // 5. Software pre-encode frame decimation (constant full-rate ISP capture)
        if (!decimator.should_encode(cfg_.sensor_fps, enc_dir.target_fps, enc_dir.alarm_triggered)) {
            ++sw_dropped_pre_enc;
            frame.reset(); // Return DMA-BUF immediately to pool/driver
            if (!use_v4l2_) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1000 / std::max(1, cfg_.sensor_fps)));
            }
            continue;
        }

        // Encode (RK MPP zero-copy DMA-BUF encode with VEPU510 dynamic ROI & explicit clear)
        uint64_t t_enc0 = mono_ns();
        ++encoded_seq;
        bool force_idr = enc_dir.alarm_triggered || (encoded_seq == 1);
        bool is_idr = force_idr ||
                      (enc_dir.target_gop > 0 && (encoded_seq % enc_dir.target_gop == 0));

        EncodedPacket pkt;
        pkt.pts_mono_ns = frame->pts_mono_ns() > 0 ? frame->pts_mono_ns() : t_enc0;
        pkt.is_audio = false;

        // Dynamic ROI evaluation (mapping, clipping, deadband/interval throttling, stale/empty clear)
        auto apply_roi_fn = [&](const RoiConfig& r) -> bool {
            if (use_mpp_) {
                return mpp_encoder_.update_roi(r);
            }
            return true; // Host mock/stub encoder path
        };
        roi_ctrl_->evaluate_and_apply(
            tracks, last_det_src_w, last_det_src_h, t_enc0, last_det_recv_ns, apply_roi_fn);
        const RoiControllerStats rst = roi_ctrl_->stats();

        if (use_mpp_) {
            MppEncodedOutput mpp_out;
            std::string enc_err;
            if (mpp_encoder_.encode_dmabuf(*frame, force_idr, &mpp_out, &enc_err)) {
                pkt.data = std::move(mpp_out.data);
                is_idr = mpp_out.is_idr;
            } else {
                std::fprintf(stderr, "[mpp] WARN: encode_dmabuf failed: %s\n", enc_err.c_str());
            }
        } else {
            pkt.data.assign(is_idr ? 2048 : 384, static_cast<uint8_t>(frame_seq & 0xFF));
        }
        pkt.is_idr = is_idr;

        if (is_idr) {
            ++idr_count;
            if (enc_dir.alarm_triggered) {
                alarm_active_state = true;
                ipc_.append_log(IPC_LOG_INFO, "FSM IDLE->ACTIVE alarm triggered (min_qp=" +
                                std::to_string(enc_dir.idr_min_qp) + ")");

                IpcAlarmEvent ev{};
                ev.event_id = ++alarm_event_id;
                ev.trigger_mono_ns = t_enc0;
                ev.event_type = IPC_ALARM_ROI_INTRUSION;
                ev.record_state = cfg_.enable_prerecord ? IPC_ALARM_REC_WRITING : IPC_ALARM_REC_DROPPED;
                AlarmTriggerEvent hook_ev{};
                hook_ev.event_id = ev.event_id;
                hook_ev.trigger_mono_ns = t_enc0;
                hook_ev.frame_seq = frame->seq();
                hook_ev.active = true;
                if (!tracks.empty()) {
                    const auto& primary = tracks.front();
                    ev.track_id = static_cast<uint32_t>(primary.track_id);
                    ev.class_id = static_cast<uint32_t>(primary.class_id);
                    ev.confidence = primary.score;
                    ev.roi_box[0] = static_cast<int32_t>(primary.x);
                    ev.roi_box[1] = static_cast<int32_t>(primary.y);
                    ev.roi_box[2] = static_cast<int32_t>(primary.w);
                    ev.roi_box[3] = static_cast<int32_t>(primary.h);
                    hook_ev.track_id = primary.track_id;
                    hook_ev.class_id = primary.class_id;
                    hook_ev.score = primary.score;
                    hook_ev.bbox[0] = static_cast<int>(primary.x);
                    hook_ev.bbox[1] = static_cast<int>(primary.y);
                    hook_ev.bbox[2] = static_cast<int>(primary.w);
                    hook_ev.bbox[3] = static_cast<int>(primary.h);
                }
                // Step 2.3: AlarmTriggerEvent drives IDR-aligned pre-record + FFmpeg mux + dual fsync.
                recorder_.on_alarm_trigger(hook_ev.event_id, hook_ev.trigger_mono_ns);
                if (alarm_event_cb_) {
                    alarm_event_cb_(hook_ev);
                }
                const char* ext = (cfg_.record_format == RecordFormat::MPEG_TS) ? "ts" : "mp4";
                std::snprintf(ev.prerecord_file, sizeof(ev.prerecord_file),
                              "alarm_%04lu_%03u.%s",
                              static_cast<unsigned long>(ev.event_id),
                              recorder_.active_segment_idx(), ext);
                ipc_.publish_alarm(ev);
            }
        }
        if (dump_fp && !pkt.data.empty()) {
            std::fwrite(pkt.data.data(), 1, pkt.data.size(), dump_fp);
        }
        // Mirror NALU payload into in-process async recorder (non-blocking bounded queue)
        if (!pkt.data.empty()) {
            recorder_.enqueue_nonblocking(pkt);
        }
        uint64_t t_enc1 = mono_ns();
        latency_.encode.record(static_cast<uint32_t>((t_enc1 - t_enc0) / 1000));

        // 6. ZLMediaKit RTSP push (feeds real MPP Annex-B NALUs into libmk_api)
        uint64_t t_str0 = mono_ns();
        bool stream_pushed = false;
        if (use_zlm_ && !pkt.data.empty()) {
            stream_pushed = zlm_streamer_.push_annexb(pkt.data.data(), pkt.data.size(), pkt.pts_mono_ns);
        }
        (void)overlay;
        uint64_t t_str1 = mono_ns();
        latency_.stream.record(static_cast<uint32_t>((t_str1 - t_str0) / 1000));
        latency_.e2e.record(static_cast<uint32_t>((t_str1 - t_cap0) / 1000));

        // Release DMA-BUF ref explicitly before sleeping
        frame.reset();

        ++frames_since_fps;
        if (stream_pushed || !use_zlm_) {
            ++stream_frames_since_fps;
        }
        if (t_str1 - last_fps_ts >= 500000000ULL) {
            double sec = static_cast<double>(t_str1 - last_fps_ts) / 1e9;
            measured_fps = static_cast<float>(static_cast<double>(frames_since_fps) / sec);
            measured_stream_fps = static_cast<float>(static_cast<double>(stream_frames_since_fps) / sec);
            frames_since_fps = 0;
            stream_frames_since_fps = 0;
            last_fps_ts = t_str1;
        }

        // Publish telemetry to SHM using lock-free SPMC seqlock + CRC32
        IpcTelemetryPayload tel{};
        tel.seq = frame_seq;
        tel.timestamp_mono_ns = t_str1;
        tel.heartbeat_mono_ns = t_str1;
        tel.process_start_mono_ns = start_ns;
        tel.idr_count = idr_count;
        tel.producer_pid = static_cast<uint32_t>(getpid());
        tel.pipeline_ready = (encoded_seq >= 1) ? 1U : 0U;
        tel.width = static_cast<uint32_t>(cfg_.width);
        tel.height = static_cast<uint32_t>(cfg_.height);
        tel.fps = measured_fps;
        tel.stream_fps = measured_stream_fps;
        tel.bitrate_kbps = final_bitrate;
        tel.target_bitrate_kbps = enc_dir.target_bitrate_kbps;
        tel.gop_len = enc_dir.target_gop;

        tel.lat_capture = latency_.capture.snapshot();
        tel.lat_preprocess = latency_.preprocess.snapshot();
        tel.lat_encode = latency_.encode.snapshot();
        tel.lat_npu = npu_worker_.latency_snapshot();
        tel.lat_stream = latency_.stream.snapshot();
        IpcNodeLatency e2e = latency_.e2e.snapshot();
        tel.e2e_p50_us = e2e.p50_us;
        tel.e2e_p95_us = e2e.p95_us;
        tel.e2e_p99_us = e2e.p99_us;

        tel.npu_enabled = cfg_.enable_npu ? 1U : 0U;
        tel.npu_dropped_frames = npu_worker_.dropped_frames();
        tel.npu_infer_ok_count = npu_worker_.infer_ok_count();
        tel.npu_infer_err_count = npu_worker_.infer_err_count();
        tel.roi_count = rst.active_roi_count;
        tel.fsm_state = static_cast<uint32_t>(enc_dir.state);
        tel.track_count = rst.tracker_active_tracks;
        tel.codec_type = static_cast<uint32_t>(cfg_.codec);

        tel.rec_queue_depth = recorder_.queue_depth();
        tel.rec_dropped_frames = recorder_.dropped_frames();
        tel.rec_active_segment = recorder_.active_segment_idx();

        tel.audio_mode = static_cast<uint32_t>(audio_.mode());
        tel.audio_xrun_count = audio_.xrun_count();
        // TODO (Stage 4): wire real ALSA Clock Drift A/V sync & standalone UDP Jitter Buffer stats.
        tel.av_sync_offset_ms = 0.0f;
        tel.audio_udp_jitter_ms = 0.0f;
        tel.audio_udp_loss_pct = 0.0f;

        read_proc_stats(&tel.vm_rss_kb, &tel.open_fds, &tel.soc_temp_c);
        tel.self_test_active = self_test_active ? 1U : 0U;
        tel.self_test_passed = (measured_fps >= 1.0f && npu_worker_.infer_err_count() == 0) ? 1U : 0U;

        ipc_.publish_telemetry(tel);

        if (frame_seq % 25 == 0) {
            AudioStats ast_hb = audio_.stats();
            ipc_.append_log(IPC_LOG_INFO, "hb seq=" + std::to_string(frame_seq) +
                            " tracks=" + std::to_string(rst.tracker_active_tracks) +
                            " roi=" + std::to_string(tel.roi_count) +
                            " roi_upd=" + std::to_string(rst.roi_updates_total) +
                            " roi_thr=" + std::to_string(rst.roi_throttled_total) +
                            " br=" + std::to_string(tel.bitrate_kbps) + "kbps" +
                            " audio_mode=" + std::to_string(static_cast<int>(ast_hb.mode)) +
                            " xrun=" + std::to_string(ast_hb.xrun_cnt) +
                            " unplug=" + std::to_string(ast_hb.unplug_cnt) +
                            " reconn=" + std::to_string(ast_hb.reconnect_ok_cnt));
        }

        // In mock mode, pace capture at constant full sensor_fps; real V4L2 DQBUF is HW-paced.
        if (!use_v4l2_) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1000 / std::max(1, cfg_.sensor_fps)));
        }
    }

    ipc_.append_log(IPC_LOG_INFO, "edge_vision clean exit seq=" + std::to_string(frame_seq));
    cap_mb.stop.store(true, std::memory_order_release);
    cap_mb.cv.notify_all();
    if (cap_thread.joinable()) {
        cap_thread.join();
    }
    {
        std::lock_guard<std::mutex> lk(cap_mb.mtx);
        cap_mb.slot.reset();
    }
    AudioStats ast = audio_.stats();
    audio_.stop();
    NpuStats nst = npu_worker_.stats();
    npu_worker_.stop();
    recorder_.stop();
    const RecorderStats rec_st = recorder_.stats();
    if (dump_fp) {
        std::fflush(dump_fp);
        std::fclose(dump_fp);
        dump_fp = nullptr;
    }
    ZlmStreamerStats zst = zlm_streamer_.stats();
    zlm_streamer_.stop();
    MppEncoderStats mst = mpp_encoder_.stats();
    mpp_encoder_.close();
    rga_.release_dmabuf_dst();
    const RoiControllerStats final_rst = roi_ctrl_ ? roi_ctrl_->stats() : RoiControllerStats{};
    if (use_v4l2_) {
        V4L2CaptureStats vst = v4l2_capture_.stats();
        v4l2_capture_.stop();
        std::printf("[edge_vision] exited cleanly after %lu cap / %lu enc (bp_drop=%lu sw_drop=%lu pts_reg=%lu max_pts_gap_ms=%lu mpp_rc_upd=%lu v4l2_bufs=%u dqbuf=%lu qbuf=%lu qerr=%lu inflight=%u mpp=%s mpp_ok=%lu mpp_idr=%lu mpp_kb=%lu mpp_err=%lu rga_ok=%lu rga_err=%lu rga_zc=%d zlm_port=%u zlm_frm=%lu zlm_nalu=%lu rknn_hw=%d rknn_cores=%u rknn_in_fps=%.2f rknn_drop_cnt=%lu rknn_p99_ms=%.2f rknn_ok=%lu rknn_err=%lu rknn_c0=%lu rknn_c1=%lu tracker_active_tracks=%u roi_updates_total=%lu roi_throttled_total=%lu roi_apply_err_cnt=%lu rec_ffmpeg=%d rec_files=%lu rec_drop=%lu rec_fsync_file=%lu rec_fsync_dir=%lu rec_fsync_err=%lu rec_mux_err=%lu rec_write_ms=%u audio_hw=%d audio_mode=%d audio_dev=%s audio_pcm=%lu audio_sil=%lu audio_xrun=%lu audio_unplug=%lu audio_reconn=%lu audio_xrun_us=%lu audio_reconn_ms=%lu audio_pts_reg=%lu audio_max_gap_ms=%lu)\n",
                    static_cast<unsigned long>(cap_mb.cap_seq.load(std::memory_order_relaxed)),
                    static_cast<unsigned long>(encoded_seq),
                    static_cast<unsigned long>(cap_mb.bp_drops.load(std::memory_order_relaxed)),
                    static_cast<unsigned long>(sw_dropped_pre_enc),
                    static_cast<unsigned long>(pts_regressions),
                    static_cast<unsigned long>(max_pts_gap_ms),
                    static_cast<unsigned long>(mpp_rc_updates),
                    vst.buffer_count,
                    static_cast<unsigned long>(vst.dqbuf_ok),
                    static_cast<unsigned long>(vst.qbuf_ok),
                    static_cast<unsigned long>(vst.qbuf_err),
                    vst.in_flight,
                    use_mpp_ ? (cfg_.codec == VideoCodec::H265 ? "H265" : "H264") : "STUB",
                    static_cast<unsigned long>(mst.frames_encoded),
                    static_cast<unsigned long>(mst.idr_frames),
                    static_cast<unsigned long>(mst.bytes_out / 1024ULL),
                    static_cast<unsigned long>(mst.encode_errors),
                    static_cast<unsigned long>(rga_ok_frames),
                    static_cast<unsigned long>(rga_err_frames),
                    rga_dmabuf_ok ? 1 : 0,
                    zst.bound_port,
                    static_cast<unsigned long>(zst.frames_pushed),
                    static_cast<unsigned long>(zst.nalus_pushed),
                    nst.rknn_hw_active ? 1 : 0,
                    nst.active_cores,
                    nst.rknn_in_fps,
                    static_cast<unsigned long>(nst.rknn_drop_cnt),
                    nst.rknn_p99_ms,
                    static_cast<unsigned long>(nst.infer_ok_count),
                    static_cast<unsigned long>(nst.infer_err_count),
                    static_cast<unsigned long>(nst.core_infer_counts[0]),
                    static_cast<unsigned long>(nst.core_infer_counts[1]),
                    final_rst.tracker_active_tracks,
                    static_cast<unsigned long>(final_rst.roi_updates_total),
                    static_cast<unsigned long>(final_rst.roi_throttled_total),
                    static_cast<unsigned long>(final_rst.roi_apply_err_cnt),
                    rec_st.ffmpeg_active ? 1 : 0,
                    static_cast<unsigned long>(rec_st.files_committed),
                    static_cast<unsigned long>(rec_st.dropped_frames),
                    static_cast<unsigned long>(rec_st.file_fsync_count),
                    static_cast<unsigned long>(rec_st.dir_fsync_count),
                    static_cast<unsigned long>(rec_st.fsync_err_cnt),
                    static_cast<unsigned long>(rec_st.mux_err_cnt),
                    rec_st.max_write_ms,
                    ast.alsa_hw_active ? 1 : 0,
                    static_cast<int>(ast.mode),
                    ast.resolved_device.empty() ? "none" : ast.resolved_device.c_str(),
                    static_cast<unsigned long>(ast.pcm_frames),
                    static_cast<unsigned long>(ast.silence_frames),
                    static_cast<unsigned long>(ast.xrun_cnt),
                    static_cast<unsigned long>(ast.unplug_cnt),
                    static_cast<unsigned long>(ast.reconnect_ok_cnt),
                    static_cast<unsigned long>(ast.max_xrun_recover_us),
                    static_cast<unsigned long>(ast.max_reconnect_ms),
                    static_cast<unsigned long>(ast.pts_regressions),
                    static_cast<unsigned long>(ast.max_pts_gap_ms));
    } else {
        std::printf("[edge_vision] exited cleanly after %lu cap / %lu enc (sw_drop=%lu mpp_rc_upd=%lu pool=%zu acq=%lu rec=%lu rknn_in_fps=%.2f rknn_drop_cnt=%lu rknn_p99_ms=%.2f rknn_ok=%lu tracker_active_tracks=%u roi_updates_total=%lu roi_throttled_total=%lu roi_apply_err_cnt=%lu rec_ffmpeg=%d rec_files=%lu rec_drop=%lu rec_fsync_file=%lu rec_fsync_dir=%lu rec_fsync_err=%lu rec_write_ms=%u audio_hw=%d audio_mode=%d audio_dev=%s audio_pcm=%lu audio_sil=%lu audio_xrun=%lu audio_unplug=%lu audio_reconn=%lu audio_pts_reg=%lu)\n",
                    static_cast<unsigned long>(frame_seq),
                    static_cast<unsigned long>(encoded_seq),
                    static_cast<unsigned long>(sw_dropped_pre_enc),
                    static_cast<unsigned long>(mpp_rc_updates),
                    dmabuf_pool_.capacity(),
                    static_cast<unsigned long>(dmabuf_pool_.total_acquired()),
                    static_cast<unsigned long>(dmabuf_pool_.total_reclaimed()),
                    nst.rknn_in_fps,
                    static_cast<unsigned long>(nst.rknn_drop_cnt),
                    nst.rknn_p99_ms,
                    static_cast<unsigned long>(nst.infer_ok_count),
                    final_rst.tracker_active_tracks,
                    static_cast<unsigned long>(final_rst.roi_updates_total),
                    static_cast<unsigned long>(final_rst.roi_throttled_total),
                    static_cast<unsigned long>(final_rst.roi_apply_err_cnt),
                    rec_st.ffmpeg_active ? 1 : 0,
                    static_cast<unsigned long>(rec_st.files_committed),
                    static_cast<unsigned long>(rec_st.dropped_frames),
                    static_cast<unsigned long>(rec_st.file_fsync_count),
                    static_cast<unsigned long>(rec_st.dir_fsync_count),
                    static_cast<unsigned long>(rec_st.fsync_err_cnt),
                    rec_st.max_write_ms,
                    ast.alsa_hw_active ? 1 : 0,
                    static_cast<int>(ast.mode),
                    ast.resolved_device.empty() ? "none" : ast.resolved_device.c_str(),
                    static_cast<unsigned long>(ast.pcm_frames),
                    static_cast<unsigned long>(ast.silence_frames),
                    static_cast<unsigned long>(ast.xrun_cnt),
                    static_cast<unsigned long>(ast.unplug_cnt),
                    static_cast<unsigned long>(ast.reconnect_ok_cnt),
                    static_cast<unsigned long>(ast.pts_regressions));
    }
    return 0;
}

} // namespace edge_vision
