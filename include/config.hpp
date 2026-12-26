#ifndef RK3576_EDGE_VISION_CONFIG_HPP_
#define RK3576_EDGE_VISION_CONFIG_HPP_

#include <cstdint>
#include <string>

namespace edge_vision {

enum class VideoCodec {
    H264 = 0,
    H265 = 1
};

enum class RecordFormat {
    MPEG_TS = 0,
    FMP4 = 1
};

struct EdgeVisionConfig {
    // Independent module switches for RK3576 baseline comparison
    bool enable_npu = true;
    bool enable_roi = true;
    bool enable_event_bitrate = true;
    bool enable_prerecord = true;
    bool enable_audio = true;

    // Video / encoder settings
    std::string video_device = "auto"; // "auto" (/dev/video-camera0 -> mock), "mock", or explicit /dev/video*
    VideoCodec codec = VideoCodec::H264;
    int width = 1920;
    int height = 1080;
    int v4l2_buffer_count = 8; // Enforced >= 6 frames in sanitize() & DmaBufPool
    int sensor_fps = 25;       // Constant full-rate ISP capture FPS (never changed dynamically)
    int idle_fps = 5;
    int active_fps = 25;
    uint32_t idle_bitrate_kbps = 800;
    uint32_t active_bitrate_kbps = 4000;
    uint32_t idle_gop = 50;
    uint32_t active_gop = 25;
    int idr_min_qp = 26;
    int idr_max_qp = 42;
    bool avbr_enable = false;          // Forced false on RK3576 VEPU510
    bool intra_refresh_enable = false; // Forced false on RK3576 VEPU510

    // Dual-core RKNN INT8 async pool settings (Step 2.1; override via --rknn-model or RKNN_MODEL_PATH)
    std::string rknn_model_path = "models/yolov8n.rknn";
    int rknn_num_cores = 2; // RK3576 has 2 NPU cores (Core 0 + Core 1)
    float rknn_conf_thresh = 0.25f;
    float rknn_nms_thresh = 0.45f;

    // Dynamic ROI & ByteTrack settings (Step 2.2)
    int roi_max_count = 8;
    float roi_iou_merge_thresh = 0.35f;
    int roi_qp_offset = -6;
    int roi_predict_frames = 2;
    int roi_min_update_interval_ms = 100;
    float roi_deadband_iou = 0.85f;
    int roi_deadband_shift_px = 16;
    int roi_stale_timeout_ms = 500;
    int tracker_track_buffer = 30;
    float tracker_track_thresh = 0.40f;
    float tracker_high_thresh = 0.50f;
    float tracker_match_thresh = 0.80f;

    // Event-driven FSM settings
    int fsm_confirm_frames = 3;
    int fsm_cooldown_sec = 10;

    // Power-loss safe async recorder settings (Step 2.3: FFmpeg libavformat + dual fsync)
    RecordFormat record_format = RecordFormat::FMP4;
    std::string record_dir = "./bench_logs/recordings";
    int record_pool_files = 8;
    int record_file_size_mb = 16;
    int record_fdatasync_sec = 2;
    size_t record_queue_capacity = 64;
    int prerecord_seconds = 5;
    int postrecord_seconds = 10;

    // Isolated ALSA USB audio settings (Step 4.1: dynamic match by name + XRUN/hotplug self-healing)
    std::string alsa_device = "auto";               // "auto" (match alsa_device_name), "name:<substr>", or explicit ALSA PCM
    std::string alsa_device_name = "KT USB Audio";  // Target USB soundcard name for dynamic match
    uint32_t audio_sample_rate = 16000;
    uint32_t audio_channels = 1;
    uint32_t audio_period_frames = 320;             // 20 ms @ 16 kHz
    uint32_t audio_buffer_frames = 1280;            // 80 ms (4 periods) @ 16 kHz
    uint32_t audio_reconnect_interval_ms = 250;     // Auto-reconnect poll interval after USB unplug

    // Clock Drift A/V sync settings (Step 4.2: audio-master clock + smooth resampling)
    bool av_sync_enable_compensation = true;
    float av_sync_max_comp_ppm = 2000.0f;
    float av_sync_deadband_ms = 2.0f;

    // Standalone audio UDP Jitter Buffer settings (Step 4.3)
    size_t audio_jb_min_depth_frames = 2;
    size_t audio_jb_initial_depth_frames = 3;
    size_t audio_jb_max_depth_frames = 12;
    size_t audio_jb_reorder_window_frames = 16;
    bool audio_jb_enable_plc = true;
    uint32_t audio_jb_max_plc_frames = 3;
    uint32_t audio_jb_fade_samples = 64;

    // Shared memory IPC settings
    std::string shm_name = "/rk3576_edge_ipc_v1";

    // Embedded ZLMediaKit RTSP streaming settings
    bool enable_rtsp = true;
    uint16_t rtsp_port = 8554;
    std::string rtsp_app = "live";
    std::string rtsp_stream = "cam0";

    // Optional debug/verification elementary stream dump path (--dump-stream)
    std::string dump_stream_path;
    // Optional deterministic alarm injection at N seconds after start (--trigger-alarm-sec)
    int trigger_alarm_sec = 0;
    // Optional A/V sync telemetry CSV output path (--av-sync-csv)
    std::string av_sync_csv_path;
    // Explicit opt-in A/B benchmark flag: force CPU mmap+memcpy into MPP buffer (default false = zero-copy EXT_DMA).
    bool bench_cpu_copy = false;

    static EdgeVisionConfig load_from_file(const std::string& path, bool* ok = nullptr);
    void sanitize();
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_CONFIG_HPP_
