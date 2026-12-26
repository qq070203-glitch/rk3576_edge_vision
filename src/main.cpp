#include "config.hpp"
#include "pipeline.hpp"

#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace {
edge_vision::EdgeVisionPipeline* g_pipeline = nullptr;

void handle_signal(int) {
    if (g_pipeline) g_pipeline->request_stop();
}
} // namespace

int main(int argc, char** argv) {
    std::string config_path = "config/edge_vision.conf";
    std::string shm_override;
    std::string video_dev_override;
    std::string codec_override;
    std::string dump_stream_path;
    std::string rknn_model_override;
    std::string record_dir_override;
    std::string record_format_override;
    std::string alsa_device_override;
    std::string alsa_name_override;
    std::string av_sync_csv_override;
    int npu_enable_override = -1;
    int roi_enable_override = -1;
    int prerecord_enable_override = -1;
    int audio_enable_override = -1;
    int trigger_alarm_sec = 0;
    int rtsp_port_override = -1;
    int duration_sec = 0;
    bool self_test = false;
    bool bench_cpu_copy = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--config" && i + 1 < argc) {
            config_path = argv[++i];
        } else if (arg == "--shm" && i + 1 < argc) {
            shm_override = argv[++i];
        } else if (arg == "--video-dev" && i + 1 < argc) {
            video_dev_override = argv[++i];
        } else if (arg == "--codec" && i + 1 < argc) {
            codec_override = argv[++i];
        } else if (arg == "--dump-stream" && i + 1 < argc) {
            dump_stream_path = argv[++i];
        } else if (arg == "--rknn-model" && i + 1 < argc) {
            rknn_model_override = argv[++i];
        } else if (arg == "--enable-npu") {
            npu_enable_override = 1;
        } else if (arg == "--disable-npu") {
            npu_enable_override = 0;
        } else if (arg == "--enable-roi") {
            roi_enable_override = 1;
        } else if (arg == "--disable-roi") {
            roi_enable_override = 0;
        } else if (arg == "--enable-prerecord") {
            prerecord_enable_override = 1;
        } else if (arg == "--disable-prerecord") {
            prerecord_enable_override = 0;
        } else if (arg == "--enable-audio") {
            audio_enable_override = 1;
        } else if (arg == "--disable-audio") {
            audio_enable_override = 0;
        } else if (arg == "--alsa-device" && i + 1 < argc) {
            alsa_device_override = argv[++i];
        } else if (arg == "--alsa-name" && i + 1 < argc) {
            alsa_name_override = argv[++i];
        } else if (arg == "--record-dir" && i + 1 < argc) {
            record_dir_override = argv[++i];
        } else if (arg == "--record-format" && i + 1 < argc) {
            record_format_override = argv[++i];
        } else if (arg == "--trigger-alarm-sec" && i + 1 < argc) {
            trigger_alarm_sec = std::atoi(argv[++i]);
        } else if (arg == "--av-sync-csv" && i + 1 < argc) {
            av_sync_csv_override = argv[++i];
        } else if (arg == "--rtsp-port" && i + 1 < argc) {
            rtsp_port_override = std::atoi(argv[++i]);
        } else if (arg == "--duration" && i + 1 < argc) {
            duration_sec = std::atoi(argv[++i]);
        } else if (arg == "--self-test") {
            self_test = true;
        } else if (arg == "--bench-cpu-copy") {
            bench_cpu_copy = true;
        } else if (arg == "--help" || arg == "-h") {
            std::printf("Usage: %s [--config path] [--shm name] [--video-dev path|auto|mock] [--codec h264|h265] [--dump-stream path] [--rknn-model path] [--enable-npu|--disable-npu] [--enable-roi|--disable-roi] [--enable-prerecord|--disable-prerecord] [--record-dir dir] [--record-format fmp4|ts] [--trigger-alarm-sec sec] [--rtsp-port port] [--duration sec] [--self-test]\n", argv[0]);
            return 0;
        }
    }

    bool ok = false;
    edge_vision::EdgeVisionConfig cfg = edge_vision::EdgeVisionConfig::load_from_file(config_path, &ok);
    if (!ok) {
        std::fprintf(stderr, "[main] WARN: config '%s' not found; using built-in defaults\n",
                     config_path.c_str());
    }
    if (!shm_override.empty()) {
        cfg.shm_name = shm_override;
    }
    if (!video_dev_override.empty()) {
        cfg.video_device = video_dev_override;
    }
    if (!codec_override.empty()) {
        cfg.codec = (codec_override == "h265" || codec_override == "hevc")
                        ? edge_vision::VideoCodec::H265
                        : edge_vision::VideoCodec::H264;
    }
    if (!dump_stream_path.empty()) {
        cfg.dump_stream_path = dump_stream_path;
    }
    if (!rknn_model_override.empty()) {
        cfg.rknn_model_path = rknn_model_override;
    } else if (const char* env_model = std::getenv("RKNN_MODEL_PATH"); env_model && env_model[0] != '\0') {
        cfg.rknn_model_path = env_model;
    }
    if (npu_enable_override == 1) {
        cfg.enable_npu = true;
    } else if (npu_enable_override == 0) {
        cfg.enable_npu = false;
    }
    if (roi_enable_override == 1) {
        cfg.enable_roi = true;
    } else if (roi_enable_override == 0) {
        cfg.enable_roi = false;
    }
    if (prerecord_enable_override == 1) {
        cfg.enable_prerecord = true;
    } else if (prerecord_enable_override == 0) {
        cfg.enable_prerecord = false;
    }
    if (audio_enable_override == 1) {
        cfg.enable_audio = true;
    } else if (audio_enable_override == 0) {
        cfg.enable_audio = false;
    }
    if (!alsa_device_override.empty()) {
        cfg.alsa_device = alsa_device_override;
    }
    if (!alsa_name_override.empty()) {
        cfg.alsa_device_name = alsa_name_override;
    }
    if (!record_dir_override.empty()) {
        cfg.record_dir = record_dir_override;
    }
    if (!record_format_override.empty()) {
        cfg.record_format = (record_format_override == "ts" || record_format_override == "mpegts")
                                ? edge_vision::RecordFormat::MPEG_TS
                                : edge_vision::RecordFormat::FMP4;
    }
    if (trigger_alarm_sec > 0) {
        cfg.trigger_alarm_sec = trigger_alarm_sec;
    }
    if (!av_sync_csv_override.empty()) {
        cfg.av_sync_csv_path = av_sync_csv_override;
    }
    if (rtsp_port_override == 0) {
        cfg.enable_rtsp = false;
    } else if (rtsp_port_override > 0 && rtsp_port_override <= 65535) {
        cfg.enable_rtsp = true;
        cfg.rtsp_port = static_cast<uint16_t>(rtsp_port_override);
    }

    if (bench_cpu_copy) {
        cfg.bench_cpu_copy = true;
        std::fprintf(stderr, "[bench] WARNING: --bench-cpu-copy enabled (CPU mmap+memcpy into MPP buffer for A/B comparison ONLY)\n");
    }

    edge_vision::EdgeVisionPipeline pipeline(cfg);
    g_pipeline = &pipeline;
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    return pipeline.run(duration_sec, self_test);
}
