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
    int duration_sec = 0;
    bool self_test = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--config" && i + 1 < argc) {
            config_path = argv[++i];
        } else if (arg == "--shm" && i + 1 < argc) {
            shm_override = argv[++i];
        } else if (arg == "--video-dev" && i + 1 < argc) {
            video_dev_override = argv[++i];
        } else if (arg == "--duration" && i + 1 < argc) {
            duration_sec = std::atoi(argv[++i]);
        } else if (arg == "--self-test") {
            self_test = true;
        } else if (arg == "--help" || arg == "-h") {
            std::printf("Usage: %s [--config path] [--shm name] [--video-dev path|auto|mock] [--duration sec] [--self-test]\n", argv[0]);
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

    edge_vision::EdgeVisionPipeline pipeline(cfg);
    g_pipeline = &pipeline;
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    return pipeline.run(duration_sec, self_test);
}
