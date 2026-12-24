#include "config.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <fstream>
#include <sstream>

namespace edge_vision {

namespace {

std::string trim(const std::string& s) {
    size_t b = 0;
    while (b < s.size() && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
    size_t e = s.size();
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
    return s.substr(b, e - b);
}

std::string lower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

bool parse_bool(const std::string& v, bool fallback) {
    std::string lv = lower(v);
    if (lv == "1" || lv == "true" || lv == "yes" || lv == "on") return true;
    if (lv == "0" || lv == "false" || lv == "no" || lv == "off") return false;
    return fallback;
}

} // namespace

void EdgeVisionConfig::sanitize() {
    if (width < 64) width = 64;
    if (height < 64) height = 64;
    if (v4l2_buffer_count < 6) {
        std::fprintf(stderr, "[config] WARN: clamping v4l2_buffer_count=%d to minimum 6\n", v4l2_buffer_count);
        v4l2_buffer_count = 6;
    }
    if (idle_fps < 1) idle_fps = 1;
    if (active_fps < idle_fps) active_fps = idle_fps;
    if (sensor_fps < active_fps) sensor_fps = active_fps;
    if (idle_bitrate_kbps < 100) idle_bitrate_kbps = 100;
    if (active_bitrate_kbps < idle_bitrate_kbps) active_bitrate_kbps = idle_bitrate_kbps;
    if (idr_min_qp < 10) idr_min_qp = 10;
    if (idr_max_qp > 51) idr_max_qp = 51;
    if (idr_max_qp < idr_min_qp) idr_max_qp = idr_min_qp;
    if (roi_max_count < 1) roi_max_count = 1;
    if (rknn_num_cores < 1) rknn_num_cores = 1;
    if (rknn_num_cores > 2) rknn_num_cores = 2;
    rknn_conf_thresh = std::clamp(rknn_conf_thresh, 0.01f, 0.99f);
    rknn_nms_thresh = std::clamp(rknn_nms_thresh, 0.05f, 0.95f);
    if (roi_max_count > 8) roi_max_count = 8;
    roi_iou_merge_thresh = std::clamp(roi_iou_merge_thresh, 0.05f, 0.95f);
    if (roi_predict_frames < 0) roi_predict_frames = 0;
    if (roi_predict_frames > 5) roi_predict_frames = 5;
    if (roi_min_update_interval_ms < 0) roi_min_update_interval_ms = 0;
    if (roi_min_update_interval_ms > 5000) roi_min_update_interval_ms = 5000;
    roi_deadband_iou = std::clamp(roi_deadband_iou, 0.0f, 1.0f);
    if (roi_deadband_shift_px < 0) roi_deadband_shift_px = 0;
    if (roi_deadband_shift_px > 512) roi_deadband_shift_px = 512;
    if (roi_stale_timeout_ms < 50) roi_stale_timeout_ms = 50;
    if (roi_stale_timeout_ms > 10000) roi_stale_timeout_ms = 10000;
    if (tracker_track_buffer < 1) tracker_track_buffer = 1;
    if (tracker_track_buffer > 300) tracker_track_buffer = 300;
    tracker_track_thresh = std::clamp(tracker_track_thresh, 0.01f, 0.99f);
    tracker_high_thresh = std::clamp(tracker_high_thresh, tracker_track_thresh, 0.99f);
    tracker_match_thresh = std::clamp(tracker_match_thresh, 0.10f, 0.99f);
    if (fsm_confirm_frames < 1) fsm_confirm_frames = 1;
    if (fsm_cooldown_sec < 1) fsm_cooldown_sec = 1;
    if (record_pool_files < 2) record_pool_files = 2;
    if (record_file_size_mb < 1) record_file_size_mb = 1;
    if (record_fdatasync_sec < 1) record_fdatasync_sec = 1;
    if (record_queue_capacity < 4) record_queue_capacity = 4;
    if (prerecord_seconds < 1) prerecord_seconds = 1;
    if (prerecord_seconds > 30) prerecord_seconds = 30;
    if (postrecord_seconds < 1) postrecord_seconds = 1;
    if (postrecord_seconds > 120) postrecord_seconds = 120;
    if (audio_sample_rate < 8000) audio_sample_rate = 8000;
    if (audio_channels < 1) audio_channels = 1;
    if (audio_period_frames < 64) audio_period_frames = 64;
    if (audio_buffer_frames < audio_period_frames * 2U) {
        audio_buffer_frames = audio_period_frames * 4U;
    }
    if (audio_reconnect_interval_ms < 20) audio_reconnect_interval_ms = 20;
    if (audio_reconnect_interval_ms > 10000) audio_reconnect_interval_ms = 10000;
    av_sync_max_comp_ppm = std::clamp(av_sync_max_comp_ppm, 100.0f, 5000.0f);
    av_sync_deadband_ms = std::clamp(av_sync_deadband_ms, 0.0f, 20.0f);
    if (audio_jb_min_depth_frames < 1U) audio_jb_min_depth_frames = 1U;
    if (audio_jb_max_depth_frames < audio_jb_min_depth_frames) {
        audio_jb_max_depth_frames = audio_jb_min_depth_frames;
    }
    if (audio_jb_initial_depth_frames < audio_jb_min_depth_frames) {
        audio_jb_initial_depth_frames = audio_jb_min_depth_frames;
    }
    if (audio_jb_initial_depth_frames > audio_jb_max_depth_frames) {
        audio_jb_initial_depth_frames = audio_jb_max_depth_frames;
    }
    if (audio_jb_reorder_window_frames < audio_jb_max_depth_frames + 2U) {
        audio_jb_reorder_window_frames = audio_jb_max_depth_frames + 2U;
    }
    if (audio_jb_max_plc_frames > 10U) audio_jb_max_plc_frames = 10U;
    if (audio_jb_fade_samples > audio_period_frames) {
        audio_jb_fade_samples = audio_period_frames;
    }

    // RK3576 VEPU510 hardware errata guardrails
    if (avbr_enable) {
        std::fprintf(stderr, "[config] WARN: disabling avbr_enable (known RK3576 VEPU510 issue)\n");
        avbr_enable = false;
    }
    if (intra_refresh_enable) {
        std::fprintf(stderr, "[config] WARN: disabling intra_refresh_enable (known RK3576 VEPU510 issue)\n");
        intra_refresh_enable = false;
    }
}

EdgeVisionConfig EdgeVisionConfig::load_from_file(const std::string& path, bool* ok) {
    EdgeVisionConfig cfg;
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        if (ok) *ok = false;
        return cfg;
    }

    std::string line;
    while (std::getline(ifs, line)) {
        std::string s = trim(line);
        if (s.empty() || s[0] == '#' || s[0] == ';' || s[0] == '[') continue;
        size_t eq = s.find('=');
        if (eq == std::string::npos) continue;
        std::string k = lower(trim(s.substr(0, eq)));
        std::string v = trim(s.substr(eq + 1));

        // Remove inline comment
        size_t hash = v.find('#');
        if (hash != std::string::npos) v = trim(v.substr(0, hash));

        if (k == "enable_npu") cfg.enable_npu = parse_bool(v, cfg.enable_npu);
        else if (k == "enable_roi") cfg.enable_roi = parse_bool(v, cfg.enable_roi);
        else if (k == "enable_event_bitrate") cfg.enable_event_bitrate = parse_bool(v, cfg.enable_event_bitrate);
        else if (k == "enable_prerecord") cfg.enable_prerecord = parse_bool(v, cfg.enable_prerecord);
        else if (k == "enable_audio") cfg.enable_audio = parse_bool(v, cfg.enable_audio);
        else if (k == "video_device") cfg.video_device = v;
        else if (k == "codec") cfg.codec = (lower(v) == "h265" || lower(v) == "hevc") ? VideoCodec::H265 : VideoCodec::H264;
        else if (k == "width") cfg.width = std::stoi(v);
        else if (k == "height") cfg.height = std::stoi(v);
        else if (k == "v4l2_buffer_count") cfg.v4l2_buffer_count = std::stoi(v);
        else if (k == "sensor_fps") cfg.sensor_fps = std::stoi(v);
        else if (k == "idle_fps") cfg.idle_fps = std::stoi(v);
        else if (k == "active_fps") cfg.active_fps = std::stoi(v);
        else if (k == "idle_bitrate_kbps") cfg.idle_bitrate_kbps = static_cast<uint32_t>(std::stoul(v));
        else if (k == "active_bitrate_kbps") cfg.active_bitrate_kbps = static_cast<uint32_t>(std::stoul(v));
        else if (k == "idle_gop") cfg.idle_gop = static_cast<uint32_t>(std::stoul(v));
        else if (k == "active_gop") cfg.active_gop = static_cast<uint32_t>(std::stoul(v));
        else if (k == "idr_min_qp") cfg.idr_min_qp = std::stoi(v);
        else if (k == "idr_max_qp") cfg.idr_max_qp = std::stoi(v);
        else if (k == "avbr_enable") cfg.avbr_enable = parse_bool(v, false);
        else if (k == "intra_refresh_enable") cfg.intra_refresh_enable = parse_bool(v, false);
        else if (k == "roi_max_count") cfg.roi_max_count = std::stoi(v);
        else if (k == "rknn_model_path") cfg.rknn_model_path = v;
        else if (k == "rknn_num_cores") cfg.rknn_num_cores = std::stoi(v);
        else if (k == "rknn_conf_thresh") cfg.rknn_conf_thresh = std::stof(v);
        else if (k == "rknn_nms_thresh") cfg.rknn_nms_thresh = std::stof(v);
        else if (k == "roi_iou_merge_thresh") cfg.roi_iou_merge_thresh = std::stof(v);
        else if (k == "roi_qp_offset") cfg.roi_qp_offset = std::stoi(v);
        else if (k == "roi_predict_frames") cfg.roi_predict_frames = std::stoi(v);
        else if (k == "roi_min_update_interval_ms") cfg.roi_min_update_interval_ms = std::stoi(v);
        else if (k == "roi_deadband_iou") cfg.roi_deadband_iou = std::stof(v);
        else if (k == "roi_deadband_shift_px") cfg.roi_deadband_shift_px = std::stoi(v);
        else if (k == "roi_stale_timeout_ms") cfg.roi_stale_timeout_ms = std::stoi(v);
        else if (k == "tracker_track_buffer") cfg.tracker_track_buffer = std::stoi(v);
        else if (k == "tracker_track_thresh") cfg.tracker_track_thresh = std::stof(v);
        else if (k == "tracker_high_thresh") cfg.tracker_high_thresh = std::stof(v);
        else if (k == "tracker_match_thresh") cfg.tracker_match_thresh = std::stof(v);
        else if (k == "fsm_confirm_frames") cfg.fsm_confirm_frames = std::stoi(v);
        else if (k == "fsm_cooldown_sec") cfg.fsm_cooldown_sec = std::stoi(v);
        else if (k == "record_format") cfg.record_format = (lower(v) == "ts" || lower(v) == "mpegts" || lower(v) == "mpeg-ts") ? RecordFormat::MPEG_TS : RecordFormat::FMP4;
        else if (k == "record_dir") cfg.record_dir = v;
        else if (k == "record_pool_files") cfg.record_pool_files = std::stoi(v);
        else if (k == "record_file_size_mb") cfg.record_file_size_mb = std::stoi(v);
        else if (k == "record_fdatasync_sec") cfg.record_fdatasync_sec = std::stoi(v);
        else if (k == "record_queue_capacity") cfg.record_queue_capacity = static_cast<size_t>(std::stoul(v));
        else if (k == "prerecord_seconds") cfg.prerecord_seconds = std::stoi(v);
        else if (k == "postrecord_seconds") cfg.postrecord_seconds = std::stoi(v);
        else if (k == "alsa_device") cfg.alsa_device = v;
        else if (k == "alsa_device_name") cfg.alsa_device_name = v;
        else if (k == "audio_sample_rate") cfg.audio_sample_rate = static_cast<uint32_t>(std::stoul(v));
        else if (k == "audio_channels") cfg.audio_channels = static_cast<uint32_t>(std::stoul(v));
        else if (k == "audio_period_frames") cfg.audio_period_frames = static_cast<uint32_t>(std::stoul(v));
        else if (k == "audio_buffer_frames") cfg.audio_buffer_frames = static_cast<uint32_t>(std::stoul(v));
        else if (k == "audio_reconnect_interval_ms") cfg.audio_reconnect_interval_ms = static_cast<uint32_t>(std::stoul(v));
        else if (k == "av_sync_enable_compensation") cfg.av_sync_enable_compensation = parse_bool(v, cfg.av_sync_enable_compensation);
        else if (k == "av_sync_max_comp_ppm") cfg.av_sync_max_comp_ppm = std::stof(v);
        else if (k == "av_sync_deadband_ms") cfg.av_sync_deadband_ms = std::stof(v);
        else if (k == "audio_jb_min_depth_frames") cfg.audio_jb_min_depth_frames = static_cast<size_t>(std::stoul(v));
        else if (k == "audio_jb_initial_depth_frames") cfg.audio_jb_initial_depth_frames = static_cast<size_t>(std::stoul(v));
        else if (k == "audio_jb_max_depth_frames") cfg.audio_jb_max_depth_frames = static_cast<size_t>(std::stoul(v));
        else if (k == "audio_jb_reorder_window_frames") cfg.audio_jb_reorder_window_frames = static_cast<size_t>(std::stoul(v));
        else if (k == "audio_jb_enable_plc") cfg.audio_jb_enable_plc = parse_bool(v, cfg.audio_jb_enable_plc);
        else if (k == "audio_jb_max_plc_frames") cfg.audio_jb_max_plc_frames = static_cast<uint32_t>(std::stoul(v));
        else if (k == "audio_jb_fade_samples") cfg.audio_jb_fade_samples = static_cast<uint32_t>(std::stoul(v));
        else if (k == "shm_name") cfg.shm_name = v;
        else if (k == "enable_rtsp") cfg.enable_rtsp = parse_bool(v, cfg.enable_rtsp);
        else if (k == "rtsp_port") cfg.rtsp_port = static_cast<uint16_t>(std::stoul(v));
        else if (k == "rtsp_app") cfg.rtsp_app = v;
        else if (k == "rtsp_stream") cfg.rtsp_stream = v;
    }

    cfg.sanitize();
    if (ok) *ok = true;
    return cfg;
}

} // namespace edge_vision
