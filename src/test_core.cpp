#include "async_recorder.hpp"
#include "audio_capture.hpp"
#include "audio_jitter_buffer.hpp"
#include "av_sync.hpp"
#include "config.hpp"
#include "dmabuf_frame.hpp"
#include "ipc_client.hpp"
#include "npu_worker.hpp"
#include "roi_fsm.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <limits>
#include <sys/mman.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

using namespace edge_vision;

#define CHECK(expr)                                                                         \
    do {                                                                                    \
        if (!(expr)) {                                                                      \
            std::fprintf(stderr, "CHECK failed at %s:%d: %s\n", __FILE__, __LINE__, #expr); \
            std::abort();                                                                   \
        }                                                                                   \
    } while (0)

namespace {

class MockAudioBackend final : public AudioBackend {
public:
    bool is_real_hardware() const override { return false; }
    std::string backend_name() const override { return "mock"; }

    std::vector<AudioDeviceInfo> enumerate_capture_devices() override {
        std::lock_guard<std::mutex> lk(mu_);
        return devices_;
    }

    int open(const std::string& dev, const AudioHwParams& req,
             AudioHwParams* actual_out) override {
        std::lock_guard<std::mutex> lk(mu_);
        if (fail_open_) return -ENODEV;
        opened_devices_.push_back(dev);
        open_calls_.fetch_add(1, std::memory_order_relaxed);
        if (actual_out) *actual_out = req;
        closed_.store(false, std::memory_order_relaxed);
        return 0;
    }

    int read_frames(int16_t* dst, uint32_t frames) override {
        int step = step_.fetch_add(1, std::memory_order_relaxed);
        if (step == 0 || step == 2) return -EPIPE; // inject XRUN
        if (step == 3) return -ESTRPIPE;           // inject suspend
        if (step == 5) {
            // Simulate USB unplug: remove card from enumeration until test replugs it
            set_devices({});
            return -ENODEV;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        std::memset(dst, 0x11, frames * sizeof(int16_t));
        return static_cast<int>(frames);
    }

    int prepare() override { prepare_calls_.fetch_add(1, std::memory_order_relaxed); return 0; }
    int resume() override { resume_calls_.fetch_add(1, std::memory_order_relaxed); return 0; }
    void close() override { closed_.store(true, std::memory_order_relaxed); }

    void set_devices(std::vector<AudioDeviceInfo> devs) {
        std::lock_guard<std::mutex> lk(mu_);
        devices_ = std::move(devs);
    }
    void set_fail_open(bool v) {
        std::lock_guard<std::mutex> lk(mu_);
        fail_open_ = v;
    }
    std::vector<std::string> opened_devices() const {
        std::lock_guard<std::mutex> lk(mu_);
        return opened_devices_;
    }
    int open_calls() const { return open_calls_.load(std::memory_order_relaxed); }
    int prepare_calls() const { return prepare_calls_.load(std::memory_order_relaxed); }
    int resume_calls() const { return resume_calls_.load(std::memory_order_relaxed); }
    bool closed() const { return closed_.load(std::memory_order_relaxed); }

private:
    mutable std::mutex mu_;
    std::vector<AudioDeviceInfo> devices_;
    std::vector<std::string> opened_devices_;
    bool fail_open_ = false;
    std::atomic<int> step_{0};
    std::atomic<int> open_calls_{0};
    std::atomic<int> prepare_calls_{0};
    std::atomic<int> resume_calls_{0};
    std::atomic<bool> closed_{false};
};

void test_config_switches() {
    bool ok = false;
    auto cfg = EdgeVisionConfig::load_from_file("config/edge_vision.conf", &ok);
    CHECK(ok);
    CHECK(cfg.enable_npu && cfg.enable_roi && cfg.enable_event_bitrate);
    CHECK(cfg.enable_prerecord && cfg.enable_audio);
    CHECK(!cfg.avbr_enable && !cfg.intra_refresh_enable);
    CHECK(cfg.roi_max_count == 8);
    CHECK(cfg.v4l2_buffer_count >= 6);
    CHECK(cfg.sensor_fps >= cfg.active_fps);
    CHECK(cfg.record_format == RecordFormat::FMP4);
    std::printf("[PASS] config switches & RK3576 errata guardrails\n");
}

void test_dmabuf_refcount_and_no_cpu_write() {
    // Requesting 4 must be clamped to >= 6 frames for V4L2/ISP stability
    DmaBufPool pool(4, 1920, 1080);
    CHECK(pool.capacity() == 6);
    CHECK(pool.free_count() == 6);
    {
        auto f1 = pool.acquire(1, 100);
        CHECK(f1);
        CHECK(!f1->is_cpu_pixel_write_allowed());
        CHECK(f1->ref_count() == 1);
        CHECK(pool.free_count() == 5);
        {
            DmaBufRef f1_copy = f1;
            CHECK(f1->ref_count() == 2);
        }
        CHECK(f1->ref_count() == 1);
    }
    CHECK(pool.free_count() == 6);
    CHECK(pool.total_acquired() == 1 && pool.total_reclaimed() == 1);
    std::printf("[PASS] DMA-BUF pool>=6, atomic refcount & read-only pixel policy\n");
}

void test_npu_mailbox_drop_old_keep_new() {
    DmaBufPool pool(6, 640, 640);
    LatestFrameMailbox mb;
    mb.submit_nonblocking(pool.acquire(1, 10));
    mb.submit_nonblocking(pool.acquire(2, 20));
    mb.submit_nonblocking(pool.acquire(3, 30));
    CHECK(mb.dropped_frames() == 2);
    // Evicted frames 1 & 2 must ALREADY be returned to pool immediately inside lock
    CHECK(pool.free_count() == 5);
    auto taken = mb.try_take();
    CHECK(taken && taken->seq() == 3);
    taken.reset();
    CHECK(pool.free_count() == 6);
    std::printf("[PASS] NPU single-slot drop-old/keep-new mailbox (unlock-before-release)\n");
}

void test_dual_core_npu_pool_slow_consumer_and_stats() {
    DmaBufPool pool(8, 1920, 1080);

    // Simulate slow dual-core NPU (~30 ms per inference) vs fast producer (200 FPS, 5 ms/frame).
    NpuWorker pool_worker(
        /*enabled=*/true,
        [](const DmaBufFrame& f) -> std::vector<DetectionBox> {
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            DetectionBox b;
            b.x = 100.0f;
            b.y = 120.0f;
            b.w = 80.0f;
            b.h = 160.0f;
            b.score = 0.91f;
            b.class_id = static_cast<int>(f.seq() % 5);
            return {b};
        },
        /*num_cores=*/2);

    pool_worker.start();

    int64_t max_push_us = 0;
    for (uint64_t seq = 1; seq <= 60; ++seq) {
        auto frame = pool.acquire(seq, seq * 5000000ULL);
        CHECK(frame);
        auto t0 = std::chrono::steady_clock::now();
        bool pushed = pool_worker.try_push(std::move(frame));
        auto t1 = std::chrono::steady_clock::now();
        CHECK(pushed);
        int64_t push_us = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();
        if (push_us > max_push_us) max_push_us = push_us;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    // Wait briefly so in-flight inferences complete before snapshotting stats
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    NpuStats st = pool_worker.stats();
    DetectionResult det = pool_worker.latest_detection();
    pool_worker.stop();

    // 1. Producer try_push must NEVER block waiting on 30 ms NPU inference
    CHECK(max_push_us < 10000);
    // 2. Single-slot overwrite dropped stale frames under slow consumer
    CHECK(st.submitted_frames == 60);
    CHECK(st.rknn_drop_cnt > 0);
    CHECK(st.infer_ok_count > 0);
    CHECK(st.infer_err_count == 0);
    // 3. Both NPU worker cores participated
    CHECK(st.active_cores == 2);
    CHECK(st.core_infer_counts[0] > 0 && st.core_infer_counts[1] > 0);
    // 4. Observable CLOCK_MONOTONIC metrics populated
    CHECK(st.rknn_p99_ms >= 20.0f);
    CHECK(st.rknn_in_fps > 0.0f);
    // 5. Standardized DetectionResult populated for Step 2.2 ByteTrack
    CHECK(det.frame_seq > 0 && det.pts_mono_ns == det.frame_seq * 5000000ULL);
    CHECK(det.src_width == 1920 && det.src_height == 1080);
    CHECK(det.core_id == 0 || det.core_id == 1);
    CHECK(det.boxes.size() == 1);
    // 6. Zero DMA-BUF / refcount leak after stop()
    CHECK(pool.free_count() == pool.capacity());
    CHECK(pool.total_acquired() == pool.total_reclaimed());
    CHECK(pool.acquire_exhausted_count() == 0);

    std::printf("[PASS] Dual-core NPU pool slow-consumer drop-old/keep-new, stats & zero-leak "
                "(max_push_us=%ld ok=%lu drop=%lu c0=%lu c1=%lu fps=%.1f p99=%.1fms)\n",
                static_cast<long>(max_push_us),
                static_cast<unsigned long>(st.infer_ok_count),
                static_cast<unsigned long>(st.rknn_drop_cnt),
                static_cast<unsigned long>(st.core_infer_counts[0]),
                static_cast<unsigned long>(st.core_infer_counts[1]),
                st.rknn_in_fps,
                st.rknn_p99_ms);
}

void test_roi_merge_cap_align_and_clear() {
    EdgeVisionConfig cfg;
    cfg.enable_roi = true;
    cfg.codec = VideoCodec::H264;
    cfg.width = 1920;
    cfg.height = 1080;
    cfg.roi_max_count = 8;
    cfg.roi_iou_merge_thresh = 0.35f;
    cfg.roi_predict_frames = 0;
    RoiManager h264_mgr(cfg);

    // Empty tracks -> explicit VEPU510 clear
    auto empty_roi = h264_mgr.build_roi_config({});
    CHECK(empty_roi.explicit_clear && empty_roi.regions.empty());

    // 12 non-overlapping tracks + 1 overlapping track -> merged & capped at Top-8, 16x16 aligned
    std::vector<TrackedObject> tracks;
    for (int i = 0; i < 12; ++i) {
        TrackedObject t;
        t.track_id = i + 1;
        t.x = static_cast<float>((i % 4) * 400 + 13);
        t.y = static_cast<float>((i / 4) * 300 + 7);
        t.w = 105.0f;
        t.h = 105.0f;
        t.score = 0.9f - static_cast<float>(i) * 0.02f;
        tracks.push_back(t);
    }
    TrackedObject dup = tracks[0];
    dup.x += 5.0f;
    dup.score = 0.85f;
    tracks.push_back(dup);

    auto r264 = h264_mgr.build_roi_config(tracks);
    CHECK(!r264.explicit_clear);
    CHECK(r264.alignment == 16);
    CHECK(r264.regions.size() == 8);
    for (const auto& r : r264.regions) {
        CHECK(r.x % 16 == 0 && r.y % 16 == 0 && r.w % 16 == 0 && r.h % 16 == 0);
        CHECK(r.x + r.w <= 1920 && r.y + r.h <= 1080);
    }

    // H.265 64x64 CTU alignment check
    cfg.codec = VideoCodec::H265;
    RoiManager h265_mgr(cfg);
    auto r265 = h265_mgr.build_roi_config(tracks);
    CHECK(r265.alignment == 64);
    CHECK(r265.regions.size() == 8);
    for (const auto& r : r265.regions) {
        CHECK(r.x % 64 == 0 && r.y % 64 == 0 && r.w % 64 == 0 && r.h % 64 == 0);
    }
    std::printf("[PASS] ROI IoU merge, Top-8 cap, H.264/16 & H.265/64 align, VEPU510 clear\n");
}

void test_fsm_event_bitrate_and_decimator() {
    EdgeVisionConfig cfg;
    cfg.enable_event_bitrate = true;
    cfg.fsm_confirm_frames = 3;
    cfg.fsm_cooldown_sec = 2;
    cfg.idr_min_qp = 28;
    cfg.idr_max_qp = 40;
    EventBitrateFsm fsm(cfg);

    auto d1 = fsm.step(true, 1000000000ULL);
    CHECK(d1.state == IPC_FSM_IDLE && !d1.alarm_triggered);
    auto d2 = fsm.step(true, 1040000000ULL);
    CHECK(d2.state == IPC_FSM_IDLE && !d2.alarm_triggered);
    auto d3 = fsm.step(true, 1080000000ULL);
    CHECK(d3.state == IPC_FSM_ACTIVE && d3.alarm_triggered && d3.idr_min_qp == 28);

    // Cooldown transition
    auto d4 = fsm.step(false, 1120000000ULL);
    CHECK(d4.state == IPC_FSM_COOLDOWN);
    auto d5 = fsm.step(false, 3500000000ULL);
    CHECK(d5.state == IPC_FSM_IDLE);

    // Software pre-encode decimator: 25 -> 5 FPS encodes 5 of 25 frames; alarm_triggered bypasses
    SoftwareFrameDecimator dec;
    int encoded = 0;
    for (int i = 0; i < 25; ++i) {
        if (dec.should_encode(25, 5, false)) ++encoded;
    }
    CHECK(encoded == 5);
    CHECK(dec.should_encode(25, 5, true));
    std::printf("[PASS] Event FSM debounce/alarm trigger & SW decimator\n");
}

void test_async_recorder_pool_and_fdatasync() {
    // 1. IDR-aligned circular pre-record ring slicing
    {
        PrerecordRing ring(/*prerecord_seconds=*/5);
        for (int i = 0; i < 3; ++i) {
            EncodedPacket p;
            p.pts_mono_ns = static_cast<uint64_t>(i + 1) * 40000000ULL;
            p.is_idr = false;
            p.data = {0x00, 0x00, 0x00, 0x01, 0x41, 0x9A};
            ring.push(p);
        }
        // Without any IDR keyframe, snapshot must stay empty (never emit orphan P-frames)
        CHECK(ring.snapshot_idr_aligned().empty());

        EncodedPacket idr;
        idr.pts_mono_ns = 4 * 40000000ULL;
        idr.is_idr = true;
        idr.data = {0x00, 0x00, 0x00, 0x01, 0x65, 0x88};
        ring.push(idr);

        for (int i = 5; i <= 7; ++i) {
            EncodedPacket p;
            p.pts_mono_ns = static_cast<uint64_t>(i) * 40000000ULL;
            p.is_idr = false;
            p.data = {0x00, 0x00, 0x00, 0x01, 0x41, 0x9A};
            ring.push(p);
        }
        auto snap = ring.snapshot_idr_aligned();
        CHECK(snap.size() == 4);
        CHECK(snap.front().is_idr && snap.front().pts_mono_ns == 4 * 40000000ULL);
        CHECK(!snap.back().is_idr && snap.back().pts_mono_ns == 7 * 40000000ULL);
    }

    std::string tmp_dir = "/tmp/rk3576_rec_test_" + std::to_string(getpid());
    std::filesystem::remove_all(tmp_dir);
    std::filesystem::create_directories(tmp_dir);

    // Plant an orphaned .tmp file to verify startup crash-recovery cleanup
    std::string orphan_tmp = tmp_dir + "/alarm_9999_000.mp4.tmp";
    {
        int fd = open(orphan_tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        CHECK(fd >= 0);
        const char dummy[] = "partial";
        CHECK(write(fd, dummy, sizeof(dummy)) == static_cast<ssize_t>(sizeof(dummy)));
        close(fd);
    }

    EdgeVisionConfig cfg;
    cfg.enable_prerecord = true;
    cfg.codec = VideoCodec::H264;
    cfg.width = 64;
    cfg.height = 64;
    cfg.active_fps = 25;
    cfg.record_format = RecordFormat::FMP4;
    cfg.record_dir = tmp_dir;
    cfg.record_pool_files = 4;
    cfg.record_fdatasync_sec = 1;
    cfg.record_queue_capacity = 8;
    cfg.prerecord_seconds = 5;
    cfg.postrecord_seconds = 1;

    // Minimal valid H.264 Baseline Annex-B SPS + PPS + IDR + non-IDR slice
    const std::vector<uint8_t> h264_sps_pps = {
        0x00, 0x00, 0x00, 0x01, 0x67, 0x42, 0xC0, 0x0A, 0xD9, 0x01, 0x10, 0x89, 0x40,
        0x00, 0x00, 0x00, 0x01, 0x68, 0xCE, 0x38, 0x80
    };
    std::vector<uint8_t> h264_idr = h264_sps_pps;
    const uint8_t idr_slice[] = {0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x84, 0x00, 0x33, 0xFF};
    h264_idr.insert(h264_idr.end(), std::begin(idr_slice), std::end(idr_slice));
    const std::vector<uint8_t> h264_p = {0x00, 0x00, 0x00, 0x01, 0x41, 0x9A, 0x24, 0x6C, 0x40};

    size_t mirrored = 0;
    AsyncRecorder rec(cfg, [&](const uint8_t*, size_t len) { mirrored += len; });
    rec.set_video_params(VideoCodec::H264, 64, 64, h264_sps_pps);
    CHECK(rec.start());

    // Orphan .tmp file must be cleaned on startup
    CHECK(!std::filesystem::exists(orphan_tmp));
    CHECK(rec.stats().tmp_cleaned_count == 1);

    // Feed pre-record frames (idle RAM ring only, zero disk files yet)
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    uint64_t base_ns = static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
    for (int i = 0; i < 15; ++i) {
        EncodedPacket pkt;
        pkt.pts_mono_ns = base_ns + static_cast<uint64_t>(i) * 40000000ULL;
        pkt.is_idr = (i == 3 || i == 10);
        pkt.data = pkt.is_idr ? h264_idr : h264_p;
        CHECK(rec.enqueue_nonblocking(std::move(pkt)));
    }
    CHECK(rec.files_committed() == 0);

    // Trigger alarm: splices IDR-aligned pre-record + post-record
    rec.on_alarm_trigger(1, base_ns + 15 * 40000000ULL);
    for (int i = 15; i < 30; ++i) {
        EncodedPacket pkt;
        pkt.pts_mono_ns = base_ns + static_cast<uint64_t>(i) * 40000000ULL;
        pkt.is_idr = (i % 10 == 0);
        pkt.data = pkt.is_idr ? h264_idr : h264_p;
        rec.enqueue_nonblocking(std::move(pkt));
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }

    // Stop drains & finalizes active session with dual fsync (file fsync + rename + dir fsync)
    rec.stop();

    RecorderStats st = rec.stats();
    CHECK(st.files_committed == 1);
    CHECK(st.file_fsync_count >= 1);
    CHECK(st.dir_fsync_count >= 2); // 1 for tmp cleanup + 1 for atomic commit
    CHECK(st.fsync_err_cnt == 0);
    CHECK(st.mux_err_cnt == 0);
    CHECK(mirrored > 0);

    std::string final_file = tmp_dir + "/" + rec.last_committed_file();
    CHECK(!rec.last_committed_file().empty());
    CHECK(std::filesystem::exists(final_file));
    CHECK(!std::filesystem::exists(final_file + ".tmp"));
    struct stat fst {};
    CHECK(stat(final_file.c_str(), &fst) == 0 && fst.st_size > 32);

#ifdef HAVE_FFMPEG
    // Verify FFmpeg generated a valid ISO BMFF fMP4 container starting with 'ftyp'
    uint8_t hdr[8]{};
    int fd = open(final_file.c_str(), O_RDONLY);
    CHECK(fd >= 0);
    CHECK(read(fd, hdr, sizeof(hdr)) == static_cast<ssize_t>(sizeof(hdr)));
    close(fd);
    CHECK(std::memcmp(hdr + 4, "ftyp", 4) == 0);
#endif

    // 2. Bounded queue backpressure drop check (never blocks producer)
    {
        EdgeVisionConfig qcfg = cfg;
        qcfg.record_queue_capacity = 4;
        AsyncRecorder qrec(qcfg);
        // Trigger alarm before start() so io_thread_ does not drain the queue yet
        qrec.on_alarm_trigger(2, base_ns);
        int dropped = 0;
        for (int i = 0; i < 20; ++i) {
            EncodedPacket pkt;
            pkt.pts_mono_ns = base_ns + static_cast<uint64_t>(i) * 40000000ULL;
            pkt.is_idr = (i == 0);
            pkt.data = h264_p;
            if (!qrec.enqueue_nonblocking(std::move(pkt))) ++dropped;
        }
        CHECK(dropped == 16);
        CHECK(qrec.dropped_frames() == 16);
        CHECK(qrec.queue_depth() == 4);
    }

    std::filesystem::remove_all(tmp_dir);
    std::printf("[PASS] AsyncRecorder IDR prerecord, FFmpeg=%d mux, bounded queue & dual fsync\n",
                st.ffmpeg_active ? 1 : 0);
}

void test_audio_device_name_matching() {
    CHECK(normalize_audio_name("  KT   USB  Audio  ") == "kt usb audio");

    std::vector<AudioDeviceInfo> devs = {
        {0, 0, "rockchiphdmi0", "rockchip-hdmi0", "rockchip-hdmi0", "rockchip-hdmi", "plughw:0,0", false},
        {1, 0, "rockchipes8388", "rockchip-es8388", "rockchip-es8388", "es8388", "plughw:1,0", true},
        {3, 0, "Audio", "  KT USB Audio - UAC1  ", "KTMicro KT USB Audio at usb-fc800000", "USB-Audio", "plughw:3,0", true},
    };

    AudioDeviceInfo matched{};
    // Substring + whitespace/case normalization matches USB capture device regardless of card index
    CHECK(match_audio_device_by_name(devs, "KT USB Audio", &matched));
    CHECK(matched.card == 3 && matched.device == 0 && matched.pcm_device == "plughw:3,0");
    CHECK(matched.driver == "USB-Audio");

    // Playback-only card must never match as capture device
    CHECK(!match_audio_device_by_name(devs, "rockchip-hdmi0", &matched));

    // Unknown card must NOT silently fall back to another card
    CHECK(!match_audio_device_by_name(devs, "NonExistent Mic", &matched));
    CHECK(!match_audio_device_by_name(devs, "   ", &matched));

    std::printf("[PASS] Audio dynamic name matching (normalize, substring, skip playback-only, no silent fallback)\n");
}

void test_audio_xrun_hotplug_silence_and_reconnect() {
    EdgeVisionConfig cfg;
    cfg.enable_audio = true;
    cfg.alsa_device = "auto";
    cfg.alsa_device_name = "KT USB Audio";
    cfg.audio_sample_rate = 16000;
    cfg.audio_channels = 1;
    cfg.audio_period_frames = 320;
    cfg.audio_buffer_frames = 1280;
    cfg.audio_reconnect_interval_ms = 30;

    auto mock = std::make_unique<MockAudioBackend>();
    auto* raw = mock.get();
    raw->set_devices({
        {2, 0, "Audio", " KT USB Audio ", "KTMicro KT USB Audio", "USB-Audio", "plughw:2,0", true}
    });

    std::mutex pts_mu;
    std::vector<uint64_t> all_pts;
    std::vector<uint64_t> degraded_silence_pts;
    std::atomic<bool> in_unplug_window{false};

    AudioCapture cap(cfg, std::move(mock), [&](const AudioFrame& af) {
        std::lock_guard<std::mutex> lk(pts_mu);
        all_pts.push_back(af.pts_mono_ns);
        if (in_unplug_window.load(std::memory_order_acquire) && af.is_silence) {
            degraded_silence_pts.push_back(af.pts_mono_ns);
        }
    });
    cap.start();

    // Wait until initial XRUNs + suspend + USB unplug (-ENODEV) have occurred
    for (int i = 0; i < 100 && cap.unplug_count() == 0; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    CHECK(cap.unplug_count() == 1);
    CHECK(cap.mode() == IPC_AUDIO_DEGRADED_VIDEO_ONLY);
    CHECK(raw->closed());

    // Keep unplugged for ~120 ms to verify continuous 20 ms silence frames with advancing PTS
    in_unplug_window.store(true, std::memory_order_release);
    std::this_thread::sleep_for(std::chrono::milliseconds(120));
    in_unplug_window.store(false, std::memory_order_release);

    // Simulate USB mic replugged on a NEW card index (card 4 instead of card 2)
    raw->set_devices({
        {4, 0, "Audio", "KT USB Audio - Replugged", "KTMicro KT USB Audio", "USB-Audio", "plughw:4,0", true}
    });

    for (int i = 0; i < 100 && cap.reconnect_ok_count() == 0; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    AudioStats st = cap.stats();
    cap.stop();

    CHECK(raw->prepare_calls() == 2);
    CHECK(raw->resume_calls() == 1);
    CHECK(raw->open_calls() == 2);
    auto opened = raw->opened_devices();
    CHECK(opened.size() == 2 && opened[0] == "plughw:2,0" && opened[1] == "plughw:4,0");

    CHECK(!st.alsa_hw_active); // Mock backend must NEVER claim real ALSA hardware
    CHECK(st.mode == IPC_AUDIO_ACTIVE);
    CHECK(st.xrun_cnt == 2);
    CHECK(st.suspend_cnt == 1);
    CHECK(st.unplug_cnt == 1);
    CHECK(st.reconnect_ok_cnt == 1);
    CHECK(st.pcm_frames >= 3);
    CHECK(st.silence_frames >= 5);
    CHECK(st.pts_regressions == 0);
    CHECK(st.pcm_buffer_reallocs == 0);
    CHECK(st.resolved_device == "plughw:4,0");
    CHECK(st.matched_card_driver == "USB-Audio");

    // Verify ALL emitted audio frames (PCM + silence) have strictly monotonic advancing PTS
    {
        std::lock_guard<std::mutex> lk(pts_mu);
        CHECK(all_pts.size() >= 8);
        for (size_t i = 1; i < all_pts.size(); ++i) {
            CHECK(all_pts[i] > all_pts[i - 1]);
        }
        CHECK(degraded_silence_pts.size() >= 3);
        for (size_t i = 1; i < degraded_silence_pts.size(); ++i) {
            CHECK(degraded_silence_pts[i] > degraded_silence_pts[i - 1]);
        }
    }

    // Verify fast interruptible stop() while waiting in degraded/reconnect loop
    {
        EdgeVisionConfig cfg2 = cfg;
        cfg2.audio_reconnect_interval_ms = 5000;
        auto mock2 = std::make_unique<MockAudioBackend>();
        mock2->set_fail_open(true);
        AudioCapture cap2(cfg2, std::move(mock2), nullptr);
        cap2.start();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        CHECK(cap2.mode() == IPC_AUDIO_DEGRADED_VIDEO_ONLY);
        auto t0 = std::chrono::steady_clock::now();
        cap2.stop();
        auto stop_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - t0).count();
        CHECK(stop_ms < 200);
    }

    std::printf("[PASS] AudioCapture dynamic match, XRUN/ESTRPIPE, -ENODEV silence PTS & card-index-change reconnect "
                "(xrun=%lu unplug=%lu reconn=%lu pcm=%lu sil=%lu max_xrun_us=%lu reconn_ms=%lu)\n",
                static_cast<unsigned long>(st.xrun_cnt),
                static_cast<unsigned long>(st.unplug_cnt),
                static_cast<unsigned long>(st.reconnect_ok_cnt),
                static_cast<unsigned long>(st.pcm_frames),
                static_cast<unsigned long>(st.silence_frames),
                static_cast<unsigned long>(st.max_xrun_recover_us),
                static_cast<unsigned long>(st.last_reconnect_ms));
}

void test_ipc_abi_mismatch_rejected() {
    std::string shm = "/rk3576_abi_test_" + std::to_string(getpid());
    shm_unlink(shm.c_str());

    IpcClient c1;
    CHECK(c1.open(shm, true));
    c1.close();

    // Corrupt abi_version directly in SHM header
    int fd = shm_open(shm.c_str(), O_RDWR, 0666);
    CHECK(fd >= 0);
    auto* reg = static_cast<IpcShmRegion*>(
        mmap(nullptr, sizeof(IpcShmRegion), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));
    CHECK(reg != MAP_FAILED);
    reg->header.abi_version ^= 0xFFU;
    munmap(reg, sizeof(IpcShmRegion));
    close(fd);

    IpcClient c2;
    CHECK(!c2.open(shm, false));
    shm_unlink(shm.c_str());
    std::printf("[PASS] SHM ABI mismatch strictly rejected\n");
}

} // namespace

void test_ipc_v2_lockfree_rings_and_reconnect() {
    std::string shm = "/rk3576_v2_test_" + std::to_string(getpid());
    shm_unlink(shm.c_str());

    IpcClient c;
    CHECK(c.open(shm, true));
    auto* reg = c.raw_region();
    CHECK(reg != nullptr);
    CHECK(reg->header.abi_version == IPC_SHM_ABI_VERSION);

    // Empty control ring -> -ENOENT
    IpcControlPayload ctrl{};
    CHECK(c.read_control(&ctrl) == -ENOENT);

    // Telemetry + Alarm + Log round-trip
    IpcTelemetryPayload tel{};
    tel.seq = 1;
    tel.process_start_mono_ns = 1000ULL;
    tel.pipeline_ready = 1U;
    tel.fps = 25.0f;
    tel.stream_fps = 24.5f;
    tel.av_sync_offset_ms = 8.5f;
    tel.audio_udp_jitter_ms = 3.1f;
    tel.audio_udp_loss_pct = 0.2f;
    CHECK(c.publish_telemetry(tel));
    CHECK(ipc_atomic_load_acq_u64(&reg->telemetry_ring.write_seq) == 1ULL);

    IpcAlarmEvent ev{};
    ev.event_id = 42;
    ev.event_type = IPC_ALARM_ROI_INTRUSION;
    ev.record_state = IPC_ALARM_REC_WRITING;
    std::strncpy(ev.prerecord_file, "seg_000.mp4", sizeof(ev.prerecord_file) - 1);
    CHECK(c.publish_alarm(ev));
    CHECK(ipc_atomic_load_acq_u64(&reg->alarm_ring.write_seq) == 1ULL);
    CHECK(c.append_log(IPC_LOG_INFO, "abi v2 log entry"));
    CHECK(ipc_atomic_load_acq_u64(&reg->log_ring.write_seq) == 1ULL);

    // Simulate daemon writing a valid control slot
    IpcControlPayload daemon_ctrl{};
    daemon_ctrl.command_seq = 9;
    daemon_ctrl.command_code = IPC_CMD_SELF_TEST_START;
    daemon_ctrl.ota_trial_window_sec = IPC_OTA_TRIAL_WINDOW_SEC;
    auto& cs = reg->control_ring.slots[0];
    uint8_t cbody[sizeof(IpcControlSlot) - 8U]{};
    uint32_t ccrc = ipc_control_crc(&daemon_ctrl);
    std::memcpy(cbody, &ccrc, sizeof(ccrc));
    std::memcpy(cbody + 8U, &daemon_ctrl, sizeof(daemon_ctrl));
    ipc_atomic_store_rlx_u64(&cs.slot_seq, 1ULL);
    ipc_atomic_thread_fence_rel();
    for (size_t i = 0; i < sizeof(cbody) / 8U; ++i) {
        uint64_t w = 0;
        std::memcpy(&w, cbody + i * 8U, 8U);
        __atomic_store_n(reinterpret_cast<uint64_t*>(&cs.crc32) + i, w, __ATOMIC_RELAXED);
    }
    ipc_atomic_store_rel_u64(&cs.slot_seq, 2ULL);
    ipc_atomic_store_rel_u64(&reg->control_ring.write_seq, 1ULL);
    CHECK(c.read_control(&ctrl) == 0);
    CHECK(ctrl.command_seq == 9 && ctrl.ota_trial_window_sec == 30U);

    // Bounded retries on odd slot_seq -> -EAGAIN
    ipc_atomic_store_rel_u64(&cs.slot_seq, 1ULL);
    CHECK(c.read_control(&ctrl) == -EAGAIN);
    CHECK(ipc_atomic_load_acq_u64(&reg->dirty_read_drop_count) == 1ULL);

    // Bounded retries on corrupted CRC -> -EAGAIN
    ipc_atomic_store_rel_u64(&cs.slot_seq, 2ULL);
    cs.crc32 ^= 0xDEADBEEFU;
    CHECK(c.read_control(&ctrl) == -EAGAIN);
    CHECK(ipc_atomic_load_acq_u64(&reg->crc_mismatch_count) == IpcClient::kMaxReadRetries);
    CHECK(ipc_atomic_load_acq_u64(&reg->dirty_read_drop_count) == 2ULL);

    // Reconnect must resume at write_seq + 1
    c.close();
    CHECK(c.open(shm, true));
    CHECK(ipc_atomic_load_acq_u64(&c.raw_region()->telemetry_ring.write_seq) == 1ULL);
    tel.seq = 2;
    CHECK(c.publish_telemetry(tel));
    CHECK(ipc_atomic_load_acq_u64(&c.raw_region()->telemetry_ring.write_seq) == 2ULL);
    c.close();
    shm_unlink(shm.c_str());
    std::printf("[PASS] IPC v2.0 lock-free rings, bounded control retries & reconnect seq\n");
}

void test_ipc_multithread_log_and_spmc_stress() {
    std::string shm = "/rk3576_mt_test_" + std::to_string(getpid());
    shm_unlink(shm.c_str());

    IpcClient c;
    CHECK(c.open(shm, true));
    auto* reg = c.raw_region();

    // 3 threads concurrently appending logs via process-local log_mu_
    std::vector<std::thread> loggers;
    for (int t = 0; t < 3; ++t) {
        loggers.emplace_back([&c, t]() {
            for (int i = 0; i < 300; ++i) {
                CHECK(c.append_log(IPC_LOG_INFO, "t=" + std::to_string(t) + " i=" + std::to_string(i)));
            }
        });
    }
    for (auto& th : loggers) th.join();
    CHECK(ipc_atomic_load_acq_u64(&reg->log_ring.write_seq) == 900ULL);

    // 1 telemetry writer x 10k frames racing with 2 concurrent readers
    std::atomic<bool> done{false};
    std::atomic<uint64_t> reader_ok{0};
    auto reader_fn = [&]() {
        uint64_t local_ok = 0;
        while (!done.load(std::memory_order_acquire)) {
            const uint64_t wseq = ipc_atomic_load_acq_u64(&reg->telemetry_ring.write_seq);
            if (wseq == 0ULL) continue;
            const uint32_t idx = static_cast<uint32_t>((wseq - 1ULL) & (IPC_TELEMETRY_RING_CAPACITY - 1U));
            const IpcTelemetrySlot* slot = &reg->telemetry_ring.slots[idx];
            const uint64_t s1 = ipc_atomic_load_acq_u64(&slot->slot_seq);
            if (s1 == 0ULL || (s1 & 1ULL) != 0ULL) continue;
            uint8_t body[sizeof(IpcTelemetrySlot) - 8U];
            const auto* src = reinterpret_cast<const uint64_t*>(&slot->crc32);
            for (size_t i = 0; i < sizeof(body) / 8U; ++i) {
                uint64_t w = __atomic_load_n(&src[i], __ATOMIC_RELAXED);
                std::memcpy(body + i * 8U, &w, 8U);
            }
            ipc_atomic_thread_fence_acq();
            const uint64_t s2 = ipc_atomic_load_rlx_u64(&slot->slot_seq);
            if (s2 != s1) continue;
            uint32_t stored_crc = 0;
            IpcTelemetryPayload tmp{};
            std::memcpy(&stored_crc, body, sizeof(stored_crc));
            std::memcpy(&tmp, body + 8U, sizeof(tmp));
            if (stored_crc == ipc_telemetry_crc(&tmp)) {
                CHECK(tmp.idr_count == tmp.seq * 3ULL);
                CHECK(tmp.pipeline_ready == 1U);
                ++local_ok;
            }
        }
        reader_ok.fetch_add(local_ok, std::memory_order_relaxed);
    };

    std::thread r1(reader_fn), r2(reader_fn);
    for (uint64_t s = 1; s <= 10000ULL; ++s) {
        IpcTelemetryPayload p{};
        p.seq = s;
        p.idr_count = s * 3ULL;
        p.pipeline_ready = 1U;
        p.fps = 25.0f;
        p.stream_fps = 25.0f;
        CHECK(c.publish_telemetry(p));
    }
    done.store(true, std::memory_order_release);
    r1.join();
    r2.join();
    CHECK(reader_ok.load() > 0ULL);

    c.close();
    shm_unlink(shm.c_str());
    std::printf("[PASS] IPC multithread log serialization & SPMC stress (ok_reads=%lu)\n",
                static_cast<unsigned long>(reader_ok.load()));
}

void test_dmabuf_custom_reclaimer_and_stride() {
    int reclaimed_count = 0;
    uint32_t reclaimed_slot = 999;
    DmaBufFrame frame(3, 42, 1920, 1080, 0x3231564E, 1920 * 1080 * 3 / 2,
                      [&](DmaBufFrame* f) {
                          ++reclaimed_count;
                          reclaimed_slot = f->slot_id();
                      },
                      1920, 1080);
    CHECK(frame.dma_fd() == 42);
    CHECK(frame.hor_stride() == 1920 && frame.ver_stride() == 1080);
    CHECK(!frame.is_cpu_pixel_write_allowed());

    {
        DmaBufRef r1(&frame);
        CHECK(frame.ref_count() == 1);
        {
            DmaBufRef r2 = r1;
            CHECK(frame.ref_count() == 2);
        }
        CHECK(frame.ref_count() == 1);
        CHECK(reclaimed_count == 0);
    }
    CHECK(frame.ref_count() == 0);
    CHECK(reclaimed_count == 1 && reclaimed_slot == 3);
    std::printf("[PASS] DmaBufFrame custom V4L2 reclaimer & stride metadata\n");
}

void test_bytetrack_monotonic_dedup_and_stability() {
    ByteTrackConfig bcfg;
    bcfg.frame_rate = 25;
    bcfg.track_buffer = 30;
    bcfg.track_thresh = 0.40f;
    bcfg.high_thresh = 0.50f;
    bcfg.match_thresh = 0.80f;
    ByteTrackAdapter tracker(bcfg);

    // Frame 0 must be ignored
    bool consumed = true;
    auto t0 = tracker.update(0, 0, {}, &consumed);
    CHECK(!consumed && t0.empty() && tracker.consumed_frames() == 0);

    // Feed 5 monotonic frames with a moving target + 1 invalid NaN/zero box
    int stable_id = -1;
    for (uint64_t seq = 1; seq <= 5; ++seq) {
        DetectionBox valid{200.0f + static_cast<float>(seq) * 8.0f, 180.0f, 120.0f, 240.0f, 0.88f, 2};
        DetectionBox invalid_nan{std::numeric_limits<float>::quiet_NaN(), 10.0f, 50.0f, 50.0f, 0.9f, 0};
        DetectionBox invalid_zero{100.0f, 100.0f, 0.0f, 40.0f, 0.9f, 0};
        uint64_t pts = seq * 40000000ULL;

        const auto& tracks = tracker.update(seq, pts, {valid, invalid_nan, invalid_zero}, &consumed);
        CHECK(consumed);
        CHECK(tracks.size() == 1);
        CHECK(tracks[0].class_id == 2);
        CHECK(tracks[0].pts_mono_ns == pts);
        CHECK(tracks[0].frame_seq == seq);
        if (stable_id < 0) {
            stable_id = tracks[0].track_id;
        } else {
            CHECK(tracks[0].track_id == stable_id);
        }

        // Duplicate and out-of-order frame_seq must be skipped without advancing Kalman state
        const auto& dup_tracks = tracker.update(seq, pts, {valid}, &consumed);
        CHECK(!consumed);
        CHECK(dup_tracks.size() == 1 && dup_tracks[0].track_id == stable_id);
        if (seq > 1) {
            const auto& old_tracks = tracker.update(seq - 1, pts - 40000000ULL, {}, &consumed);
            CHECK(!consumed);
            CHECK(old_tracks.size() == 1 && old_tracks[0].track_id == stable_id);
        }
    }

    CHECK(tracker.consumed_frames() == 5);
    CHECK(tracker.skipped_duplicates() >= 6);
    CHECK(tracker.active_tracks() == 1);
    std::printf("[PASS] ByteTrack monotonic frame_seq dedup, ID stability & invalid box filtering\n");
}

void test_roi_controller_clip_deadband_throttle_and_fallback() {
    EdgeVisionConfig cfg;
    cfg.enable_roi = true;
    cfg.codec = VideoCodec::H264;
    cfg.width = 1920;
    cfg.height = 1080;
    cfg.roi_max_count = 8;
    cfg.roi_predict_frames = 0;
    cfg.roi_min_update_interval_ms = 100;
    cfg.roi_deadband_iou = 0.85f;
    cfg.roi_deadband_shift_px = 16;
    cfg.roi_stale_timeout_ms = 500;

    RoiController ctrl(cfg);

    int apply_calls = 0;
    RoiConfig last_pushed;
    bool inject_fail = false;
    auto mock_apply = [&](const RoiConfig& r) -> bool {
        ++apply_calls;
        if (inject_fail) return false;
        last_pushed = r;
        return true;
    };

    const uint64_t kMs = 1000000ULL;

    // 1. Coordinate mapping (640x360 -> 1920x1080 = 3x) + out-of-bounds clipping + zero/NaN filter
    TrackedObject oob_track;
    oob_track.track_id = 1;
    oob_track.x = -20.0f;  // clipped to 0
    oob_track.y = 320.0f;  // 960 in 1080p
    oob_track.w = 100.0f;  // 300 -> x2=240
    oob_track.h = 80.0f;   // 240 -> clipped at 1080
    oob_track.score = 0.90f;

    TrackedObject bad_zero;
    bad_zero.track_id = 2;
    bad_zero.x = 100.0f;
    bad_zero.y = 100.0f;
    bad_zero.w = 0.0f;
    bad_zero.h = 50.0f;
    bad_zero.score = 0.95f;

    bool applied = ctrl.evaluate_and_apply({oob_track, bad_zero}, 640, 360, 1000 * kMs, 990 * kMs, mock_apply);
    CHECK(applied && apply_calls == 1);
    CHECK(!last_pushed.explicit_clear && last_pushed.regions.size() == 1);
    CHECK(last_pushed.regions[0].x >= 0 && last_pushed.regions[0].y >= 0);
    CHECK(last_pushed.regions[0].w > 0 && last_pushed.regions[0].h > 0);
    CHECK(last_pushed.regions[0].x + last_pushed.regions[0].w <= 1920);
    CHECK(last_pushed.regions[0].y + last_pushed.regions[0].h <= 1080);

    // 2. Minimum update interval throttling (only 30 ms elapsed, even with large move)
    TrackedObject moved = oob_track;
    moved.x = 200.0f;
    moved.y = 100.0f;
    applied = ctrl.evaluate_and_apply({moved}, 640, 360, 1030 * kMs, 1020 * kMs, mock_apply);
    CHECK(!applied && apply_calls == 1);
    CHECK(ctrl.stats().roi_throttled_total == 1);

    // 3. Past interval (120 ms), tiny jitter within deadband -> throttled
    TrackedObject tiny_jitter = oob_track;
    tiny_jitter.x = -19.0f;
    applied = ctrl.evaluate_and_apply({tiny_jitter}, 640, 360, 1120 * kMs, 1110 * kMs, mock_apply);
    CHECK(!applied && apply_calls == 1);
    CHECK(ctrl.stats().roi_throttled_total == 2);

    // 4. Past interval + meaningful move -> applied
    applied = ctrl.evaluate_and_apply({moved}, 640, 360, 1150 * kMs, 1140 * kMs, mock_apply);
    CHECK(applied && apply_calls == 2);
    CHECK(ctrl.stats().roi_updates_total == 2);

    // 5. Apply error increments roi_apply_err_cnt without corrupting last_applied_roi
    inject_fail = true;
    TrackedObject moved2 = moved;
    moved2.x = 350.0f;
    applied = ctrl.evaluate_and_apply({moved2}, 640, 360, 1300 * kMs, 1290 * kMs, mock_apply);
    CHECK(!applied && apply_calls == 3);
    CHECK(ctrl.stats().roi_apply_err_cnt == 1);
    inject_fail = false;

    // 6. Stale detection timeout (>= 500 ms) immediately triggers explicit_clear fallback
    applied = ctrl.evaluate_and_apply({moved}, 640, 360, 1850 * kMs, 1300 * kMs, mock_apply);
    CHECK(applied && apply_calls == 4);
    CHECK(last_pushed.explicit_clear && last_pushed.regions.empty());

    // 7. Subsequent empty/stale frames do NOT re-push duplicate clear
    applied = ctrl.evaluate_and_apply({}, 640, 360, 1900 * kMs, 1300 * kMs, mock_apply);
    CHECK(!applied && apply_calls == 4);
    CHECK(ctrl.stats().roi_throttled_total == 3);

    // 8. Re-acquire target, then immediate empty tracks -> immediate clear (bypasses min interval)
    applied = ctrl.evaluate_and_apply({moved}, 640, 360, 2000 * kMs, 1990 * kMs, mock_apply);
    CHECK(applied && !last_pushed.explicit_clear);
    applied = ctrl.evaluate_and_apply({}, 640, 360, 2020 * kMs, 2010 * kMs, mock_apply);
    CHECK(applied && last_pushed.explicit_clear && last_pushed.regions.empty());

    std::printf("[PASS] RoiController mapping/clip, deadband/interval throttle, err_cnt & stale/empty clear\n");
}

void test_av_sync_clock_drift_and_resampling() {
    constexpr uint32_t kRate = 16000;
    constexpr size_t kPeriod = 320; // 20 ms
    std::vector<int16_t> sine(kPeriod);
    for (size_t i = 0; i < kPeriod; ++i) {
        sine[i] = static_cast<int16_t>(12000.0 * std::sin(2.0 * 3.14159265358979 * 440.0 * static_cast<double>(i) / kRate));
    }

    // 1. Uncompensated baseline (+200 ppm crystal drift over 6 min = 18000 frames -> ~72 ms drift > 40 ms)
    {
        AvSyncConfig cfg;
        cfg.sample_rate = kRate;
        cfg.channels = 1;
        cfg.enable_compensation = false;
        AvSyncController sync(cfg);
        SyncedAudioOutput out;

        const double true_drift_ppm = 200.0;
        const double nominal_step_ns = 20000000.0;
        const double hw_wall_step_ns = nominal_step_ns / (1.0 + true_drift_ppm * 1e-6);
        const uint64_t t0 = 10000000000ULL;

        double drift_at_10s = 0.0;
        for (int i = 0; i < 18000; ++i) {
            const uint64_t wall_ns = t0 + static_cast<uint64_t>(std::llround(static_cast<double>(i + 1) * hw_wall_step_ns));
            sync.process_audio(sine.data(), kPeriod, wall_ns, false, &out);
            if (i == 499) { // 10 s
                drift_at_10s = sync.stats().drift_ppm;
            }
        }
        const AvSyncStats st = sync.stats();
        CHECK(std::fabs(drift_at_10s - true_drift_ppm) < 15.0);
        CHECK(st.max_abs_offset_ms > 50.0); // Proves uncompensated crystal drift breaks 40 ms bound
        CHECK(st.audio_pts_regressions == 0);
    }

    // 2. Compensated +200 ppm & -200 ppm crystal drift with +/-1.5 ms USB polling jitter over 6 min
    for (double true_drift_ppm : {200.0, -200.0}) {
        AvSyncConfig cfg;
        cfg.sample_rate = kRate;
        cfg.channels = 1;
        cfg.enable_compensation = true;
        cfg.max_comp_ppm = 2000.0;
        cfg.deadband_ms = 2.0;
        AvSyncController sync(cfg);
        SyncedAudioOutput out;
        out.pcm.reserve(kPeriod + 16);

        const double nominal_step_ns = 20000000.0;
        const double hw_wall_step_ns = nominal_step_ns / (1.0 + true_drift_ppm * 1e-6);
        const uint64_t t0 = 20000000000ULL;

        const int16_t* initial_buf_ptr = nullptr;
        size_t buf_reallocs = 0;
        double drift_at_10s = 0.0;

        for (int i = 0; i < 18000; ++i) {
            // Deterministic pseudo-jitter +/-1.2 ms (simulates USB isochronous polling jitter)
            const double jitter_ns = 1200000.0 * std::sin(static_cast<double>(i) * 0.73);
            const uint64_t wall_ns =
                t0 + static_cast<uint64_t>(std::llround(static_cast<double>(i + 1) * hw_wall_step_ns + jitter_ns));
            sync.process_audio(sine.data(), kPeriod, wall_ns, false, &out);
            if (i == 0) {
                initial_buf_ptr = out.pcm.data();
            } else if (out.pcm.data() != initial_buf_ptr) {
                ++buf_reallocs;
                initial_buf_ptr = out.pcm.data();
            }
            // Align video at 25 fps (every 2 audio frames = 40 ms)
            if (i % 2 == 0) {
                double vid_off_ms = 0.0;
                uint64_t vpts = sync.align_video_pts(wall_ns, &vid_off_ms);
                CHECK(vpts > 0);
                CHECK(std::fabs(vid_off_ms) < 40.0);
            }
            if (i == 499) {
                drift_at_10s = sync.stats().drift_ppm;
            }
            CHECK(out.resample_ratio >= 0.998 - 1e-9 && out.resample_ratio <= 1.002 + 1e-9);
        }

        const AvSyncStats st = sync.stats();
        CHECK(std::fabs(drift_at_10s - true_drift_ppm) < 15.0);
        CHECK(st.max_abs_offset_ms < 10.0);
        CHECK(std::fabs(st.av_sync_offset_ms) < 5.0);
        CHECK(st.audio_pts_regressions == 0);
        CHECK(st.video_pts_regressions == 0);
        CHECK(buf_reallocs == 0);
    }

    // 3. 40 ms phase disturbance pull-in (<= 25 s to < 5 ms) + silence fallback continuity
    {
        AvSyncConfig cfg;
        cfg.sample_rate = kRate;
        cfg.channels = 1;
        cfg.enable_compensation = true;
        cfg.max_comp_ppm = 2000.0;
        cfg.deadband_ms = 2.0;
        AvSyncController sync(cfg);
        SyncedAudioOutput out;
        uint64_t wall_ns = 30000000000ULL;

        // Warmup 2 s
        for (int i = 0; i < 100; ++i) {
            wall_ns += 20000000ULL;
            sync.process_audio(sine.data(), kPeriod, wall_ns, false, &out);
        }

        // Inject 40 ms wall-clock phase disturbance (simulating abrupt capture/replug offset)
        wall_ns += 40000000ULL;
        int frames_to_converge = -1;
        for (int i = 0; i < 1250; ++i) { // up to 25 s
            wall_ns += 20000000ULL;
            sync.process_audio(sine.data(), kPeriod, wall_ns, false, &out);
            CHECK(out.resample_ratio >= 0.998 - 1e-9 && out.resample_ratio <= 1.002 + 1e-9);
            if (frames_to_converge < 0 && std::fabs(out.av_sync_offset_ms) < 5.0) {
                frames_to_converge = i + 1;
            }
        }
        CHECK(frames_to_converge > 0 && frames_to_converge <= 1250);

        // Silence fallback 2 s -> resume hardware PCM: no PTS regressions, bounded offset
        std::vector<int16_t> zeros(kPeriod, 0);
        for (int i = 0; i < 100; ++i) {
            wall_ns += 20000000ULL;
            sync.process_audio(zeros.data(), kPeriod, wall_ns, true, &out);
        }
        CHECK(sync.stats().in_silence_hold);
        for (int i = 0; i < 100; ++i) {
            wall_ns += 20000000ULL;
            sync.process_audio(sine.data(), kPeriod, wall_ns, false, &out);
        }
        const AvSyncStats st = sync.stats();
        CHECK(!st.in_silence_hold);
        CHECK(st.audio_pts_regressions == 0);
        CHECK(st.video_pts_regressions == 0);
        CHECK(std::fabs(st.av_sync_offset_ms) < 5.0);
        std::printf("[PASS] AvSyncController +/-200ppm 6-min drift (<10ms), 40ms pull-in (%d frames=%.2fs) & silence continuity\n",
                    frames_to_converge, static_cast<double>(frames_to_converge) * 0.02);
    }
}

void test_async_recorder_dual_track_prerecord_splice() {
    const std::string dir = "/tmp/rk3576_av_splice_test_" + std::to_string(getpid());
    std::filesystem::remove_all(dir);

    EdgeVisionConfig cfg;
    cfg.enable_prerecord = true;
    cfg.enable_audio = true;
    cfg.record_dir = dir;
    cfg.record_format = RecordFormat::FMP4;
    cfg.record_pool_files = 4;
    cfg.record_queue_capacity = 256;
    cfg.prerecord_seconds = 2;
    cfg.postrecord_seconds = 1;
    cfg.active_fps = 25;
    cfg.audio_sample_rate = 16000;
    cfg.audio_channels = 1;
    cfg.audio_period_frames = 320;

    AsyncRecorder rec(cfg);
    CHECK(rec.start());

    const uint64_t t0 = 50000000000ULL;
    // Push one audio packet BEFORE the first video IDR to verify negative-PTS guard
    {
        EncodedPacket early_audio;
        early_audio.pts_mono_ns = t0 - 20000000ULL;
        early_audio.is_audio = true;
        early_audio.data.assign(320 * sizeof(int16_t), 0);
        CHECK(rec.enqueue_nonblocking(std::move(early_audio)));
    }

    // Push 1.6 s of interleaved video (25 fps, 40 ms) + audio (50 Hz, 20 ms) into pre-record ring
    for (int step = 0; step < 80; ++step) {
        const uint64_t pts_ns = t0 + static_cast<uint64_t>(step) * 20000000ULL;
        if (step % 2 == 0) {
            const int vidx = step / 2;
            EncodedPacket vpkt;
            vpkt.pts_mono_ns = pts_ns;
            vpkt.is_audio = false;
            vpkt.is_idr = (vidx % 25 == 0);
            vpkt.data.assign(vpkt.is_idr ? 1024 : 256, static_cast<uint8_t>(vidx & 0xFF));
            CHECK(rec.enqueue_nonblocking(std::move(vpkt)));
        }
        EncodedPacket apkt;
        apkt.pts_mono_ns = pts_ns;
        apkt.is_audio = true;
        apkt.data.assign(320 * sizeof(int16_t), 0);
        CHECK(rec.enqueue_nonblocking(std::move(apkt)));
    }

    // Trigger alarm and push 1.2 s of live post-splice video + audio
    rec.on_alarm_trigger(1, 0);
    for (int step = 80; step < 140; ++step) {
        const uint64_t pts_ns = t0 + static_cast<uint64_t>(step) * 20000000ULL;
        if (step % 2 == 0) {
            const int vidx = step / 2;
            EncodedPacket vpkt;
            vpkt.pts_mono_ns = pts_ns;
            vpkt.is_audio = false;
            vpkt.is_idr = (vidx % 25 == 0);
            vpkt.data.assign(vpkt.is_idr ? 1024 : 256, static_cast<uint8_t>(vidx & 0xFF));
            CHECK(rec.enqueue_nonblocking(std::move(vpkt)));
        }
        EncodedPacket apkt;
        apkt.pts_mono_ns = pts_ns;
        apkt.is_audio = true;
        apkt.data.assign(320 * sizeof(int16_t), 0);
        CHECK(rec.enqueue_nonblocking(std::move(apkt)));
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    // Stop drains tail & finalizes cleanly via dual fsync
    rec.stop();
    const RecorderStats st = rec.stats();
    CHECK(st.files_committed >= 1);
    CHECK(st.mux_err_cnt == 0);
    CHECK(st.fsync_err_cnt == 0);
    CHECK(st.video_frames_written >= 60);
    CHECK(st.audio_frames_written >= 120);
    CHECK(st.audio_packets_muxed >= 1);
    CHECK(st.video_pts_regressions == 0);
    CHECK(st.audio_pts_regressions == 0);
    CHECK(st.max_splice_jump_ms < 20.0);
    CHECK(std::fabs(st.last_session_av_offset_ms) < 40.0);

    std::filesystem::remove_all(dir);
    std::printf("[PASS] AsyncRecorder dual-track pre-record splice (v=%lu a=%lu a_pkt=%lu splice_jump=%.2fms av_off=%.2fms)\n",
                static_cast<unsigned long>(st.video_frames_written),
                static_cast<unsigned long>(st.audio_frames_written),
                static_cast<unsigned long>(st.audio_packets_muxed),
                st.max_splice_jump_ms,
                st.last_session_av_offset_ms);
}

void test_audio_jitter_buffer_state_machine_and_wrap() {
    AudioJitterConfig cfg;
    cfg.sample_rate = 16000;
    cfg.channels = 1;
    cfg.frame_samples = 320;
    cfg.min_depth_frames = 2;
    cfg.initial_depth_frames = 3;
    cfg.max_depth_frames = 12;
    cfg.reorder_window_frames = 16;
    cfg.enable_plc = true;
    cfg.max_plc_frames = 3;
    cfg.fade_samples = 64;

    AudioJitterBuffer jb(cfg);
    // Inactive default semantics: must report 0.0f jitter/loss so local pipeline isn't polluted.
    {
        const AudioJitterStats st0 = jb.stats();
        CHECK(!st0.active);
        CHECK(st0.audio_udp_jitter_ms == 0.0f);
        CHECK(st0.audio_udp_loss_pct == 0.0f);
    }

    auto make_pcm = [](int16_t val) {
        return std::vector<int16_t>(320, val);
    };
    AudioJitterOutput out;
    out.pcm.reserve(320);

    // 16-bit sequence wrap-around: 65533, 65534, 65535, 0, 1, 2
    // Inject duplicate (65534) and in-window out-of-order (1 before 0).
    uint64_t t = 1000000000ULL;
    const uint64_t kFrameNs = 20000000ULL;
    auto push_seq = [&](uint16_t seq, int16_t amp, uint64_t arr_ns) {
        auto pcm = make_pcm(amp);
        AudioJitterPacket p;
        p.seq = seq;
        p.arrival_mono_ns = arr_ns;
        p.sender_ts_ns = arr_ns;
        p.pcm = pcm.data();
        p.frame_samples = 320;
        return jb.push(p);
    };

    CHECK(push_seq(65533, 1000, t + 0 * kFrameNs) == AudioJitterStatus::OK);
    CHECK(push_seq(65534, 2000, t + 1 * kFrameNs) == AudioJitterStatus::OK);
    CHECK(push_seq(65534, 2000, t + 1 * kFrameNs) == AudioJitterStatus::DUPLICATE);
    // Not primed yet (2 < 3)
    CHECK(!jb.pop(t + 1 * kFrameNs, &out));
    CHECK(push_seq(65535, 3000, t + 2 * kFrameNs) == AudioJitterStatus::OK);
    CHECK(push_seq(1, 5000, t + 4 * kFrameNs) == AudioJitterStatus::OK);
    CHECK(push_seq(0, 4000, t + 3 * kFrameNs) == AudioJitterStatus::OK); // Reordered in window!
    CHECK(push_seq(2, 6000, t + 5 * kFrameNs) == AudioJitterStatus::OK);

    uint64_t prev_pts = 0;
    const int16_t expected_amps[] = {1000, 2000, 3000, 4000, 5000, 6000};
    const uint16_t expected_seqs[] = {65533, 65534, 65535, 0, 1, 2};
    for (size_t i = 0; i < 6; ++i) {
        CHECK(jb.pop(t + (i + 3) * kFrameNs, &out));
        CHECK(out.seq == expected_seqs[i]);
        CHECK(!out.is_concealed);
        CHECK(out.pcm[0] == expected_amps[i]);
        if (prev_pts > 0) CHECK(out.pts_mono_ns > prev_pts);
        prev_pts = out.pts_mono_ns;
    }

    // Late packet behind playout_seq_ (now expecting 3) must be dropped & counted.
    CHECK(push_seq(1, 9999, t + 9 * kFrameNs) == AudioJitterStatus::LATE);

    // Trigger 5 consecutive lost frames (3..7): PLC fade-out -> attenuated -> pure silence.
    for (int i = 0; i < 5; ++i) {
        CHECK(jb.pop(t + (10 + i) * kFrameNs, &out));
        CHECK(out.is_concealed);
        CHECK(out.pts_mono_ns > prev_pts);
        prev_pts = out.pts_mono_ns;
        if (i < 3) {
            CHECK(!out.is_silence); // PLC attenuated decay
        } else {
            CHECK(out.is_silence);
            CHECK(out.pcm[0] == 0);
        }
    }

    // Recovery packet (seq 8): short-window fade-in must ramp from < full amplitude to full amplitude.
    CHECK(push_seq(8, 10000, t + 15 * kFrameNs) == AudioJitterStatus::OK);
    CHECK(jb.pop(t + 16 * kFrameNs, &out));
    CHECK(!out.is_concealed);
    CHECK(out.pcm[0] > 0 && out.pcm[0] < 10000);
    CHECK(out.pcm[319] == 10000);
    CHECK(out.pts_mono_ns > prev_pts);

    // Extreme sequence jump must resync cleanly instead of wedging window.
    CHECK(push_seq(10000, 7777, t + 20 * kFrameNs) == AudioJitterStatus::RESYNC);

    const AudioJitterStats st = jb.stats();
    CHECK(st.active);
    CHECK(st.packets_duplicate == 1);
    CHECK(st.packets_reordered == 1);
    CHECK(st.packets_late == 1);
    CHECK(st.plc_frames == 3);
    CHECK(st.silence_frames == 2);
    CHECK(st.resync_count == 1);
    CHECK(st.pts_regressions == 0);
    CHECK(st.pcm_buffer_reallocs == 0);
    std::printf("[PASS] AudioJitterBuffer wrap/dup/reorder/late/PLC-fade/resync/inactive-semantics\n");
}

void test_audio_jitter_buffer_adaptive_watermark_and_mt() {
    AudioJitterConfig cfg;
    cfg.sample_rate = 16000;
    cfg.channels = 1;
    cfg.frame_samples = 320;
    cfg.min_depth_frames = 2;
    cfg.initial_depth_frames = 2;
    cfg.max_depth_frames = 12;
    cfg.reorder_window_frames = 16;
    cfg.shrink_stable_frames = 50; // 1.0 s stable window for fast deterministic test

    AudioJitterBuffer jb(cfg);
    std::vector<int16_t> pcm(320, 4096);
    AudioJitterOutput out;
    out.pcm.reserve(320);

    const uint64_t kFrameNs = 20000000ULL;
    uint16_t seq = 0;
    uint64_t send_ns = kFrameNs;

    // 1) Inject +/-40 ms jitter burst for 100 frames (2 s <= 5 s): watermark must grow quickly.
    for (int i = 0; i < 100; ++i) {
        const int64_t jit_ns = ((i % 2) == 0) ? 40000000LL : -40000000LL;
        AudioJitterPacket p;
        p.seq = seq++;
        p.sender_ts_ns = send_ns;
        p.arrival_mono_ns = static_cast<uint64_t>(static_cast<int64_t>(send_ns) + jit_ns);
        p.pcm = pcm.data();
        p.frame_samples = 320;
        jb.push(p);
        jb.pop(send_ns, &out);
        send_ns += kFrameNs;
    }
    const AudioJitterStats st_peak = jb.stats();
    CHECK(st_peak.depth_grows >= 1);
    CHECK(st_peak.target_depth_frames > cfg.initial_depth_frames);
    CHECK(st_peak.audio_udp_jitter_ms > 15.0f);

    // 2) Return to clean pacing: watermark must smoothly shrink back down.
    for (int i = 0; i < 250; ++i) {
        AudioJitterPacket p;
        p.seq = seq++;
        p.sender_ts_ns = send_ns;
        p.arrival_mono_ns = send_ns;
        p.pcm = pcm.data();
        p.frame_samples = 320;
        jb.push(p);
        jb.pop(send_ns, &out);
        send_ns += kFrameNs;
    }
    const AudioJitterStats st_rec = jb.stats();
    CHECK(st_rec.depth_shrinks >= 1);
    CHECK(st_rec.target_depth_frames < st_peak.target_depth_frames);
    CHECK(st_rec.pts_regressions == 0);
    CHECK(st_rec.pcm_buffer_reallocs == 0);

    // 3) Multi-thread push/pop/stats stress for TSan verification.
    jb.reset();
    std::atomic<bool> done{false};
    std::thread producer([&]() {
        for (uint16_t s = 0; s < 1000; ++s) {
            AudioJitterPacket p;
            p.seq = s;
            p.sender_ts_ns = (static_cast<uint64_t>(s) + 1ULL) * kFrameNs;
            p.arrival_mono_ns = p.sender_ts_ns + ((s % 5 == 0) ? 10000000ULL : 0ULL);
            p.pcm = pcm.data();
            p.frame_samples = 320;
            jb.push(p);
        }
        done.store(true, std::memory_order_release);
    });
    std::thread consumer([&]() {
        AudioJitterOutput local_out;
        local_out.pcm.reserve(320);
        uint64_t clk = kFrameNs;
        while (!done.load(std::memory_order_acquire)) {
            jb.pop(clk, &local_out);
            clk += kFrameNs;
        }
        (void)jb.stats();
    });
    producer.join();
    consumer.join();
    const AudioJitterStats st_mt = jb.stats();
    CHECK(st_mt.pts_regressions == 0);
    CHECK(st_mt.pcm_buffer_reallocs == 0);
    std::printf("[PASS] AudioJitterBuffer adaptive watermark (grow=%zu->%zu shrink=%zu) & MT TSan stress\n",
                cfg.initial_depth_frames, st_peak.target_depth_frames, st_rec.target_depth_frames);
}

int main() {
    test_config_switches();
    test_dmabuf_refcount_and_no_cpu_write();
    test_dmabuf_custom_reclaimer_and_stride();
    test_npu_mailbox_drop_old_keep_new();
    test_dual_core_npu_pool_slow_consumer_and_stats();
    test_bytetrack_monotonic_dedup_and_stability();
    test_roi_merge_cap_align_and_clear();
    test_roi_controller_clip_deadband_throttle_and_fallback();
    test_fsm_event_bitrate_and_decimator();
    test_async_recorder_pool_and_fdatasync();
    test_audio_device_name_matching();
    test_audio_xrun_hotplug_silence_and_reconnect();
    test_audio_jitter_buffer_state_machine_and_wrap();
    test_audio_jitter_buffer_adaptive_watermark_and_mt();
    test_av_sync_clock_drift_and_resampling();
    test_async_recorder_dual_track_prerecord_splice();
    test_ipc_abi_mismatch_rejected();
    test_ipc_v2_lockfree_rings_and_reconnect();
    test_ipc_multithread_log_and_spmc_stress();
    std::printf("ALL Project 1 core unit tests PASSED.\n");
    return 0;
}
