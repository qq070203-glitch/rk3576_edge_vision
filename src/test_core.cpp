#include "async_recorder.hpp"
#include "audio_capture.hpp"
#include "config.hpp"
#include "dmabuf_frame.hpp"
#include "ipc_client.hpp"
#include "npu_worker.hpp"
#include "roi_fsm.hpp"

#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <sys/mman.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

using namespace edge_vision;

namespace {

class MockAudioBackend final : public AudioBackend {
public:
    int open(const std::string&, uint32_t, uint32_t, uint32_t) override { return 0; }
    int read_frames(int16_t* dst, uint32_t frames) override {
        int step = step_++;
        if (step == 0 || step == 2) return -EPIPE; // inject XRUN
        if (step == 4) return -ENODEV;             // inject USB unplug
        std::memset(dst, 0x11, frames * sizeof(int16_t));
        return static_cast<int>(frames);
    }
    int prepare() override { ++prepare_calls_; return 0; }
    int resume() override { return 0; }
    void close() override { closed_ = true; }

    int prepare_calls() const { return prepare_calls_.load(); }
    bool closed() const { return closed_.load(); }

private:
    std::atomic<int> step_{0};
    std::atomic<int> prepare_calls_{0};
    std::atomic<bool> closed_{false};
};

void test_config_switches() {
    bool ok = false;
    auto cfg = EdgeVisionConfig::load_from_file("config/edge_vision.conf", &ok);
    assert(ok);
    assert(cfg.enable_npu && cfg.enable_roi && cfg.enable_event_bitrate);
    assert(cfg.enable_rtcp_adapt && cfg.enable_prerecord && cfg.enable_audio);
    assert(!cfg.avbr_enable && !cfg.intra_refresh_enable);
    assert(cfg.roi_max_count == 8);
    assert(cfg.v4l2_buffer_count >= 6);
    assert(cfg.sensor_fps >= cfg.active_fps);
    assert(cfg.record_format == RecordFormat::FMP4);
    std::printf("[PASS] config switches & RK3576 errata guardrails\n");
}

void test_dmabuf_refcount_and_no_cpu_write() {
    // Requesting 4 must be clamped to >= 6 frames for V4L2/ISP stability
    DmaBufPool pool(4, 1920, 1080);
    assert(pool.capacity() == 6);
    assert(pool.free_count() == 6);
    {
        auto f1 = pool.acquire(1, 100);
        assert(f1);
        assert(!f1->is_cpu_pixel_write_allowed());
        assert(f1->ref_count() == 1);
        assert(pool.free_count() == 5);
        {
            DmaBufRef f1_copy = f1;
            assert(f1->ref_count() == 2);
        }
        assert(f1->ref_count() == 1);
    }
    assert(pool.free_count() == 6);
    assert(pool.total_acquired() == 1 && pool.total_reclaimed() == 1);
    std::printf("[PASS] DMA-BUF pool>=6, atomic refcount & read-only pixel policy\n");
}

void test_npu_mailbox_drop_old_keep_new() {
    DmaBufPool pool(6, 640, 640);
    LatestFrameMailbox mb;
    mb.submit_nonblocking(pool.acquire(1, 10));
    mb.submit_nonblocking(pool.acquire(2, 20));
    mb.submit_nonblocking(pool.acquire(3, 30));
    assert(mb.dropped_frames() == 2);
    // Evicted frames 1 & 2 must ALREADY be returned to pool immediately inside lock
    assert(pool.free_count() == 5);
    auto taken = mb.try_take();
    assert(taken && taken->seq() == 3);
    taken.reset();
    assert(pool.free_count() == 6);
    std::printf("[PASS] NPU single-slot drop-old/keep-new mailbox (in-lock release)\n");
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
    assert(empty_roi.explicit_clear && empty_roi.regions.empty());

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
    assert(!r264.explicit_clear);
    assert(r264.alignment == 16);
    assert(r264.regions.size() == 8);
    for (const auto& r : r264.regions) {
        assert(r.x % 16 == 0 && r.y % 16 == 0 && r.w % 16 == 0 && r.h % 16 == 0);
        assert(r.x + r.w <= 1920 && r.y + r.h <= 1080);
    }

    // H.265 64x64 CTU alignment check
    cfg.codec = VideoCodec::H265;
    RoiManager h265_mgr(cfg);
    auto r265 = h265_mgr.build_roi_config(tracks);
    assert(r265.alignment == 64);
    assert(r265.regions.size() == 8);
    for (const auto& r : r265.regions) {
        assert(r.x % 64 == 0 && r.y % 64 == 0 && r.w % 64 == 0 && r.h % 64 == 0);
    }
    std::printf("[PASS] ROI IoU merge, Top-8 cap, H.264/16 & H.265/64 align, VEPU510 clear\n");
}

void test_fsm_idr_qp_and_rtcp_damping() {
    EdgeVisionConfig cfg;
    cfg.enable_event_bitrate = true;
    cfg.fsm_confirm_frames = 3;
    cfg.fsm_cooldown_sec = 2;
    cfg.idr_min_qp = 28;
    cfg.idr_max_qp = 40;
    EventBitrateFsm fsm(cfg);

    auto d1 = fsm.step(true, 1000000000ULL);
    assert(d1.state == IPC_FSM_IDLE && !d1.force_idr);
    auto d2 = fsm.step(true, 1040000000ULL);
    assert(d2.state == IPC_FSM_IDLE && !d2.force_idr);
    auto d3 = fsm.step(true, 1080000000ULL);
    assert(d3.state == IPC_FSM_ACTIVE && d3.force_idr && d3.idr_min_qp == 28);

    // Cooldown transition
    auto d4 = fsm.step(false, 1120000000ULL);
    assert(d4.state == IPC_FSM_COOLDOWN);
    auto d5 = fsm.step(false, 3500000000ULL);
    assert(d5.state == IPC_FSM_IDLE);

    // RTCP AIMD 2s damping + ROI priority flag
    cfg.enable_rtcp_adapt = true;
    cfg.rtcp_damping_sec = 2;
    cfg.active_bitrate_kbps = 4000;
    RtcpAimdController rtcp(cfg);
    bool preserve = false;
    uint32_t b1 = rtcp.update(4000, 12.0f, 95.0f, 1000000000ULL, &preserve);
    assert(preserve && b1 == 3000);
    // Within 2s damping window, cap must not drop again
    uint32_t b2 = rtcp.update(4000, 25.0f, 120.0f, 2000000000ULL, &preserve);
    assert(preserve && b2 == 3000);
    // After 2s damping window, 20%+ loss cuts aggressively
    uint32_t b3 = rtcp.update(4000, 25.0f, 120.0f, 3100000000ULL, &preserve);
    assert(preserve && b3 < b2);

    // Software pre-encode decimator: 25 -> 5 FPS encodes 5 of 25 frames; force_idr bypasses
    SoftwareFrameDecimator dec;
    int encoded = 0;
    for (int i = 0; i < 25; ++i) {
        if (dec.should_encode(25, 5, false)) ++encoded;
    }
    assert(encoded == 5);
    assert(dec.should_encode(25, 5, true));
    std::printf("[PASS] Event FSM debounce/IDR QP clamp, RTCP 2s damping & SW decimator\n");
}

void test_async_recorder_pool_and_fdatasync() {
    std::string tmp_dir = "/tmp/rk3576_rec_test_" + std::to_string(getpid());
    std::filesystem::remove_all(tmp_dir);

    EdgeVisionConfig cfg;
    cfg.enable_prerecord = true;
    cfg.record_format = RecordFormat::FMP4;
    cfg.record_dir = tmp_dir;
    cfg.record_pool_files = 3;
    cfg.record_file_size_mb = 1;
    cfg.record_fdatasync_sec = 1;
    cfg.record_queue_capacity = 8;

    size_t mirrored = 0;
    AsyncRecorder rec(cfg, [&](const uint8_t*, size_t len) { mirrored += len; });
    assert(rec.start());

    for (int i = 0; i < 40; ++i) {
        EncodedPacket pkt;
        pkt.pts_mono_ns = static_cast<uint64_t>(i) * 40000000ULL;
        pkt.is_idr = (i % 10 == 0);
        pkt.data.assign(512, 0xAB);
        rec.enqueue_nonblocking(std::move(pkt));
    }
    rec.trigger_alarm_flush();
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));
    rec.stop();

    assert(rec.dir_fsync_count() >= 1);
    assert(rec.init_header_sync_count() >= 1);
    assert(rec.fdatasync_count() >= 2);
    assert(mirrored > 0);
    struct stat st {};
    std::string seg0 = tmp_dir + "/seg_000.mp4";
    assert(stat(seg0.c_str(), &st) == 0 && st.st_size == 1024 * 1024);
    ino_t first_inode = st.st_ino;

    // Validate ISO BMFF boxes walk cleanly: ftyp -> moov -> (moof+mdat)* -> free -> EOF
    int fd = open(seg0.c_str(), O_RDONLY);
    assert(fd >= 0);
    uint64_t off = 0;
    int seen_ftyp = 0, seen_moov = 0, seen_moof = 0, seen_mdat = 0, seen_free = 0;
    while (off + 8 <= static_cast<uint64_t>(st.st_size)) {
        uint8_t h[8];
        assert(pread(fd, h, 8, static_cast<off_t>(off)) == 8);
        uint32_t sz = (uint32_t(h[0]) << 24) | (uint32_t(h[1]) << 16) | (uint32_t(h[2]) << 8) | uint32_t(h[3]);
        assert(sz >= 8 && off + sz <= static_cast<uint64_t>(st.st_size));
        if (std::memcmp(h + 4, "ftyp", 4) == 0) seen_ftyp = 1;
        else if (std::memcmp(h + 4, "moov", 4) == 0) seen_moov = 1;
        else if (std::memcmp(h + 4, "moof", 4) == 0) seen_moof++;
        else if (std::memcmp(h + 4, "mdat", 4) == 0) seen_mdat++;
        else if (std::memcmp(h + 4, "free", 4) == 0) seen_free = 1;
        off += sz;
    }
    close(fd);
    assert(off == static_cast<uint64_t>(st.st_size));
    assert(seen_ftyp && seen_moov && seen_moof >= 1 && seen_mdat >= 1 && seen_free);

    // Re-open pool to verify NO O_TRUNC (same inode preserved)
    {
        AsyncRecorder rec2(cfg);
        assert(rec2.start());
        rec2.stop();
        struct stat st2 {};
        assert(stat(seg0.c_str(), &st2) == 0 && st2.st_ino == first_inode && st2.st_size == 1024 * 1024);
    }

    std::filesystem::remove_all(tmp_dir);
    std::printf("[PASS] AsyncRecorder fMP4 ftyp+moov sync, free tail, no O_TRUNC, dir fsync\n");
}

void test_audio_xrun_and_disconnect_degrade() {
    EdgeVisionConfig cfg;
    cfg.enable_audio = true;
    cfg.audio_period_frames = 160;

    auto mock = std::make_unique<MockAudioBackend>();
    auto* raw = mock.get();
    std::atomic<int> seen{0};

    AudioCapture cap(cfg, std::move(mock), [&](const AudioFrame&) { seen.fetch_add(1); });
    cap.start();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    cap.stop();

    assert(raw->prepare_calls() == 2);
    assert(raw->closed());
    assert(cap.xrun_count() == 2);
    assert(cap.silence_frames_emitted() == 2);
    assert(cap.pcm_frames_emitted() == 2);
    assert(cap.mode() == IPC_AUDIO_DEGRADED_VIDEO_ONLY);
    std::printf("[PASS] AudioCapture XRUN prepare+silence & -ENODEV video-only degradation\n");
}

void test_ipc_abi_mismatch_rejected() {
    std::string shm = "/rk3576_abi_test_" + std::to_string(getpid());
    shm_unlink(shm.c_str());

    IpcClient c1;
    assert(c1.open(shm, true));
    c1.close();

    // Corrupt abi_version directly in SHM header
    int fd = shm_open(shm.c_str(), O_RDWR, 0666);
    assert(fd >= 0);
    auto* reg = static_cast<IpcShmRegion*>(
        mmap(nullptr, sizeof(IpcShmRegion), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));
    assert(reg != MAP_FAILED);
    reg->header.abi_version ^= 0xFFU;
    munmap(reg, sizeof(IpcShmRegion));
    close(fd);

    IpcClient c2;
    assert(!c2.open(shm, false));
    shm_unlink(shm.c_str());
    std::printf("[PASS] SHM ABI mismatch strictly rejected\n");
}

} // namespace

int main() {
    test_config_switches();
    test_dmabuf_refcount_and_no_cpu_write();
    test_npu_mailbox_drop_old_keep_new();
    test_roi_merge_cap_align_and_clear();
    test_fsm_idr_qp_and_rtcp_damping();
    test_async_recorder_pool_and_fdatasync();
    test_audio_xrun_and_disconnect_degrade();
    test_ipc_abi_mismatch_rejected();
    std::printf("ALL Project 1 core unit tests PASSED.\n");
    return 0;
}
