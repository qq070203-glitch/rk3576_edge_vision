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
    assert(cfg.enable_prerecord && cfg.enable_audio);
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
        assert(frame);
        auto t0 = std::chrono::steady_clock::now();
        bool pushed = pool_worker.try_push(std::move(frame));
        auto t1 = std::chrono::steady_clock::now();
        assert(pushed);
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
    assert(max_push_us < 10000);
    // 2. Single-slot overwrite dropped stale frames under slow consumer
    assert(st.submitted_frames == 60);
    assert(st.rknn_drop_cnt > 0);
    assert(st.infer_ok_count > 0);
    assert(st.infer_err_count == 0);
    // 3. Both NPU worker cores participated
    assert(st.active_cores == 2);
    assert(st.core_infer_counts[0] > 0 && st.core_infer_counts[1] > 0);
    // 4. Observable CLOCK_MONOTONIC metrics populated
    assert(st.rknn_p99_ms >= 20.0f);
    assert(st.rknn_in_fps > 0.0f);
    // 5. Standardized DetectionResult populated for Step 2.2 ByteTrack
    assert(det.frame_seq > 0 && det.pts_mono_ns == det.frame_seq * 5000000ULL);
    assert(det.src_width == 1920 && det.src_height == 1080);
    assert(det.core_id == 0 || det.core_id == 1);
    assert(det.boxes.size() == 1);
    // 6. Zero DMA-BUF / refcount leak after stop()
    assert(pool.free_count() == pool.capacity());
    assert(pool.total_acquired() == pool.total_reclaimed());
    assert(pool.acquire_exhausted_count() == 0);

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

void test_fsm_event_bitrate_and_decimator() {
    EdgeVisionConfig cfg;
    cfg.enable_event_bitrate = true;
    cfg.fsm_confirm_frames = 3;
    cfg.fsm_cooldown_sec = 2;
    cfg.idr_min_qp = 28;
    cfg.idr_max_qp = 40;
    EventBitrateFsm fsm(cfg);

    auto d1 = fsm.step(true, 1000000000ULL);
    assert(d1.state == IPC_FSM_IDLE && !d1.alarm_triggered);
    auto d2 = fsm.step(true, 1040000000ULL);
    assert(d2.state == IPC_FSM_IDLE && !d2.alarm_triggered);
    auto d3 = fsm.step(true, 1080000000ULL);
    assert(d3.state == IPC_FSM_ACTIVE && d3.alarm_triggered && d3.idr_min_qp == 28);

    // Cooldown transition
    auto d4 = fsm.step(false, 1120000000ULL);
    assert(d4.state == IPC_FSM_COOLDOWN);
    auto d5 = fsm.step(false, 3500000000ULL);
    assert(d5.state == IPC_FSM_IDLE);

    // Software pre-encode decimator: 25 -> 5 FPS encodes 5 of 25 frames; alarm_triggered bypasses
    SoftwareFrameDecimator dec;
    int encoded = 0;
    for (int i = 0; i < 25; ++i) {
        if (dec.should_encode(25, 5, false)) ++encoded;
    }
    assert(encoded == 5);
    assert(dec.should_encode(25, 5, true));
    std::printf("[PASS] Event FSM debounce/alarm trigger & SW decimator\n");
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

void test_ipc_v2_lockfree_rings_and_reconnect() {
    std::string shm = "/rk3576_v2_test_" + std::to_string(getpid());
    shm_unlink(shm.c_str());

    IpcClient c;
    assert(c.open(shm, true));
    auto* reg = c.raw_region();
    assert(reg != nullptr);
    assert(reg->header.abi_version == IPC_SHM_ABI_VERSION);

    // Empty control ring -> -ENOENT
    IpcControlPayload ctrl{};
    assert(c.read_control(&ctrl) == -ENOENT);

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
    assert(c.publish_telemetry(tel));
    assert(ipc_atomic_load_acq_u64(&reg->telemetry_ring.write_seq) == 1ULL);

    IpcAlarmEvent ev{};
    ev.event_id = 42;
    ev.event_type = IPC_ALARM_ROI_INTRUSION;
    ev.record_state = IPC_ALARM_REC_WRITING;
    std::strncpy(ev.prerecord_file, "seg_000.mp4", sizeof(ev.prerecord_file) - 1);
    assert(c.publish_alarm(ev));
    assert(ipc_atomic_load_acq_u64(&reg->alarm_ring.write_seq) == 1ULL);
    assert(c.append_log(IPC_LOG_INFO, "abi v2 log entry"));
    assert(ipc_atomic_load_acq_u64(&reg->log_ring.write_seq) == 1ULL);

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
    assert(c.read_control(&ctrl) == 0);
    assert(ctrl.command_seq == 9 && ctrl.ota_trial_window_sec == 30U);

    // Bounded retries on odd slot_seq -> -EAGAIN
    ipc_atomic_store_rel_u64(&cs.slot_seq, 1ULL);
    assert(c.read_control(&ctrl) == -EAGAIN);
    assert(ipc_atomic_load_acq_u64(&reg->dirty_read_drop_count) == 1ULL);

    // Bounded retries on corrupted CRC -> -EAGAIN
    ipc_atomic_store_rel_u64(&cs.slot_seq, 2ULL);
    cs.crc32 ^= 0xDEADBEEFU;
    assert(c.read_control(&ctrl) == -EAGAIN);
    assert(ipc_atomic_load_acq_u64(&reg->crc_mismatch_count) == IpcClient::kMaxReadRetries);
    assert(ipc_atomic_load_acq_u64(&reg->dirty_read_drop_count) == 2ULL);

    // Reconnect must resume at write_seq + 1
    c.close();
    assert(c.open(shm, true));
    assert(ipc_atomic_load_acq_u64(&c.raw_region()->telemetry_ring.write_seq) == 1ULL);
    tel.seq = 2;
    assert(c.publish_telemetry(tel));
    assert(ipc_atomic_load_acq_u64(&c.raw_region()->telemetry_ring.write_seq) == 2ULL);
    c.close();
    shm_unlink(shm.c_str());
    std::printf("[PASS] IPC v2.0 lock-free rings, bounded control retries & reconnect seq\n");
}

void test_ipc_multithread_log_and_spmc_stress() {
    std::string shm = "/rk3576_mt_test_" + std::to_string(getpid());
    shm_unlink(shm.c_str());

    IpcClient c;
    assert(c.open(shm, true));
    auto* reg = c.raw_region();

    // 3 threads concurrently appending logs via process-local log_mu_
    std::vector<std::thread> loggers;
    for (int t = 0; t < 3; ++t) {
        loggers.emplace_back([&c, t]() {
            for (int i = 0; i < 300; ++i) {
                assert(c.append_log(IPC_LOG_INFO, "t=" + std::to_string(t) + " i=" + std::to_string(i)));
            }
        });
    }
    for (auto& th : loggers) th.join();
    assert(ipc_atomic_load_acq_u64(&reg->log_ring.write_seq) == 900ULL);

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
                assert(tmp.idr_count == tmp.seq * 3ULL);
                assert(tmp.pipeline_ready == 1U);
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
        assert(c.publish_telemetry(p));
    }
    done.store(true, std::memory_order_release);
    r1.join();
    r2.join();
    assert(reader_ok.load() > 0ULL);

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
    assert(frame.dma_fd() == 42);
    assert(frame.hor_stride() == 1920 && frame.ver_stride() == 1080);
    assert(!frame.is_cpu_pixel_write_allowed());

    {
        DmaBufRef r1(&frame);
        assert(frame.ref_count() == 1);
        {
            DmaBufRef r2 = r1;
            assert(frame.ref_count() == 2);
        }
        assert(frame.ref_count() == 1);
        assert(reclaimed_count == 0);
    }
    assert(frame.ref_count() == 0);
    assert(reclaimed_count == 1 && reclaimed_slot == 3);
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
    assert(!consumed && t0.empty() && tracker.consumed_frames() == 0);

    // Feed 5 monotonic frames with a moving target + 1 invalid NaN/zero box
    int stable_id = -1;
    for (uint64_t seq = 1; seq <= 5; ++seq) {
        DetectionBox valid{200.0f + static_cast<float>(seq) * 8.0f, 180.0f, 120.0f, 240.0f, 0.88f, 2};
        DetectionBox invalid_nan{std::numeric_limits<float>::quiet_NaN(), 10.0f, 50.0f, 50.0f, 0.9f, 0};
        DetectionBox invalid_zero{100.0f, 100.0f, 0.0f, 40.0f, 0.9f, 0};
        uint64_t pts = seq * 40000000ULL;

        const auto& tracks = tracker.update(seq, pts, {valid, invalid_nan, invalid_zero}, &consumed);
        assert(consumed);
        assert(tracks.size() == 1);
        assert(tracks[0].class_id == 2);
        assert(tracks[0].pts_mono_ns == pts);
        assert(tracks[0].frame_seq == seq);
        if (stable_id < 0) {
            stable_id = tracks[0].track_id;
        } else {
            assert(tracks[0].track_id == stable_id);
        }

        // Duplicate and out-of-order frame_seq must be skipped without advancing Kalman state
        const auto& dup_tracks = tracker.update(seq, pts, {valid}, &consumed);
        assert(!consumed);
        assert(dup_tracks.size() == 1 && dup_tracks[0].track_id == stable_id);
        if (seq > 1) {
            const auto& old_tracks = tracker.update(seq - 1, pts - 40000000ULL, {}, &consumed);
            assert(!consumed);
            assert(old_tracks.size() == 1 && old_tracks[0].track_id == stable_id);
        }
    }

    assert(tracker.consumed_frames() == 5);
    assert(tracker.skipped_duplicates() >= 6);
    assert(tracker.active_tracks() == 1);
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
    assert(applied && apply_calls == 1);
    assert(!last_pushed.explicit_clear && last_pushed.regions.size() == 1);
    assert(last_pushed.regions[0].x >= 0 && last_pushed.regions[0].y >= 0);
    assert(last_pushed.regions[0].w > 0 && last_pushed.regions[0].h > 0);
    assert(last_pushed.regions[0].x + last_pushed.regions[0].w <= 1920);
    assert(last_pushed.regions[0].y + last_pushed.regions[0].h <= 1080);

    // 2. Minimum update interval throttling (only 30 ms elapsed, even with large move)
    TrackedObject moved = oob_track;
    moved.x = 200.0f;
    moved.y = 100.0f;
    applied = ctrl.evaluate_and_apply({moved}, 640, 360, 1030 * kMs, 1020 * kMs, mock_apply);
    assert(!applied && apply_calls == 1);
    assert(ctrl.stats().roi_throttled_total == 1);

    // 3. Past interval (120 ms), tiny jitter within deadband -> throttled
    TrackedObject tiny_jitter = oob_track;
    tiny_jitter.x = -19.0f;
    applied = ctrl.evaluate_and_apply({tiny_jitter}, 640, 360, 1120 * kMs, 1110 * kMs, mock_apply);
    assert(!applied && apply_calls == 1);
    assert(ctrl.stats().roi_throttled_total == 2);

    // 4. Past interval + meaningful move -> applied
    applied = ctrl.evaluate_and_apply({moved}, 640, 360, 1150 * kMs, 1140 * kMs, mock_apply);
    assert(applied && apply_calls == 2);
    assert(ctrl.stats().roi_updates_total == 2);

    // 5. Apply error increments roi_apply_err_cnt without corrupting last_applied_roi
    inject_fail = true;
    TrackedObject moved2 = moved;
    moved2.x = 350.0f;
    applied = ctrl.evaluate_and_apply({moved2}, 640, 360, 1300 * kMs, 1290 * kMs, mock_apply);
    assert(!applied && apply_calls == 3);
    assert(ctrl.stats().roi_apply_err_cnt == 1);
    inject_fail = false;

    // 6. Stale detection timeout (>= 500 ms) immediately triggers explicit_clear fallback
    applied = ctrl.evaluate_and_apply({moved}, 640, 360, 1850 * kMs, 1300 * kMs, mock_apply);
    assert(applied && apply_calls == 4);
    assert(last_pushed.explicit_clear && last_pushed.regions.empty());

    // 7. Subsequent empty/stale frames do NOT re-push duplicate clear
    applied = ctrl.evaluate_and_apply({}, 640, 360, 1900 * kMs, 1300 * kMs, mock_apply);
    assert(!applied && apply_calls == 4);
    assert(ctrl.stats().roi_throttled_total == 3);

    // 8. Re-acquire target, then immediate empty tracks -> immediate clear (bypasses min interval)
    applied = ctrl.evaluate_and_apply({moved}, 640, 360, 2000 * kMs, 1990 * kMs, mock_apply);
    assert(applied && !last_pushed.explicit_clear);
    applied = ctrl.evaluate_and_apply({}, 640, 360, 2020 * kMs, 2010 * kMs, mock_apply);
    assert(applied && last_pushed.explicit_clear && last_pushed.regions.empty());

    std::printf("[PASS] RoiController mapping/clip, deadband/interval throttle, err_cnt & stale/empty clear\n");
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
    test_audio_xrun_and_disconnect_degrade();
    test_ipc_abi_mismatch_rejected();
    test_ipc_v2_lockfree_rings_and_reconnect();
    test_ipc_multithread_log_and_spmc_stress();
    std::printf("ALL Project 1 core unit tests PASSED.\n");
    return 0;
}
