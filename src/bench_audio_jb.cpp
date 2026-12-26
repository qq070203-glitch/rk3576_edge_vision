#include "audio_jitter_buffer.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

namespace {

using edge_vision::AudioJitterBuffer;
using edge_vision::AudioJitterConfig;
using edge_vision::AudioJitterOutput;
using edge_vision::AudioJitterPacket;
using edge_vision::AudioJitterStats;

struct SimPacket {
    uint16_t seq = 0;
    uint64_t send_ns = 0;
    uint64_t arrival_ns = 0;
};

struct ScenarioResult {
    std::string name;
    std::string mode;
    uint32_t total_sent = 0;
    uint64_t popped = 0;
    uint64_t reordered = 0;
    uint64_t late = 0;
    uint64_t lost = 0;
    uint64_t underruns = 0;
    uint64_t plc_frames = 0;
    uint64_t silence_frames = 0;
    uint64_t active_popped = 0;
    uint64_t active_plc_frames = 0;
    uint64_t active_silence_frames = 0;
    double active_stall_rate_pct = 0.0;
    uint64_t pts_regressions = 0;
    uint64_t reallocs = 0;
    size_t final_target_depth = 0;
    float jitter_ms = 0.0f;
    float loss_pct = 0.0f;
    double stall_rate_pct = 0.0;
    double out_pts_jitter_ms = 0.0;
    double avg_buf_delay_ms = 0.0;
};

std::vector<SimPacket> generate_trace(uint32_t count,
                                      uint32_t seed,
                                      double loss_prob,
                                      double reorder_prob,
                                      double jitter_ms,
                                      bool burst_phase) {
    constexpr uint64_t kFrameNs = 20000000ULL;
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> uni(0.0, 1.0);
    std::uniform_real_distribution<double> jit_norm(-jitter_ms, jitter_ms);
    std::uniform_real_distribution<double> jit_burst(-60.0, 60.0);

    std::vector<SimPacket> out;
    out.reserve(count);
    for (uint32_t i = 0; i < count; ++i) {
        if (uni(rng) < loss_prob) continue;
        const uint64_t send_ns = static_cast<uint64_t>(i + 1U) * kFrameNs;
        double d_ms = jit_norm(rng);
        if (burst_phase && i >= 150 && i < 400) {
            d_ms = jit_burst(rng);
        }
        // Reorder pushes arrival back by 1-2 frame periods so it arrives behind next seq.
        if (uni(rng) < reorder_prob) {
            d_ms += 25.0 + 15.0 * uni(rng);
        }
        int64_t delta_ns = static_cast<int64_t>(std::llround(d_ms * 1e6));
        int64_t arr = static_cast<int64_t>(send_ns) + delta_ns;
        if (arr < static_cast<int64_t>(kFrameNs)) arr = static_cast<int64_t>(kFrameNs);
        out.push_back(SimPacket{static_cast<uint16_t>(i), send_ns, static_cast<uint64_t>(arr)});
    }
    std::sort(out.begin(), out.end(), [](const SimPacket& a, const SimPacket& b) {
        return a.arrival_ns < b.arrival_ns;
    });
    return out;
}

uint64_t mono_now_ns() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

struct UdpWireHeader {
    uint16_t seq;
    uint16_t samples;
    uint64_t send_rel_ns;
};

std::vector<SimPacket> capture_udp_netem_trace(uint32_t count, uint16_t port) {
    constexpr uint64_t kFrameNs = 20000000ULL;
    constexpr uint32_t kSamples = 320U;
    constexpr size_t kPktBytes = sizeof(UdpWireHeader) + kSamples * sizeof(int16_t);

    int rx_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    int tx_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (rx_fd < 0 || tx_fd < 0) {
        std::perror("[bench_audio_jb] socket");
        if (rx_fd >= 0) ::close(rx_fd);
        if (tx_fd >= 0) ::close(tx_fd);
        return {};
    }
    int reuse = 1;
    ::setsockopt(rx_fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    struct timeval tv {};
    tv.tv_sec = 0;
    tv.tv_usec = 100000; // 100 ms poll timeout
    ::setsockopt(rx_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in addr {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::bind(rx_fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::perror("[bench_audio_jb] bind");
        ::close(rx_fd);
        ::close(tx_fd);
        return {};
    }

    const uint64_t t0_ns = mono_now_ns();
    std::atomic<bool> tx_done{false};
    std::vector<SimPacket> out;
    out.reserve(count);

    std::thread sender([&]() {
        std::vector<uint8_t> buf(kPktBytes, 0);
        for (uint32_t i = 0; i < count; ++i) {
            const uint64_t target_ns = t0_ns + static_cast<uint64_t>(i + 1U) * kFrameNs;
            struct timespec ts {};
            ts.tv_sec = static_cast<time_t>(target_ns / 1000000000ULL);
            ts.tv_nsec = static_cast<long>(target_ns % 1000000000ULL);
            while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {}

            UdpWireHeader hdr{};
            hdr.seq = static_cast<uint16_t>(i);
            hdr.samples = static_cast<uint16_t>(kSamples);
            hdr.send_rel_ns = mono_now_ns() - t0_ns;
            std::memcpy(buf.data(), &hdr, sizeof(hdr));
            (void)::sendto(tx_fd, buf.data(), buf.size(), 0,
                           reinterpret_cast<const struct sockaddr*>(&addr), sizeof(addr));
        }
        tx_done.store(true, std::memory_order_release);
    });

    std::vector<uint8_t> rx_buf(kPktBytes);
    uint64_t done_at_ns = 0;
    while (true) {
        const ssize_t n = ::recvfrom(rx_fd, rx_buf.data(), rx_buf.size(), 0, nullptr, nullptr);
        const uint64_t now_ns = mono_now_ns();
        if (n >= static_cast<ssize_t>(sizeof(UdpWireHeader))) {
            UdpWireHeader hdr{};
            std::memcpy(&hdr, rx_buf.data(), sizeof(hdr));
            out.push_back(SimPacket{hdr.seq, hdr.send_rel_ns, now_ns - t0_ns});
        }
        if (tx_done.load(std::memory_order_acquire)) {
            if (done_at_ns == 0ULL) done_at_ns = now_ns;
            else if (now_ns - done_at_ns > 400000000ULL) break; // 400 ms drain window
        }
    }

    sender.join();
    ::close(tx_fd);
    ::close(rx_fd);
    return out;
}

ScenarioResult run_scenario(const std::string& name,
                            const std::string& mode,
                            const AudioJitterConfig& cfg,
                            const std::vector<SimPacket>& trace,
                            uint32_t total_sent) {
    constexpr uint64_t kFrameNs = 20000000ULL;
    AudioJitterBuffer jb(cfg);
    std::vector<int16_t> sine(cfg.frame_samples, 0);
    for (uint32_t i = 0; i < cfg.frame_samples; ++i) {
        sine[i] = static_cast<int16_t>(std::llround(12000.0 * std::sin(2.0 * 3.141592653589793 * 440.0 * i / cfg.sample_rate)));
    }
    AudioJitterOutput out;
    out.pcm.reserve(cfg.frame_samples);

    size_t idx = 0;
    uint64_t playout_clock = kFrameNs;
    const uint64_t tail_ns = trace.empty() ? 0ULL : (trace.back().arrival_ns + static_cast<uint64_t>(cfg.max_depth_frames + 4U) * kFrameNs);
    const uint64_t end_clock = std::max(static_cast<uint64_t>(total_sent + cfg.max_depth_frames + 4U) * kFrameNs, tail_ns);
    uint64_t prev_pts = 0;
    double max_pts_dev_ms = 0.0;
    uint64_t depth_sum = 0;
    uint64_t depth_samples = 0;
    // Track per-tick flags to measure steady-state [first_real_pkt, last_real_pkt]
    // excluding initial prebuffer warmup and post-EOS tail-drain silence.
    std::vector<uint8_t> frame_kind; // 0=real, 1=plc, 2=silence
    frame_kind.reserve(total_sent + cfg.max_depth_frames + 8U);

    while (playout_clock <= end_clock) {
        while (idx < trace.size() && trace[idx].arrival_ns <= playout_clock) {
            AudioJitterPacket pkt;
            pkt.seq = trace[idx].seq;
            pkt.arrival_mono_ns = trace[idx].arrival_ns;
            pkt.sender_ts_ns = trace[idx].send_ns;
            pkt.pcm = sine.data();
            pkt.frame_samples = cfg.frame_samples;
            jb.push(pkt);
            ++idx;
        }
        if (jb.pop(playout_clock, &out)) {
            if (prev_pts > 0ULL) {
                const double gap_ms = static_cast<double>(out.pts_mono_ns - prev_pts) / 1e6;
                const double dev_ms = std::fabs(gap_ms - 20.0);
                if (dev_ms > max_pts_dev_ms) max_pts_dev_ms = dev_ms;
            }
            prev_pts = out.pts_mono_ns;
            const AudioJitterStats cur = jb.stats();
            depth_sum += cur.target_depth_frames;
            ++depth_samples;
            frame_kind.push_back(out.is_concealed ? (out.is_silence ? 2U : 1U) : 0U);
        }
        playout_clock += kFrameNs;
    }

    size_t first_real = frame_kind.size();
    size_t last_real = 0;
    for (size_t i = 0; i < frame_kind.size(); ++i) {
        if (frame_kind[i] == 0U) {
            if (first_real == frame_kind.size()) first_real = i;
            last_real = i;
        }
    }
    uint64_t active_popped = 0, active_plc = 0, active_sil = 0;
    if (first_real < frame_kind.size() && last_real >= first_real) {
        for (size_t i = first_real; i <= last_real; ++i) {
            ++active_popped;
            if (frame_kind[i] == 1U) ++active_plc;
            else if (frame_kind[i] == 2U) ++active_sil;
        }
    }

    const AudioJitterStats st = jb.stats();
    ScenarioResult res;
    res.name = name;
    res.mode = mode;
    res.total_sent = total_sent;
    res.popped = st.frames_popped;
    res.reordered = st.packets_reordered;
    res.late = st.packets_late;
    res.lost = st.packets_lost;
    res.underruns = st.underrun_events;
    res.plc_frames = st.plc_frames;
    res.silence_frames = st.silence_frames;
    res.active_popped = active_popped;
    res.active_plc_frames = active_plc;
    res.active_silence_frames = active_sil;
    res.active_stall_rate_pct = (active_popped > 0ULL)
                                    ? (static_cast<double>(active_sil) * 100.0 /
                                       static_cast<double>(active_popped))
                                    : 0.0;
    res.pts_regressions = st.pts_regressions;
    res.reallocs = st.pcm_buffer_reallocs;
    res.final_target_depth = st.target_depth_frames;
    res.jitter_ms = st.audio_udp_jitter_ms;
    res.loss_pct = st.audio_udp_loss_pct;
    // Effective stall rate counts frames that fell all the way to pure silence (beyond PLC)
    // as well as overall underrun fraction for transparency.
    res.stall_rate_pct = (st.frames_popped > 0ULL)
                             ? (static_cast<double>(st.silence_frames) * 100.0 /
                                static_cast<double>(st.frames_popped))
                             : 0.0;
    res.out_pts_jitter_ms = max_pts_dev_ms;
    res.avg_buf_delay_ms = (depth_samples > 0ULL)
                               ? (static_cast<double>(depth_sum) * 20.0 / static_cast<double>(depth_samples))
                               : 0.0;
    return res;
}

} // namespace

int main(int argc, char** argv) {
    std::string csv_path;
    std::string scenario_name = "netem_udp_lo";
    bool udp_netem = false;
    bool append_csv = false;
    uint16_t udp_port = 19550;
    uint32_t frames = 600; // 12 s simulated audio @ 50 Hz
    uint32_t seed = 20261224U;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--csv" && i + 1 < argc) csv_path = argv[++i];
        else if (a == "--frames" && i + 1 < argc) frames = static_cast<uint32_t>(std::stoul(argv[++i]));
        else if (a == "--seed" && i + 1 < argc) seed = static_cast<uint32_t>(std::stoul(argv[++i]));
        else if (a == "--udp-netem") udp_netem = true;
        else if (a == "--scenario" && i + 1 < argc) scenario_name = argv[++i];
        else if (a == "--port" && i + 1 < argc) udp_port = static_cast<uint16_t>(std::stoul(argv[++i]));
        else if (a == "--append") append_csv = true;
    }

    auto write_csv_header = [](std::ofstream& out) {
        out << "scope,scenario,mode,sent,popped,reordered,late,lost,underruns,plc_frames,"
               "silence_frames,stall_rate_pct,active_popped,active_plc_frames,active_silence_frames,"
               "active_stall_rate_pct,jitter_ms,loss_pct,out_pts_jitter_ms,"
               "avg_buf_delay_ms,final_target_depth,pts_regressions,reallocs\n";
    };

    std::ofstream csv;
    if (!csv_path.empty()) {
        bool need_header = true;
        if (append_csv) {
            std::ifstream check(csv_path);
            need_header = !(check.good() && check.peek() != std::ifstream::traits_type::eof());
            csv.open(csv_path, std::ios::app);
        } else {
            csv.open(csv_path);
        }
        if (csv.is_open() && need_header) {
            write_csv_header(csv);
        }
    }

    auto emit_pair = [&](const char* scope, const std::string& name, const std::vector<SimPacket>& trace) {
        for (int m = 0; m < 2; ++m) {
            AudioJitterConfig cfg;
            cfg.sample_rate = 16000;
            cfg.channels = 1;
            cfg.frame_samples = 320;
            cfg.enable_plc = true;
            cfg.max_plc_frames = 3;
            cfg.fade_samples = 64;
            if (m == 0) {
                // Fixed baseline watermark (2 frames = 40 ms).
                cfg.min_depth_frames = 2;
                cfg.initial_depth_frames = 2;
                cfg.max_depth_frames = 2;
                cfg.reorder_window_frames = 16;
            } else {
                // Adaptive dynamic watermark (2..12 frames = 40..240 ms).
                cfg.min_depth_frames = 2;
                cfg.initial_depth_frames = 3;
                cfg.max_depth_frames = 12;
                cfg.reorder_window_frames = 16;
            }
            const ScenarioResult r = run_scenario(name, m == 0 ? "fixed_2f" : "adaptive", cfg, trace, frames);
            std::printf("  %-32s %-8s popped=%lu reord=%lu late=%lu lost=%lu plc=%lu sil=%lu stall=%.2f%% active_sil=%lu(%.2f%%) jit=%.2fms loss=%.2f%% out_jit=%.3fms avg_dly=%.1fms target=%zu pts_reg=%lu realloc=%lu\n",
                        r.name.c_str(), r.mode.c_str(),
                        static_cast<unsigned long>(r.popped),
                        static_cast<unsigned long>(r.reordered),
                        static_cast<unsigned long>(r.late),
                        static_cast<unsigned long>(r.lost),
                        static_cast<unsigned long>(r.plc_frames),
                        static_cast<unsigned long>(r.silence_frames),
                        r.stall_rate_pct,
                        static_cast<unsigned long>(r.active_silence_frames),
                        r.active_stall_rate_pct,
                        r.jitter_ms,
                        r.loss_pct,
                        r.out_pts_jitter_ms,
                        r.avg_buf_delay_ms,
                        r.final_target_depth,
                        static_cast<unsigned long>(r.pts_regressions),
                        static_cast<unsigned long>(r.reallocs));
            if (csv.is_open()) {
                csv << scope << "," << r.name << "," << r.mode << "," << r.total_sent << ","
                    << r.popped << "," << r.reordered << "," << r.late << "," << r.lost << ","
                    << r.underruns << "," << r.plc_frames << "," << r.silence_frames << ","
                    << r.stall_rate_pct << "," << r.active_popped << "," << r.active_plc_frames << ","
                    << r.active_silence_frames << "," << r.active_stall_rate_pct << ","
                    << r.jitter_ms << "," << r.loss_pct << ","
                    << r.out_pts_jitter_ms << "," << r.avg_buf_delay_ms << ","
                    << r.final_target_depth << "," << r.pts_regressions << "," << r.reallocs << "\n";
            }
        }
    };

    if (udp_netem) {
        std::printf("[bench_audio_jb] REAL KERNEL UDP LOOPBACK (tc netem), scenario=%s frames=%u (%.1fs) port=%u\n",
                    scenario_name.c_str(), frames, static_cast<double>(frames) * 0.02, udp_port);
        const auto trace = capture_udp_netem_trace(frames, udp_port);
        std::printf("[bench_audio_jb] received %zu / %u UDP datagrams over kernel loopback\n",
                    trace.size(), frames);
        emit_pair("kernel_tc_netem_udp_lo", scenario_name, trace);
        if (csv.is_open()) {
            csv.flush();
            std::printf("[bench_audio_jb] CSV written to %s\n", csv_path.c_str());
        }
        return 0;
    }

    struct Spec {
        const char* name;
        double loss;
        double reorder;
        double jitter_ms;
        bool burst;
    };
    const Spec specs[] = {
        {"clean_lan", 0.00, 0.00, 2.0, false},
        {"reorder_10pct", 0.00, 0.10, 8.0, false},
        {"weak_5loss_10reorder_30jit", 0.05, 0.10, 30.0, false},
        {"burst_jitter_20_to_60ms", 0.03, 0.08, 20.0, true},
    };

    std::printf("[bench_audio_jb] LINK/BUFFER SIMULATION ONLY (not public internet E2E), frames=%u (%.1fs) seed=%u\n",
                frames, static_cast<double>(frames) * 0.02, seed);
    for (const auto& sp : specs) {
        const auto trace = generate_trace(frames, seed, sp.loss, sp.reorder, sp.jitter_ms, sp.burst);
        emit_pair("link_buffer_sim", sp.name, trace);
    }
    if (csv.is_open()) {
        csv.flush();
        std::printf("[bench_audio_jb] CSV written to %s\n", csv_path.c_str());
    }
    return 0;
}
