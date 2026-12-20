#ifndef RK3576_EDGE_VISION_LATENCY_TRACKER_HPP_
#define RK3576_EDGE_VISION_LATENCY_TRACKER_HPP_

#include "ipc_schema.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

namespace edge_vision {

class RollingLatency {
public:
    explicit RollingLatency(size_t window = 128) : max_window_(window) {
        samples_.reserve(window);
    }

    void record(uint32_t us) {
        last_ = us;
        if (samples_.size() < max_window_) {
            samples_.push_back(us);
        } else {
            samples_[cursor_] = us;
            cursor_ = (cursor_ + 1) % max_window_;
        }
    }

    IpcNodeLatency snapshot() const {
        IpcNodeLatency out{};
        out.last_us = last_;
        if (samples_.empty()) return out;
        std::vector<uint32_t> tmp = samples_;
        std::sort(tmp.begin(), tmp.end());
        auto pct = [&](double p) -> uint32_t {
            size_t idx = static_cast<size_t>(p * static_cast<double>(tmp.size() - 1));
            return tmp[std::min(idx, tmp.size() - 1)];
        };
        out.p50_us = pct(0.50);
        out.p95_us = pct(0.95);
        out.p99_us = pct(0.99);
        return out;
    }

private:
    size_t max_window_;
    size_t cursor_ = 0;
    uint32_t last_ = 0;
    std::vector<uint32_t> samples_;
};

class FiveNodeLatencyTracker {
public:
    RollingLatency capture;
    RollingLatency preprocess;
    RollingLatency encode;
    RollingLatency npu;
    RollingLatency stream;
    RollingLatency e2e;
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_LATENCY_TRACKER_HPP_
