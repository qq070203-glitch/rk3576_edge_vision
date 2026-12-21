#ifndef RK3576_EDGE_VISION_IPC_CLIENT_HPP_
#define RK3576_EDGE_VISION_IPC_CLIENT_HPP_

#include "ipc_schema.h"

#include <cstdint>
#include <mutex>
#include <string>

namespace edge_vision {

class IpcClient {
public:
    static constexpr uint32_t kMaxReadRetries = 3U;

    IpcClient() = default;
    ~IpcClient();

    IpcClient(const IpcClient&) = delete;
    IpcClient& operator=(const IpcClient&) = delete;

    // Creates SHM if absent, otherwise attaches and strictly validates ABI v2.0 header
    // (magic, abi_version, struct_size, header_crc32) WITHOUT resetting write_seq.
    bool open(const std::string& shm_name, bool allow_create = true);
    void close();

    // Lock-free SPMC single-writer publishers (ARM64 odd -> fence_rel -> body -> even(rel) -> write_seq(rel)).
    bool publish_telemetry(const IpcTelemetryPayload& payload);
    bool publish_alarm(const IpcAlarmEvent& event);
    bool append_log(IpcLogLevel level, const std::string& msg);

    // Bounded-retry anti-tearing read on control_ring (written solely by edge_daemon).
    // Returns 0 on success, -ENOENT if empty, -EAGAIN after kMaxReadRetries failures, -EINVAL on bad args.
    int read_control(IpcControlPayload* out) const;

    bool is_open() const { return region_ != nullptr; }
    const std::string& shm_name() const { return shm_name_; }
    IpcShmRegion* raw_region() const { return region_; }

private:
    std::string shm_name_;
    int fd_ = -1;
    IpcShmRegion* region_ = nullptr;

    // Process-local serialization guaranteeing strict single-writer SHM invariant
    // even when multiple worker threads emit logs or alarm events concurrently.
    mutable std::mutex log_mu_;
    mutable std::mutex alarm_mu_;
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_IPC_CLIENT_HPP_
