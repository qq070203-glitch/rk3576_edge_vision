#ifndef RK3576_EDGE_VISION_IPC_CLIENT_HPP_
#define RK3576_EDGE_VISION_IPC_CLIENT_HPP_

#include "ipc_schema.h"

#include <cstdint>
#include <string>

namespace edge_vision {

class IpcClient {
public:
    IpcClient() = default;
    ~IpcClient();

    IpcClient(const IpcClient&) = delete;
    IpcClient& operator=(const IpcClient&) = delete;

    // Creates SHM if absent, otherwise attaches and strictly validates header
    // (magic, abi_version, struct_size, header_crc32). Returns false on mismatch.
    bool open(const std::string& shm_name, bool allow_create = true);
    void close();

    bool publish_telemetry(const IpcTelemetryPayload& payload, uint32_t timeout_ms = 200);
    bool read_control(IpcControlPayload* out) const;
    void append_log(IpcLogLevel level, const std::string& msg);
    void push_prerecord_bytes(const uint8_t* data, size_t len);

    bool is_open() const { return region_ != nullptr; }
    const std::string& shm_name() const { return shm_name_; }

private:
    int init_robust_mutex(pthread_mutex_t* mtx);
    int lock_robust_timed(pthread_mutex_t* mtx, uint32_t timeout_ms, bool is_control);
    void recover_dirty_slot(bool is_control);

    std::string shm_name_;
    int fd_ = -1;
    IpcShmRegion* region_ = nullptr;
};

} // namespace edge_vision

#endif // RK3576_EDGE_VISION_IPC_CLIENT_HPP_
