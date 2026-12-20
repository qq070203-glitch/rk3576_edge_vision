#include "ipc_client.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

namespace edge_vision {

namespace {
uint64_t mono_ns() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}
} // namespace

IpcClient::~IpcClient() {
    close();
}

int IpcClient::init_robust_mutex(pthread_mutex_t* mtx) {
    pthread_mutexattr_t attr;
    int rc = pthread_mutexattr_init(&attr);
    if (rc != 0) return rc;
    pthread_mutexattr_setpshared(&attr, PTHREAD_PROCESS_SHARED);
    pthread_mutexattr_setrobust(&attr, PTHREAD_MUTEX_ROBUST);
    rc = pthread_mutex_init(mtx, &attr);
    pthread_mutexattr_destroy(&attr);
    return rc;
}

bool IpcClient::open(const std::string& shm_name, bool allow_create) {
    close();
    shm_name_ = shm_name;

    bool created = false;
    int fd = -1;
    if (allow_create) {
        fd = shm_open(shm_name.c_str(), O_RDWR | O_CREAT | O_EXCL, 0666);
        if (fd >= 0) {
            created = true;
        } else if (errno == EEXIST) {
            fd = shm_open(shm_name.c_str(), O_RDWR, 0666);
        }
    } else {
        fd = shm_open(shm_name.c_str(), O_RDWR, 0666);
    }

    if (fd < 0) {
        std::fprintf(stderr, "[ipc] ERROR: shm_open(%s) failed: %s\n",
                     shm_name.c_str(), std::strerror(errno));
        return false;
    }

    if (created) {
        if (ftruncate(fd, static_cast<off_t>(sizeof(IpcShmRegion))) != 0) {
            std::fprintf(stderr, "[ipc] ERROR: ftruncate failed: %s\n", std::strerror(errno));
            ::close(fd);
            shm_unlink(shm_name.c_str());
            return false;
        }
    } else {
        struct stat st {};
        if (fstat(fd, &st) != 0 || static_cast<size_t>(st.st_size) != sizeof(IpcShmRegion)) {
            std::fprintf(stderr,
                         "[ipc] FATAL: SHM size mismatch (got=%lld expected=%zu); refusing to map\n",
                         static_cast<long long>(st.st_size), sizeof(IpcShmRegion));
            ::close(fd);
            return false;
        }
    }

    void* addr = mmap(nullptr, sizeof(IpcShmRegion), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (addr == MAP_FAILED) {
        std::fprintf(stderr, "[ipc] ERROR: mmap failed: %s\n", std::strerror(errno));
        ::close(fd);
        return false;
    }

    region_ = static_cast<IpcShmRegion*>(addr);
    fd_ = fd;

    if (created) {
        std::memset(static_cast<void*>(region_), 0, sizeof(IpcShmRegion));
        region_->header.magic = IPC_SHM_MAGIC;
        region_->header.abi_version = IPC_SHM_ABI_VERSION;
        region_->header.struct_size = static_cast<uint32_t>(sizeof(IpcShmRegion));
        region_->header.created_mono_ns = mono_ns();
        region_->header.header_crc32 = ipc_header_compute_crc(&region_->header);
        region_->prerecord_ring.capacity = IPC_PRERECORD_CAPACITY;
        init_robust_mutex(&region_->telemetry_mutex);
        init_robust_mutex(&region_->control_mutex);
        ipc_atomic_store_rel_u32(&region_->active_telemetry_idx, 0);
        ipc_atomic_store_rel_u32(&region_->active_control_idx, 0);
        ipc_atomic_store_rel_u32(&region_->header.initialized, 1);
    } else {
        // Wait briefly if creator is still initializing
        for (int i = 0; i < 50 && ipc_atomic_load_acq_u32(&region_->header.initialized) == 0; ++i) {
            usleep(1000);
        }
        int vrc = ipc_header_validate(&region_->header, sizeof(IpcShmRegion));
        if (vrc != 0) {
            std::fprintf(stderr,
                         "[ipc] FATAL: SHM header ABI validation failed (rc=%d, magic=0x%x, abi=0x%x, size=%u expected=%zu)\n",
                         vrc, region_->header.magic, region_->header.abi_version,
                         region_->header.struct_size, sizeof(IpcShmRegion));
            close();
            return false;
        }
    }

    return true;
}

void IpcClient::close() {
    if (region_) {
        munmap(region_, sizeof(IpcShmRegion));
        region_ = nullptr;
    }
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

void IpcClient::recover_dirty_slot(bool is_control) {
    if (!is_control) {
        uint32_t v0 = (ipc_atomic_load_acq_u32(&region_->telemetry_slots[0].commit_magic) == IPC_COMMIT_MAGIC_VALID) &&
                      (region_->telemetry_slots[0].crc32 == ipc_telemetry_crc(&region_->telemetry_slots[0].payload));
        uint32_t v1 = (ipc_atomic_load_acq_u32(&region_->telemetry_slots[1].commit_magic) == IPC_COMMIT_MAGIC_VALID) &&
                      (region_->telemetry_slots[1].crc32 == ipc_telemetry_crc(&region_->telemetry_slots[1].payload));
        if (!v0 && v1) {
            region_->telemetry_slots[0].payload = region_->telemetry_slots[1].payload;
            region_->telemetry_slots[0].crc32 = region_->telemetry_slots[1].crc32;
            ipc_atomic_store_rel_u32(&region_->telemetry_slots[0].commit_magic, IPC_COMMIT_MAGIC_VALID);
            ipc_atomic_store_rel_u32(&region_->active_telemetry_idx, 1);
            ipc_atomic_fetch_add_u64(&region_->dirty_rollback_count, 1);
        } else if (v0 && !v1) {
            region_->telemetry_slots[1].payload = region_->telemetry_slots[0].payload;
            region_->telemetry_slots[1].crc32 = region_->telemetry_slots[0].crc32;
            ipc_atomic_store_rel_u32(&region_->telemetry_slots[1].commit_magic, IPC_COMMIT_MAGIC_VALID);
            ipc_atomic_store_rel_u32(&region_->active_telemetry_idx, 0);
            ipc_atomic_fetch_add_u64(&region_->dirty_rollback_count, 1);
        } else if (!v0 && !v1) {
            std::memset(&region_->telemetry_slots[0].payload, 0, sizeof(IpcTelemetryPayload));
            std::memset(&region_->telemetry_slots[1].payload, 0, sizeof(IpcTelemetryPayload));
            ipc_atomic_store_rel_u32(&region_->telemetry_slots[0].commit_magic, IPC_COMMIT_MAGIC_EMPTY);
            ipc_atomic_store_rel_u32(&region_->telemetry_slots[1].commit_magic, IPC_COMMIT_MAGIC_EMPTY);
            ipc_atomic_fetch_add_u64(&region_->dirty_rollback_count, 1);
        }
    } else {
        uint32_t v0 = (ipc_atomic_load_acq_u32(&region_->control_slots[0].commit_magic) == IPC_COMMIT_MAGIC_VALID) &&
                      (region_->control_slots[0].crc32 == ipc_control_crc(&region_->control_slots[0].payload));
        uint32_t v1 = (ipc_atomic_load_acq_u32(&region_->control_slots[1].commit_magic) == IPC_COMMIT_MAGIC_VALID) &&
                      (region_->control_slots[1].crc32 == ipc_control_crc(&region_->control_slots[1].payload));
        if (!v0 && v1) {
            region_->control_slots[0].payload = region_->control_slots[1].payload;
            region_->control_slots[0].crc32 = region_->control_slots[1].crc32;
            ipc_atomic_store_rel_u32(&region_->control_slots[0].commit_magic, IPC_COMMIT_MAGIC_VALID);
            ipc_atomic_store_rel_u32(&region_->active_control_idx, 1);
            ipc_atomic_fetch_add_u64(&region_->dirty_rollback_count, 1);
        } else if (v0 && !v1) {
            region_->control_slots[1].payload = region_->control_slots[0].payload;
            region_->control_slots[1].crc32 = region_->control_slots[0].crc32;
            ipc_atomic_store_rel_u32(&region_->control_slots[1].commit_magic, IPC_COMMIT_MAGIC_VALID);
            ipc_atomic_store_rel_u32(&region_->active_control_idx, 0);
            ipc_atomic_fetch_add_u64(&region_->dirty_rollback_count, 1);
        }
    }
}

int IpcClient::lock_robust_timed(pthread_mutex_t* mtx, uint32_t timeout_ms, bool is_control) {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts.tv_sec += static_cast<time_t>(timeout_ms / 1000);
    ts.tv_nsec += static_cast<long>((timeout_ms % 1000) * 1000000L);
    if (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec += 1;
        ts.tv_nsec -= 1000000000L;
    }

    int rc = pthread_mutex_clocklock(mtx, CLOCK_MONOTONIC, &ts);
    if (rc == EOWNERDEAD) {
        // Check & rollback dirty slot BEFORE pthread_mutex_consistent()
        recover_dirty_slot(is_control);
        pthread_mutex_consistent(mtx);
        return 0;
    }
    if (rc == ETIMEDOUT) {
        ipc_atomic_fetch_add_u64(&region_->mutex_timeout_count, 1);
    }
    return rc;
}

bool IpcClient::publish_telemetry(const IpcTelemetryPayload& payload, uint32_t timeout_ms) {
    if (!region_) return false;
    if (lock_robust_timed(&region_->telemetry_mutex, timeout_ms, false) != 0) {
        return false;
    }

    uint32_t cur = ipc_atomic_load_acq_u32(&region_->active_telemetry_idx) & 1U;
    uint32_t nxt = cur ^ 1U;
    IpcTelemetrySlot* slot = &region_->telemetry_slots[nxt];

    ipc_atomic_store_rel_u32(&slot->commit_magic, IPC_COMMIT_MAGIC_DIRTY);
    slot->payload = payload;
    slot->crc32 = ipc_telemetry_crc(&slot->payload);
    ipc_atomic_store_rel_u32(&slot->commit_magic, IPC_COMMIT_MAGIC_VALID);
    ipc_atomic_store_rel_u32(&region_->active_telemetry_idx, nxt);

    pthread_mutex_unlock(&region_->telemetry_mutex);
    return true;
}

bool IpcClient::read_control(IpcControlPayload* out) const {
    if (!region_ || !out) return false;
    uint32_t idx = ipc_atomic_load_acq_u32(&region_->active_control_idx) & 1U;
    for (int attempt = 0; attempt < 2; ++attempt) {
        const IpcControlSlot* s = &region_->control_slots[(idx ^ static_cast<uint32_t>(attempt)) & 1U];
        if (ipc_atomic_load_acq_u32(&s->commit_magic) != IPC_COMMIT_MAGIC_VALID) continue;
        IpcControlPayload tmp = s->payload;
        if (ipc_atomic_load_acq_u32(&s->commit_magic) == IPC_COMMIT_MAGIC_VALID &&
            s->crc32 == ipc_control_crc(&tmp)) {
            *out = tmp;
            return true;
        }
    }
    return false;
}

void IpcClient::append_log(IpcLogLevel level, const std::string& msg) {
    if (!region_) return;
    uint64_t seq = ipc_atomic_fetch_add_u64(&region_->log_ring.write_seq, 1);
    IpcLogEntry* e = &region_->log_ring.entries[seq % IPC_LOG_RING_CAPACITY];
    ipc_atomic_store_rel_u32(&e->commit_magic, IPC_COMMIT_MAGIC_DIRTY);
    e->timestamp_mono_ns = mono_ns();
    e->level = static_cast<uint32_t>(level);
    e->seq = static_cast<uint32_t>(seq);
    std::memset(e->msg, 0, IPC_LOG_MSG_MAX);
    std::strncpy(e->msg, msg.c_str(), IPC_LOG_MSG_MAX - 1);
    e->crc32 = ipc_log_entry_crc(e);
    ipc_atomic_store_rel_u32(&e->commit_magic, IPC_COMMIT_MAGIC_VALID);
}

void IpcClient::push_prerecord_bytes(const uint8_t* data, size_t len) {
    if (!region_ || !data || len == 0) return;
    IpcPrerecordRing* ring = &region_->prerecord_ring;
    uint32_t cap = ring->capacity;
    if (cap == 0 || cap > IPC_PRERECORD_CAPACITY) return;

    uint64_t pos = ipc_atomic_fetch_add_u64(&ring->write_seq, len);
    for (size_t i = 0; i < len; ++i) {
        ring->data[(pos + i) % cap] = data[i];
    }
    uint64_t total = pos + len;
    uint32_t valid = total > cap ? cap : static_cast<uint32_t>(total);
    ipc_atomic_store_rel_u32(&ring->valid_bytes, valid);
}

} // namespace edge_vision
