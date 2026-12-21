#include "ipc_client.hpp"

#include <cerrno>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

namespace edge_vision {

namespace {

static_assert(offsetof(IpcTelemetrySlot, crc32) == 8U, "telemetry crc32 offset");
static_assert((sizeof(IpcTelemetrySlot) - 8U) % 8U == 0U, "telemetry body 8B align");
static_assert(offsetof(IpcControlSlot, crc32) == 8U, "control crc32 offset");
static_assert((sizeof(IpcControlSlot) - 8U) % 8U == 0U, "control body 8B align");
static_assert(offsetof(IpcAlarmSlot, crc32) == 8U, "alarm crc32 offset");
static_assert((sizeof(IpcAlarmSlot) - 8U) % 8U == 0U, "alarm body 8B align");
static_assert(offsetof(IpcLogEntry, crc32) == 8U, "log crc32 offset");
static_assert((sizeof(IpcLogEntry) - 8U) % 8U == 0U, "log body 8B align");

uint64_t mono_ns() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

// Relaxed 64-bit atomic word copy helpers: data-race free under C++17 & TSan,
// strictly ordered by surrounding odd+fence_rel / fence_acq+even barriers.
inline void shm_atomic_words_store_rlx(void* shm_dst, const void* local_src, size_t nbytes) {
    auto* dst = static_cast<uint64_t*>(shm_dst);
    const auto* src = static_cast<const uint8_t*>(local_src);
    const size_t nwords = nbytes / sizeof(uint64_t);
    for (size_t i = 0; i < nwords; ++i) {
        uint64_t w = 0;
        std::memcpy(&w, src + i * sizeof(uint64_t), sizeof(uint64_t));
        __atomic_store_n(&dst[i], w, __ATOMIC_RELAXED);
    }
}

inline void shm_atomic_words_load_rlx(void* local_dst, const void* shm_src, size_t nbytes) {
    const auto* src = static_cast<const uint64_t*>(shm_src);
    auto* dst = static_cast<uint8_t*>(local_dst);
    const size_t nwords = nbytes / sizeof(uint64_t);
    for (size_t i = 0; i < nwords; ++i) {
        uint64_t w = __atomic_load_n(&src[i], __ATOMIC_RELAXED);
        std::memcpy(dst + i * sizeof(uint64_t), &w, sizeof(uint64_t));
    }
}

template <typename RingT, typename SlotT, typename PayloadT, uint32_t Cap, uint32_t (*CrcFn)(const PayloadT*)>
void seqlock_write_slot(RingT* ring, const PayloadT& payload) {
    // Reconnecting writers continue monotonically from existing write_seq + 1.
    const uint64_t next_seq = ipc_atomic_load_rlx_u64(&ring->write_seq) + 1ULL;
    const uint32_t idx = static_cast<uint32_t>((next_seq - 1ULL) & static_cast<uint64_t>(Cap - 1U));
    SlotT* slot = &ring->slots[idx];

    uint8_t local_body[sizeof(SlotT) - 8U];
    std::memset(local_body, 0, sizeof(local_body));
    const uint32_t crc = CrcFn(&payload);
    std::memcpy(local_body, &crc, sizeof(crc));
    std::memcpy(local_body + 8U, &payload, sizeof(payload));

    // ARM64-safe seqlock write: odd -> fence_rel -> body -> even(rel) -> write_seq(rel).
    ipc_atomic_store_rlx_u64(&slot->slot_seq, (next_seq << 1) - 1ULL);
    ipc_atomic_thread_fence_rel();
    shm_atomic_words_store_rlx(&slot->crc32, local_body, sizeof(local_body));
    ipc_atomic_store_rel_u64(&slot->slot_seq, next_seq << 1);
    ipc_atomic_store_rel_u64(&ring->write_seq, next_seq);
}

} // namespace

IpcClient::~IpcClient() {
    close();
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
        ipc_atomic_thread_fence_rel();
        ipc_atomic_store_rel_u32(&region_->header.initialized, 1U);
    } else {
        for (int i = 0; i < 50 && ipc_atomic_load_acq_u32(&region_->header.initialized) == 0U; ++i) {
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
        // Existing valid SHM: preserve all write_seq counters so reconnect resumes at write_seq + 1.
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

bool IpcClient::publish_telemetry(const IpcTelemetryPayload& payload) {
    if (!region_) return false;
    IpcTelemetryPayload clean{};
    clean = payload;
    clean._pad0 = 0U;
    seqlock_write_slot<IpcTelemetryRing, IpcTelemetrySlot, IpcTelemetryPayload,
                       IPC_TELEMETRY_RING_CAPACITY, ipc_telemetry_crc>(
        &region_->telemetry_ring, clean);
    return true;
}

bool IpcClient::publish_alarm(const IpcAlarmEvent& event) {
    if (!region_) return false;
    std::lock_guard<std::mutex> lk(alarm_mu_);
    IpcAlarmEvent clean{};
    clean = event;
    clean._pad0 = 0U;
    clean.prerecord_file[IPC_ALARM_FILE_MAX - 1] = '\0';
    seqlock_write_slot<IpcAlarmRing, IpcAlarmSlot, IpcAlarmEvent,
                       IPC_ALARM_RING_CAPACITY, ipc_alarm_crc>(
        &region_->alarm_ring, clean);
    return true;
}

bool IpcClient::append_log(IpcLogLevel level, const std::string& msg) {
    if (!region_) return false;
    // Process-local mutex preserves strict single-writer semantics for SHM log_ring.
    std::lock_guard<std::mutex> lk(log_mu_);

    const uint64_t next_seq = ipc_atomic_load_rlx_u64(&region_->log_ring.write_seq) + 1ULL;
    const uint32_t idx = static_cast<uint32_t>(
        (next_seq - 1ULL) & static_cast<uint64_t>(IPC_LOG_RING_CAPACITY - 1U));
    IpcLogEntry* slot = &region_->log_ring.entries[idx];

    IpcLogPayload payload{};
    payload.timestamp_mono_ns = mono_ns();
    payload.level = static_cast<uint32_t>(level);
    payload.seq = static_cast<uint32_t>(next_seq);
    std::strncpy(payload.msg, msg.c_str(), IPC_LOG_MSG_MAX - 1);
    payload.msg[IPC_LOG_MSG_MAX - 1] = '\0';

    uint8_t local_body[sizeof(IpcLogEntry) - 8U];
    std::memset(local_body, 0, sizeof(local_body));
    const uint32_t crc = ipc_log_payload_crc(&payload);
    std::memcpy(local_body, &crc, sizeof(crc));
    std::memcpy(local_body + 8U, &payload, sizeof(payload));

    ipc_atomic_store_rlx_u64(&slot->slot_seq, (next_seq << 1) - 1ULL);
    ipc_atomic_thread_fence_rel();
    shm_atomic_words_store_rlx(&slot->crc32, local_body, sizeof(local_body));
    ipc_atomic_store_rel_u64(&slot->slot_seq, next_seq << 1);
    ipc_atomic_store_rel_u64(&region_->log_ring.write_seq, next_seq);
    return true;
}

int IpcClient::read_control(IpcControlPayload* out) const {
    if (!region_ || !out) return -EINVAL;
    const uint64_t wseq = ipc_atomic_load_acq_u64(&region_->control_ring.write_seq);
    if (wseq == 0ULL) return -ENOENT;

    const uint32_t idx = static_cast<uint32_t>(
        (wseq - 1ULL) & static_cast<uint64_t>(IPC_CONTROL_RING_CAPACITY - 1U));
    const IpcControlSlot* slot = &region_->control_ring.slots[idx];
    uint8_t local_body[sizeof(IpcControlSlot) - 8U];
    IpcControlPayload local_payload{};

    for (uint32_t attempt = 0; attempt < kMaxReadRetries; ++attempt) {
        const uint64_t s1 = ipc_atomic_load_acq_u64(&slot->slot_seq);
        if (s1 == 0ULL || (s1 & 1ULL) != 0ULL) {
            continue;
        }
        shm_atomic_words_load_rlx(local_body, &slot->crc32, sizeof(local_body));
        ipc_atomic_thread_fence_acq();
        const uint64_t s2 = ipc_atomic_load_rlx_u64(&slot->slot_seq);
        if (s2 != s1) {
            continue;
        }
        uint32_t stored_crc = 0U;
        std::memcpy(&stored_crc, local_body, sizeof(stored_crc));
        std::memcpy(&local_payload, local_body + 8U, sizeof(local_payload));
        if (stored_crc != ipc_control_crc(&local_payload)) {
            ipc_atomic_fetch_add_u64(&region_->crc_mismatch_count, 1ULL);
            continue;
        }
        *out = local_payload;
        return 0;
    }

    ipc_atomic_fetch_add_u64(&region_->dirty_read_drop_count, 1ULL);
    return -EAGAIN;
}

} // namespace edge_vision
