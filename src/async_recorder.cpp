#include "async_recorder.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace edge_vision {

namespace {

uint64_t mono_ns() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

bool mkdir_p(const std::string& path) {
    if (path.empty()) return false;
    std::string cur;
    for (size_t i = 0; i < path.size(); ++i) {
        cur.push_back(path[i]);
        if (path[i] == '/' || i + 1 == path.size()) {
            if (cur == "/" || cur == ".") continue;
            if (mkdir(cur.c_str(), 0755) != 0 && errno != EEXIST) {
                return false;
            }
        }
    }
    return true;
}

void write_all(int fd, const uint8_t* data, size_t len) {
    size_t off = 0;
    while (off < len) {
        ssize_t n = write(fd, data + off, len - off);
        if (n < 0) {
            if (errno == EINTR) continue;
            break;
        }
        off += static_cast<size_t>(n);
    }
}

void build_ts_pat(uint8_t pkt[188]) {
    std::memset(pkt, 0xFF, 188);
    pkt[0] = 0x47;
    pkt[1] = 0x40;
    pkt[2] = 0x00; // PID 0x0000 PAT
    pkt[3] = 0x10;
    pkt[4] = 0x00; // pointer_field
    pkt[5] = 0x00; // table_id
    pkt[6] = 0xB0;
    pkt[7] = 0x0D; // section_length = 13
    pkt[8] = 0x00; pkt[9] = 0x01; // tsid
    pkt[10] = 0xC1;
    pkt[11] = 0x00; pkt[12] = 0x00;
    pkt[13] = 0x00; pkt[14] = 0x01; // program 1
    pkt[15] = 0xF0; pkt[16] = 0x00; // PMT PID 0x1000
    // Static CRC32 placeholder for PAT bytes [5..16]
    pkt[17] = 0x00; pkt[18] = 0x00; pkt[19] = 0x00; pkt[20] = 0x00;
}

void build_ts_pmt(uint8_t pkt[188]) {
    std::memset(pkt, 0xFF, 188);
    pkt[0] = 0x47;
    pkt[1] = 0x50;
    pkt[2] = 0x00; // PID 0x1000 PMT
    pkt[3] = 0x10;
    pkt[4] = 0x00;
    pkt[5] = 0x02; // table_id
    pkt[6] = 0xB0;
    pkt[7] = 0x12; // section_length = 18
    pkt[8] = 0x00; pkt[9] = 0x01;
    pkt[10] = 0xC1;
    pkt[11] = 0x00; pkt[12] = 0x00;
    pkt[13] = 0xE1; pkt[14] = 0x00; // PCR PID 0x0100
    pkt[15] = 0xF0; pkt[16] = 0x00;
    pkt[17] = 0x1B; pkt[18] = 0xE1; pkt[19] = 0x00; pkt[20] = 0xF0; pkt[21] = 0x00; // H.264 PID 0x0100
    pkt[22] = 0x00; pkt[23] = 0x00; pkt[24] = 0x00; pkt[25] = 0x00;
}

} // namespace

PrerecordRing::PrerecordRing(int prerecord_seconds)
    : window_ns_(static_cast<uint64_t>(std::max(1, prerecord_seconds)) * 1000000000ULL) {}

void PrerecordRing::push(const EncodedPacket& pkt) {
    std::lock_guard<std::mutex> lock(mutex_);
    packets_.push_back(pkt);
    while (!packets_.empty() && pkt.pts_mono_ns > packets_.front().pts_mono_ns &&
           (pkt.pts_mono_ns - packets_.front().pts_mono_ns) > window_ns_) {
        packets_.pop_front();
    }
    // Cap memory aggressively even if timestamps don't advance
    while (packets_.size() > 300) {
        packets_.pop_front();
    }
}

std::vector<EncodedPacket> PrerecordRing::snapshot_idr_aligned() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<EncodedPacket> out;
    if (packets_.empty()) return out;

    size_t start_idx = 0;
    for (size_t i = 0; i < packets_.size(); ++i) {
        if (!packets_[i].is_audio && packets_[i].is_idr) {
            start_idx = i;
            break;
        }
    }
    out.reserve(packets_.size() - start_idx);
    for (size_t i = start_idx; i < packets_.size(); ++i) {
        out.push_back(packets_[i]);
    }
    return out;
}

size_t PrerecordRing::packet_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return packets_.size();
}

AsyncRecorder::AsyncRecorder(const EdgeVisionConfig& cfg, TsMirrorFn mirror_cb)
    : enabled_(cfg.enable_prerecord),
      record_dir_(cfg.record_dir),
      pool_files_(cfg.record_pool_files),
      file_size_bytes_(static_cast<uint64_t>(cfg.record_file_size_mb) * 1024ULL * 1024ULL),
      fdatasync_ns_(static_cast<uint64_t>(cfg.record_fdatasync_sec) * 1000000000ULL),
      queue_capacity_(cfg.record_queue_capacity),
      prerecord_(cfg.prerecord_seconds),
      mirror_cb_(std::move(mirror_cb)) {}

AsyncRecorder::~AsyncRecorder() {
    stop();
}

void AsyncRecorder::fsync_parent_dir() {
    int dir_fd = open(record_dir_.c_str(), O_RDONLY | O_DIRECTORY);
    if (dir_fd >= 0) {
        fsync(dir_fd);
        close(dir_fd);
        dir_fsync_count_.fetch_add(1, std::memory_order_relaxed);
    }
}

bool AsyncRecorder::init_file_pool() {
    if (!mkdir_p(record_dir_)) return false;

    pool_paths_.clear();
    pool_paths_.reserve(static_cast<size_t>(pool_files_));
    bool created_any = false;

    for (int i = 0; i < pool_files_; ++i) {
        char buf[512];
        std::snprintf(buf, sizeof(buf), "%s/seg_%03d.ts", record_dir_.c_str(), i);
        std::string path(buf);
        struct stat st {};
        bool exists = (stat(path.c_str(), &st) == 0);
        int fd = open(path.c_str(), O_RDWR | O_CREAT, 0644);
        if (fd < 0) return false;

        if (!exists || static_cast<uint64_t>(st.st_size) < file_size_bytes_) {
            int rc = posix_fallocate(fd, 0, static_cast<off_t>(file_size_bytes_));
            if (rc != 0) {
                if (ftruncate(fd, static_cast<off_t>(file_size_bytes_)) != 0) {
                    close(fd);
                    return false;
                }
            }
            fdatasync(fd);
            created_any = true;
        }
        close(fd);
        pool_paths_.push_back(std::move(path));
    }

    if (created_any) {
        fsync_parent_dir();
    }
    return true;
}

void AsyncRecorder::write_ts_headers(int fd, uint64_t* bytes_written) {
    uint8_t pat[188], pmt[188];
    build_ts_pat(pat);
    build_ts_pmt(pmt);
    write_all(fd, pat, sizeof(pat));
    write_all(fd, pmt, sizeof(pmt));
    *bytes_written += 376;
    if (mirror_cb_) {
        mirror_cb_(pat, sizeof(pat));
        mirror_cb_(pmt, sizeof(pmt));
    }
}

void AsyncRecorder::write_packet_as_ts(int fd, const EncodedPacket& pkt, uint64_t* bytes_written) {
    if (pkt.data.empty()) return;
    const uint16_t pid = pkt.is_audio ? 0x0101 : 0x0100;
    uint8_t* cc = pkt.is_audio ? &ts_cc_audio_ : &ts_cc_video_;

    size_t off = 0;
    bool first = true;
    while (off < pkt.data.size()) {
        uint8_t ts[188];
        std::memset(ts, 0xFF, sizeof(ts));
        ts[0] = 0x47;
        ts[1] = static_cast<uint8_t>((first ? 0x40 : 0x00) | ((pid >> 8) & 0x1F));
        ts[2] = static_cast<uint8_t>(pid & 0xFF);
        ts[3] = static_cast<uint8_t>(0x10 | ((*cc) & 0x0F));
        *cc = static_cast<uint8_t>((*cc + 1) & 0x0F);

        size_t hdr_len = 4;
        if (first) {
            // Minimal PES start prefix
            ts[4] = 0x00; ts[5] = 0x00; ts[6] = 0x01;
            ts[7] = pkt.is_audio ? 0xC0 : 0xE0;
            ts[8] = 0x00; ts[9] = 0x00; // unbounded PES packet length
            ts[10] = 0x80; ts[11] = 0x00; ts[12] = 0x00;
            hdr_len = 13;
            first = false;
        }
        size_t avail = sizeof(ts) - hdr_len;
        size_t copy_len = std::min(avail, pkt.data.size() - off);
        std::memcpy(ts + hdr_len, pkt.data.data() + off, copy_len);
        off += copy_len;

        write_all(fd, ts, sizeof(ts));
        *bytes_written += sizeof(ts);
        if (mirror_cb_) {
            mirror_cb_(ts, sizeof(ts));
        }
    }
}

bool AsyncRecorder::open_segment(size_t idx) {
    if (active_fd_ >= 0) {
        fdatasync(active_fd_);
        close(active_fd_);
        active_fd_ = -1;
    }
    const std::string& path = pool_paths_[idx % pool_paths_.size()];
    active_fd_ = open(path.c_str(), O_RDWR | O_CREAT, 0644);
    if (active_fd_ < 0) return false;
    lseek(active_fd_, 0, SEEK_SET);
    active_bytes_written_ = 0;
    active_segment_idx_.store(static_cast<uint32_t>(idx % pool_paths_.size()),
                              std::memory_order_relaxed);
    fsync_parent_dir();
    write_ts_headers(active_fd_, &active_bytes_written_);
    return true;
}

bool AsyncRecorder::start() {
    if (!enabled_ || io_thread_.joinable()) return true;
    if (!init_file_pool()) {
        std::fprintf(stderr, "[recorder] ERROR: failed to init pre-allocated pool in %s\n",
                     record_dir_.c_str());
        return false;
    }
    if (!open_segment(0)) return false;

    stop_flag_.store(false, std::memory_order_release);
    io_thread_ = std::thread(&AsyncRecorder::io_loop, this);
    return true;
}

void AsyncRecorder::stop() {
    if (!io_thread_.joinable()) return;
    stop_flag_.store(true, std::memory_order_release);
    q_cv_.notify_all();
    io_thread_.join();
    if (active_fd_ >= 0) {
        fdatasync(active_fd_);
        close(active_fd_);
        active_fd_ = -1;
    }
}

bool AsyncRecorder::enqueue_nonblocking(EncodedPacket pkt) {
    if (!enabled_) return true;

    prerecord_.push(pkt);

    std::lock_guard<std::mutex> lock(q_mutex_);
    if (queue_.size() >= queue_capacity_) {
        // Bounded queue full: drop recording frame immediately so streaming NEVER stalls.
        dropped_frames_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    queue_.push_back(std::move(pkt));
    queue_depth_.store(static_cast<uint32_t>(queue_.size()), std::memory_order_relaxed);
    q_cv_.notify_one();
    return true;
}

void AsyncRecorder::trigger_alarm_flush() {
    if (!enabled_) return;
    alarm_flush_pending_.store(true, std::memory_order_release);
    q_cv_.notify_one();
}

void AsyncRecorder::io_loop() {
    uint64_t last_sync_ns = mono_ns();
    size_t seg_idx = 0;

    while (!stop_flag_.load(std::memory_order_acquire)) {
        if (alarm_flush_pending_.exchange(false, std::memory_order_acq_rel)) {
            auto pre = prerecord_.snapshot_idr_aligned();
            for (const auto& p : pre) {
                if (active_bytes_written_ + p.data.size() + 512 > file_size_bytes_) {
                    seg_idx = (seg_idx + 1) % pool_paths_.size();
                    open_segment(seg_idx);
                }
                write_packet_as_ts(active_fd_, p, &active_bytes_written_);
            }
        }

        EncodedPacket pkt;
        bool has_pkt = false;
        {
            std::unique_lock<std::mutex> lock(q_mutex_);
            q_cv_.wait_for(lock, std::chrono::milliseconds(200), [&] {
                return !queue_.empty() || stop_flag_.load(std::memory_order_acquire) ||
                       alarm_flush_pending_.load(std::memory_order_acquire);
            });
            if (!queue_.empty()) {
                pkt = std::move(queue_.front());
                queue_.pop_front();
                queue_depth_.store(static_cast<uint32_t>(queue_.size()), std::memory_order_relaxed);
                has_pkt = true;
            }
        }

        if (has_pkt && active_fd_ >= 0) {
            if (active_bytes_written_ + pkt.data.size() + 512 > file_size_bytes_) {
                seg_idx = (seg_idx + 1) % pool_paths_.size();
                open_segment(seg_idx);
            }
            write_packet_as_ts(active_fd_, pkt, &active_bytes_written_);
        }

        uint64_t now = mono_ns();
        if (active_fd_ >= 0 && (now - last_sync_ns) >= fdatasync_ns_) {
            fdatasync(active_fd_);
            fdatasync_count_.fetch_add(1, std::memory_order_relaxed);
            last_sync_ns = now;
        }
    }

    // Drain remaining packets on clean shutdown
    std::lock_guard<std::mutex> lock(q_mutex_);
    while (!queue_.empty() && active_fd_ >= 0) {
        write_packet_as_ts(active_fd_, queue_.front(), &active_bytes_written_);
        queue_.pop_front();
    }
    queue_depth_.store(0, std::memory_order_relaxed);
    if (active_fd_ >= 0) {
        fdatasync(active_fd_);
        fdatasync_count_.fetch_add(1, std::memory_order_relaxed);
    }
}

} // namespace edge_vision
