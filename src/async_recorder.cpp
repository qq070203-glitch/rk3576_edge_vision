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

void append_u32_be(std::vector<uint8_t>& out, uint32_t v) {
    out.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
    out.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
    out.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
    out.push_back(static_cast<uint8_t>(v & 0xFF));
}

void append_u64_be(std::vector<uint8_t>& out, uint64_t v) {
    append_u32_be(out, static_cast<uint32_t>(v >> 32));
    append_u32_be(out, static_cast<uint32_t>(v & 0xFFFFFFFFULL));
}

void append_fourcc(std::vector<uint8_t>& out, const char tag[4]) {
    out.push_back(static_cast<uint8_t>(tag[0]));
    out.push_back(static_cast<uint8_t>(tag[1]));
    out.push_back(static_cast<uint8_t>(tag[2]));
    out.push_back(static_cast<uint8_t>(tag[3]));
}

std::vector<uint8_t> make_box(const char tag[4], const std::vector<uint8_t>& payload) {
    std::vector<uint8_t> box;
    box.reserve(8 + payload.size());
    append_u32_be(box, static_cast<uint32_t>(8 + payload.size()));
    append_fourcc(box, tag);
    box.insert(box.end(), payload.begin(), payload.end());
    return box;
}

std::vector<uint8_t> build_fmp4_ftyp() {
    std::vector<uint8_t> p;
    append_fourcc(p, "isom");
    append_u32_be(p, 0x00000200U); // minor version
    append_fourcc(p, "isom");
    append_fourcc(p, "iso6");
    append_fourcc(p, "mp41");
    return make_box("ftyp", p);
}

std::vector<uint8_t> build_fmp4_moov() {
    // Minimal valid ISO BMFF moov = mvhd + mvex(trex)
    std::vector<uint8_t> mvhd;
    append_u32_be(mvhd, 0);     // version/flags
    append_u32_be(mvhd, 0);     // creation_time
    append_u32_be(mvhd, 0);     // modification_time
    append_u32_be(mvhd, 90000); // timescale = 90kHz
    append_u32_be(mvhd, 0);     // duration = 0 (fragmented)
    append_u32_be(mvhd, 0x00010000U); // rate 1.0
    mvhd.push_back(0x01); mvhd.push_back(0x00); // volume 1.0
    mvhd.resize(mvhd.size() + 10, 0); // reserved
    // Identity matrix (36 bytes)
    const uint32_t matrix[9] = {0x00010000U, 0, 0, 0, 0x00010000U, 0, 0, 0, 0x40000000U};
    for (uint32_t m : matrix) append_u32_be(mvhd, m);
    mvhd.resize(mvhd.size() + 24, 0); // pre_defined
    append_u32_be(mvhd, 2); // next_track_ID

    std::vector<uint8_t> trex;
    append_u32_be(trex, 0); // version/flags
    append_u32_be(trex, 1); // track_ID = 1
    append_u32_be(trex, 1); // default_sample_description_index
    append_u32_be(trex, 3600); // default_sample_duration (25fps @ 90kHz)
    append_u32_be(trex, 0); // default_sample_size
    append_u32_be(trex, 0); // default_sample_flags

    auto mvhd_box = make_box("mvhd", mvhd);
    auto trex_box = make_box("trex", trex);
    auto mvex_box = make_box("mvex", trex_box);

    std::vector<uint8_t> moov_payload;
    moov_payload.insert(moov_payload.end(), mvhd_box.begin(), mvhd_box.end());
    moov_payload.insert(moov_payload.end(), mvex_box.begin(), mvex_box.end());
    return make_box("moov", moov_payload);
}

std::vector<uint8_t> build_fmp4_moof(uint32_t seq_num, uint64_t decode_time,
                                     uint32_t sample_size, bool is_idr) {
    std::vector<uint8_t> mfhd;
    append_u32_be(mfhd, 0);
    append_u32_be(mfhd, seq_num);
    auto mfhd_box = make_box("mfhd", mfhd);

    std::vector<uint8_t> tfhd;
    append_u32_be(tfhd, 0x00020000U); // default-base-is-moof
    append_u32_be(tfhd, 1);           // track_ID = 1
    auto tfhd_box = make_box("tfhd", tfhd);

    std::vector<uint8_t> tfdt;
    append_u32_be(tfdt, 0x01000000U); // version 1 (64-bit baseMediaDecodeTime)
    append_u64_be(tfdt, decode_time);
    auto tfdt_box = make_box("tfdt", tfdt);

    std::vector<uint8_t> trun;
    append_u32_be(trun, 0x00000701U); // data-offset + duration + size + flags
    append_u32_be(trun, 1);           // sample_count = 1
    // data_offset patched below after moof size is known
    append_u32_be(trun, 0);
    append_u32_be(trun, 3600);
    append_u32_be(trun, sample_size);
    append_u32_be(trun, is_idr ? 0x02000000U : 0x01010000U);
    auto trun_box = make_box("trun", trun);

    std::vector<uint8_t> traf_payload;
    traf_payload.insert(traf_payload.end(), tfhd_box.begin(), tfhd_box.end());
    traf_payload.insert(traf_payload.end(), tfdt_box.begin(), tfdt_box.end());
    traf_payload.insert(traf_payload.end(), trun_box.begin(), trun_box.end());
    auto traf_box = make_box("traf", traf_payload);

    std::vector<uint8_t> moof_payload;
    moof_payload.insert(moof_payload.end(), mfhd_box.begin(), mfhd_box.end());
    moof_payload.insert(moof_payload.end(), traf_box.begin(), traf_box.end());
    auto moof_box = make_box("moof", moof_payload);

    // Patch trun data_offset = moof_box.size() + 8 (mdat header)
    uint32_t data_offset = static_cast<uint32_t>(moof_box.size() + 8);
    size_t trun_data_off_pos = moof_box.size() - 16;
    moof_box[trun_data_off_pos + 0] = static_cast<uint8_t>((data_offset >> 24) & 0xFF);
    moof_box[trun_data_off_pos + 1] = static_cast<uint8_t>((data_offset >> 16) & 0xFF);
    moof_box[trun_data_off_pos + 2] = static_cast<uint8_t>((data_offset >> 8) & 0xFF);
    moof_box[trun_data_off_pos + 3] = static_cast<uint8_t>(data_offset & 0xFF);
    return moof_box;
}

void build_ts_pat(uint8_t pkt[188]) {
    std::memset(pkt, 0xFF, 188);
    pkt[0] = 0x47;
    pkt[1] = 0x40;
    pkt[2] = 0x00; // PID 0x0000 PAT
    pkt[3] = 0x10;
    pkt[4] = 0x00;
    pkt[5] = 0x00;
    pkt[6] = 0xB0;
    pkt[7] = 0x0D;
    pkt[8] = 0x00; pkt[9] = 0x01;
    pkt[10] = 0xC1;
    pkt[11] = 0x00; pkt[12] = 0x00;
    pkt[13] = 0x00; pkt[14] = 0x01;
    pkt[15] = 0xF0; pkt[16] = 0x00;
    pkt[17] = 0x00; pkt[18] = 0x00; pkt[19] = 0x00; pkt[20] = 0x00;
}

void build_ts_pmt(uint8_t pkt[188]) {
    std::memset(pkt, 0xFF, 188);
    pkt[0] = 0x47;
    pkt[1] = 0x50;
    pkt[2] = 0x00; // PID 0x1000 PMT
    pkt[3] = 0x10;
    pkt[4] = 0x00;
    pkt[5] = 0x02;
    pkt[6] = 0xB0;
    pkt[7] = 0x12;
    pkt[8] = 0x00; pkt[9] = 0x01;
    pkt[10] = 0xC1;
    pkt[11] = 0x00; pkt[12] = 0x00;
    pkt[13] = 0xE1; pkt[14] = 0x00;
    pkt[15] = 0xF0; pkt[16] = 0x00;
    pkt[17] = 0x1B; pkt[18] = 0xE1; pkt[19] = 0x00; pkt[20] = 0xF0; pkt[21] = 0x00;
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
      format_(cfg.record_format),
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

    const char* ext = (format_ == RecordFormat::FMP4) ? "mp4" : "ts";
    pool_paths_.clear();
    pool_paths_.reserve(static_cast<size_t>(pool_files_));
    bool created_any = false;

    for (int i = 0; i < pool_files_; ++i) {
        char buf[512];
        std::snprintf(buf, sizeof(buf), "%s/seg_%03d.%s", record_dir_.c_str(), i, ext);
        std::string path(buf);
        struct stat st {};
        bool exists = (stat(path.c_str(), &st) == 0);

        // STRICT: NEVER pass O_TRUNC on pre-allocated pool files!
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
            ts[4] = 0x00; ts[5] = 0x00; ts[6] = 0x01;
            ts[7] = pkt.is_audio ? 0xC0 : 0xE0;
            ts[8] = 0x00; ts[9] = 0x00;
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

void AsyncRecorder::write_ts_null_guard(int fd, uint64_t valid_offset) {
    if (fd < 0 || valid_offset >= file_size_bytes_) return;
    uint64_t remain = file_size_bytes_ - valid_offset;
    uint64_t max_pkts = std::min<uint64_t>(32, remain / 188);
    if (max_pkts == 0) return;

    uint8_t null_pkt[188];
    std::memset(null_pkt, 0xFF, sizeof(null_pkt));
    null_pkt[0] = 0x47;
    null_pkt[1] = 0x1F;
    null_pkt[2] = 0xFF; // Null PID 0x1FFF prevents splicing into stale tail packets
    null_pkt[3] = 0x10;

    lseek(fd, static_cast<off_t>(valid_offset), SEEK_SET);
    for (uint64_t i = 0; i < max_pkts; ++i) {
        write_all(fd, null_pkt, sizeof(null_pkt));
    }
    lseek(fd, static_cast<off_t>(valid_offset), SEEK_SET);
}

void AsyncRecorder::write_fmp4_init_header(int fd, uint64_t* bytes_written) {
    auto ftyp = build_fmp4_ftyp();
    auto moov = build_fmp4_moov();
    write_all(fd, ftyp.data(), ftyp.size());
    write_all(fd, moov.data(), moov.size());
    *bytes_written += ftyp.size() + moov.size();
    fmp4_seq_num_ = 1;
    fmp4_base_decode_time_ = 0;

    if (mirror_cb_) {
        mirror_cb_(ftyp.data(), ftyp.size());
        mirror_cb_(moov.data(), moov.size());
    }
}

void AsyncRecorder::write_fmp4_free_tail(int fd, uint64_t valid_offset, bool zero_guard) {
    if (fd < 0 || valid_offset + 8 > file_size_bytes_) return;
    uint64_t free_size = file_size_bytes_ - valid_offset;

    uint8_t hdr[8];
    hdr[0] = static_cast<uint8_t>((free_size >> 24) & 0xFF);
    hdr[1] = static_cast<uint8_t>((free_size >> 16) & 0xFF);
    hdr[2] = static_cast<uint8_t>((free_size >> 8) & 0xFF);
    hdr[3] = static_cast<uint8_t>(free_size & 0xFF);
    hdr[4] = 'f'; hdr[5] = 'r'; hdr[6] = 'e'; hdr[7] = 'e';

    lseek(fd, static_cast<off_t>(valid_offset), SEEK_SET);
    write_all(fd, hdr, sizeof(hdr));
    if (zero_guard && free_size > 8) {
        // Clear up to 4KB right after valid boundary to erase stale box headers
        size_t zlen = static_cast<size_t>(std::min<uint64_t>(4096, free_size - 8));
        std::vector<uint8_t> zeros(zlen, 0);
        write_all(fd, zeros.data(), zeros.size());
    }
    lseek(fd, static_cast<off_t>(valid_offset), SEEK_SET);
}

void AsyncRecorder::write_packet_as_fmp4(int fd, const EncodedPacket& pkt, uint64_t* bytes_written) {
    if (pkt.data.empty()) return;
    auto moof = build_fmp4_moof(fmp4_seq_num_++, fmp4_base_decode_time_,
                                static_cast<uint32_t>(pkt.data.size()), pkt.is_idr);
    fmp4_base_decode_time_ += 3600;

    std::vector<uint8_t> mdat_hdr;
    append_u32_be(mdat_hdr, static_cast<uint32_t>(8 + pkt.data.size()));
    append_fourcc(mdat_hdr, "mdat");

    write_all(fd, moof.data(), moof.size());
    write_all(fd, mdat_hdr.data(), mdat_hdr.size());
    write_all(fd, pkt.data.data(), pkt.data.size());
    *bytes_written += moof.size() + mdat_hdr.size() + pkt.data.size();

    if (mirror_cb_) {
        mirror_cb_(moof.data(), moof.size());
        mirror_cb_(mdat_hdr.data(), mdat_hdr.size());
        mirror_cb_(pkt.data.data(), pkt.data.size());
    }
}

void AsyncRecorder::sync_active_segment_with_tail() {
    if (active_fd_ < 0) return;
    if (format_ == RecordFormat::FMP4) {
        write_fmp4_free_tail(active_fd_, active_bytes_written_, /*zero_guard=*/false);
    } else {
        write_ts_null_guard(active_fd_, active_bytes_written_);
    }
    fdatasync(active_fd_);
    fdatasync_count_.fetch_add(1, std::memory_order_relaxed);
    active_valid_bytes_.store(active_bytes_written_, std::memory_order_relaxed);
}

bool AsyncRecorder::open_segment(size_t idx) {
    if (active_fd_ >= 0) {
        sync_active_segment_with_tail();
        close(active_fd_);
        active_fd_ = -1;
    }

    const std::string& path = pool_paths_[idx % pool_paths_.size()];
    // STRICT: NEVER use O_TRUNC when recycling pre-allocated pool segments!
    active_fd_ = open(path.c_str(), O_RDWR | O_CREAT, 0644);
    if (active_fd_ < 0) return false;

    lseek(active_fd_, 0, SEEK_SET);
    active_bytes_written_ = 0;
    active_segment_idx_.store(static_cast<uint32_t>(idx % pool_paths_.size()),
                              std::memory_order_relaxed);

    if (format_ == RecordFormat::FMP4) {
        write_fmp4_init_header(active_fd_, &active_bytes_written_);
        // Mask stale tail from previous cycle with trailing 'free' box + zero guard
        write_fmp4_free_tail(active_fd_, active_bytes_written_, /*zero_guard=*/true);
        // MUST immediately fdatasync() ftyp+moov init header before any fragments!
        fdatasync(active_fd_);
        init_header_sync_count_.fetch_add(1, std::memory_order_relaxed);
        fdatasync_count_.fetch_add(1, std::memory_order_relaxed);
    } else {
        write_ts_headers(active_fd_, &active_bytes_written_);
        write_ts_null_guard(active_fd_, active_bytes_written_);
        fdatasync(active_fd_);
        init_header_sync_count_.fetch_add(1, std::memory_order_relaxed);
        fdatasync_count_.fetch_add(1, std::memory_order_relaxed);
    }

    active_valid_bytes_.store(active_bytes_written_, std::memory_order_relaxed);
    fsync_parent_dir();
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
        sync_active_segment_with_tail();
        close(active_fd_);
        active_fd_ = -1;
    }
}

bool AsyncRecorder::enqueue_nonblocking(EncodedPacket pkt) {
    if (!enabled_) return true;

    prerecord_.push(pkt);

    std::lock_guard<std::mutex> lock(q_mutex_);
    if (queue_.size() >= queue_capacity_) {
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
    const uint64_t reserve_tail = (format_ == RecordFormat::FMP4) ? 512ULL : 512ULL;

    auto write_one = [&](const EncodedPacket& p) {
        uint64_t needed = p.data.size() + reserve_tail;
        if (active_bytes_written_ + needed > file_size_bytes_) {
            seg_idx = (seg_idx + 1) % pool_paths_.size();
            open_segment(seg_idx);
        }
        if (format_ == RecordFormat::FMP4) {
            write_packet_as_fmp4(active_fd_, p, &active_bytes_written_);
        } else {
            write_packet_as_ts(active_fd_, p, &active_bytes_written_);
        }
        active_valid_bytes_.store(active_bytes_written_, std::memory_order_relaxed);
    };

    while (!stop_flag_.load(std::memory_order_acquire)) {
        if (alarm_flush_pending_.exchange(false, std::memory_order_acq_rel)) {
            auto pre = prerecord_.snapshot_idr_aligned();
            for (const auto& p : pre) {
                write_one(p);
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
            write_one(pkt);
        }

        uint64_t now = mono_ns();
        if (active_fd_ >= 0 && (now - last_sync_ns) >= fdatasync_ns_) {
            sync_active_segment_with_tail();
            last_sync_ns = now;
        }
    }

    // Drain remaining packets on clean shutdown
    std::lock_guard<std::mutex> lock(q_mutex_);
    while (!queue_.empty() && active_fd_ >= 0) {
        write_one(queue_.front());
        queue_.pop_front();
    }
    queue_depth_.store(0, std::memory_order_relaxed);
    sync_active_segment_with_tail();
}

} // namespace edge_vision
