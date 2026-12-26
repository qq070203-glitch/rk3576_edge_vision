#include "npu_worker.hpp"
#include "rga_preprocess.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <time.h>
#include <unistd.h>
#include <utility>

#ifdef HAVE_RKNN
#include <rknn_api.h>
#endif

namespace edge_vision {

namespace {

uint64_t mono_ns() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

#ifdef HAVE_RKNN
float deqnt_affine_to_f32(int8_t qnt, int32_t zp, float scale) {
    return (static_cast<float>(qnt) - static_cast<float>(zp)) * scale;
}

float sigmoid_f(float x) {
    return 1.0f / (1.0f + std::exp(-x));
}

void compute_dfl(const float* tensor, int dfl_len, float* box) {
    for (int b = 0; b < 4; ++b) {
        float exp_t[32];
        float exp_sum = 0.0f;
        float acc_sum = 0.0f;
        int len = std::min(dfl_len, 32);
        for (int i = 0; i < len; ++i) {
            exp_t[i] = std::exp(tensor[i + b * dfl_len]);
            exp_sum += exp_t[i];
        }
        if (exp_sum <= 0.0f) {
            box[b] = 0.0f;
            continue;
        }
        for (int i = 0; i < len; ++i) {
            acc_sum += exp_t[i] / exp_sum * static_cast<float>(i);
        }
        box[b] = acc_sum;
    }
}

std::vector<DetectionBox> nms_filter(std::vector<DetectionBox>& candidates, float nms_thresh) {
    std::sort(candidates.begin(), candidates.end(),
              [](const DetectionBox& a, const DetectionBox& b) { return a.score > b.score; });
    std::vector<DetectionBox> kept;
    std::vector<bool> suppressed(candidates.size(), false);
    for (size_t i = 0; i < candidates.size(); ++i) {
        if (suppressed[i]) continue;
        kept.push_back(candidates[i]);
        for (size_t j = i + 1; j < candidates.size(); ++j) {
            if (suppressed[j] || candidates[i].class_id != candidates[j].class_id) continue;
            float iou = compute_iou(candidates[i].x, candidates[i].y, candidates[i].w, candidates[i].h,
                                    candidates[j].x, candidates[j].y, candidates[j].w, candidates[j].h);
            if (iou > nms_thresh) {
                suppressed[j] = true;
            }
        }
    }
    return kept;
}

// Decode YOLOv8n INT8 multi-branch output tensors (6 or 9 outputs: 3 scales x [box_dfl, cls, (score_sum)]).
std::vector<DetectionBox> decode_yolov8_outputs(
    const rknn_output* outputs,
    const std::vector<rknn_tensor_attr>& out_attrs,
    int model_w, int model_h,
    int src_w, int src_h,
    float conf_thresh, float nms_thresh) {
    std::vector<DetectionBox> candidates;
    const uint32_t n_out = static_cast<uint32_t>(out_attrs.size());
    if (n_out < 6 || (n_out != 6 && n_out != 9)) {
        return candidates;
    }

    const uint32_t pair_per_branch = n_out / 3U;
    const float sx = (model_w > 0) ? (static_cast<float>(src_w) / static_cast<float>(model_w)) : 1.0f;
    const float sy = (model_h > 0) ? (static_cast<float>(src_h) / static_cast<float>(model_h)) : 1.0f;

    for (uint32_t b = 0; b < 3U; ++b) {
        const uint32_t box_idx = b * pair_per_branch;
        const uint32_t cls_idx = box_idx + 1U;
        const auto& box_attr = out_attrs[box_idx];
        const auto& cls_attr = out_attrs[cls_idx];
        if (!outputs[box_idx].buf || !outputs[cls_idx].buf) continue;
        if (box_attr.n_dims < 4 || cls_attr.n_dims < 4) continue;

        const int box_c = static_cast<int>(box_attr.dims[1]);
        const int grid_h = static_cast<int>(box_attr.dims[2]);
        const int grid_w = static_cast<int>(box_attr.dims[3]);
        const int num_classes = static_cast<int>(cls_attr.dims[1]);
        if (grid_h <= 0 || grid_w <= 0 || box_c < 4 || num_classes <= 0) continue;

        const int dfl_len = box_c / 4;
        const int stride = model_h / grid_h;
        const int grid_len = grid_h * grid_w;

        const bool is_int8 = (cls_attr.type == RKNN_TENSOR_INT8 && box_attr.type == RKNN_TENSOR_INT8);
        if (!is_int8) continue;

        const auto* box_i8 = static_cast<const int8_t*>(outputs[box_idx].buf);
        const auto* cls_i8 = static_cast<const int8_t*>(outputs[cls_idx].buf);
        const int8_t* sum_i8 = (pair_per_branch == 3U && outputs[box_idx + 2U].buf &&
                                out_attrs[box_idx + 2U].type == RKNN_TENSOR_INT8)
                                   ? static_cast<const int8_t*>(outputs[box_idx + 2U].buf)
                                   : nullptr;

        // Quantized score threshold for fast pre-filter (models with built-in sigmoid).
        const float sum_zp = sum_i8 ? static_cast<float>(out_attrs[box_idx + 2U].zp) : 0.0f;
        const float sum_scale = sum_i8 ? out_attrs[box_idx + 2U].scale : 1.0f;
        const int8_t sum_thresh_i8 = sum_i8
            ? static_cast<int8_t>(std::clamp(
                  static_cast<int>(std::floor(conf_thresh / sum_scale + sum_zp)), -128, 127))
            : -128;

        const int8_t cls_thresh_i8 = static_cast<int8_t>(std::clamp(
            static_cast<int>(std::floor(conf_thresh / cls_attr.scale + static_cast<float>(cls_attr.zp))),
            -128, 127));

        for (int gy = 0; gy < grid_h; ++gy) {
            for (int gx = 0; gx < grid_w; ++gx) {
                const int offset = gy * grid_w + gx;
                if (sum_i8 && sum_i8[offset] < sum_thresh_i8) {
                    continue;
                }

                int best_cls = -1;
                int8_t best_q = cls_thresh_i8;
                for (int c = 0; c < num_classes; ++c) {
                    int8_t q = cls_i8[c * grid_len + offset];
                    if (q >= best_q) {
                        best_q = q;
                        best_cls = c;
                    }
                }
                if (best_cls < 0) continue;

                float score = deqnt_affine_to_f32(best_q, cls_attr.zp, cls_attr.scale);
                if (score > 1.0f || score < 0.0f) {
                    score = sigmoid_f(score);
                }
                if (score < conf_thresh) continue;

                float before_dfl[128];
                int total_c = std::min(box_c, 128);
                for (int k = 0; k < total_c; ++k) {
                    before_dfl[k] = deqnt_affine_to_f32(
                        box_i8[k * grid_len + offset], box_attr.zp, box_attr.scale);
                }
                float box_ltrb[4] = {0, 0, 0, 0};
                if (dfl_len > 1) {
                    compute_dfl(before_dfl, dfl_len, box_ltrb);
                } else {
                    for (int k = 0; k < 4; ++k) box_ltrb[k] = before_dfl[k];
                }

                float x1 = (static_cast<float>(gx) + 0.5f - box_ltrb[0]) * static_cast<float>(stride);
                float y1 = (static_cast<float>(gy) + 0.5f - box_ltrb[1]) * static_cast<float>(stride);
                float x2 = (static_cast<float>(gx) + 0.5f + box_ltrb[2]) * static_cast<float>(stride);
                float y2 = (static_cast<float>(gy) + 0.5f + box_ltrb[3]) * static_cast<float>(stride);

                x1 = std::clamp(x1 * sx, 0.0f, static_cast<float>(src_w));
                y1 = std::clamp(y1 * sy, 0.0f, static_cast<float>(src_h));
                x2 = std::clamp(x2 * sx, 0.0f, static_cast<float>(src_w));
                y2 = std::clamp(y2 * sy, 0.0f, static_cast<float>(src_h));

                if (x2 > x1 + 1.0f && y2 > y1 + 1.0f) {
                    DetectionBox db;
                    db.x = x1;
                    db.y = y1;
                    db.w = x2 - x1;
                    db.h = y2 - y1;
                    db.score = score;
                    db.class_id = best_cls;
                    candidates.push_back(db);
                }
            }
        }
    }

    return nms_filter(candidates, nms_thresh);
}
#endif

} // namespace

// =========================================================================
// LatestFrameMailbox (Single-slot Overwrite, Unlock-Before-Release)
// =========================================================================

void LatestFrameMailbox::submit_nonblocking(DmaBufRef frame) {
    if (!frame) return;
    DmaBufRef evicted;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (slot_) {
            evicted = std::move(slot_);
            dropped_frames_.fetch_add(1, std::memory_order_relaxed);
        }
        slot_ = std::move(frame);
        submitted_frames_.fetch_add(1, std::memory_order_relaxed);
    }
    // Release evicted frame OUTSIDE mutex_ so DmaBufPool::recycle / V4L2 VIDIOC_QBUF
    // never runs under mailbox mutex_ (strictly acyclic lock graph, zero deadlock).
    evicted.reset();
    cv_.notify_one();
}

DmaBufRef LatestFrameMailbox::wait_take(const std::atomic<bool>& stop_flag) {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock, [&] {
        return static_cast<bool>(slot_) || stop_flag.load(std::memory_order_acquire);
    });
    if (stop_flag.load(std::memory_order_acquire)) {
        return DmaBufRef{};
    }
    return std::move(slot_);
}

DmaBufRef LatestFrameMailbox::try_take() {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::move(slot_);
}

void LatestFrameMailbox::clear() {
    DmaBufRef leftover;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        leftover = std::move(slot_);
    }
    leftover.reset();
}

void LatestFrameMailbox::wake_all() {
    cv_.notify_all();
}

// =========================================================================
// Per-Core RKNN Context (Thread-Private, Zero Runtime Lock Contention)
// =========================================================================

struct NpuWorker::CoreContext {
    int core_idx = 0;
#ifdef HAVE_RKNN
    rknn_context ctx = 0;
    bool ctx_valid = false;
    rknn_input_output_num io_num{};
    rknn_tensor_attr in_attr{};
    std::vector<rknn_tensor_attr> out_attrs;
    int model_w = 640;
    int model_h = 640;
    int model_c = 3;

    // Zero-copy RGA DMA-BUF dst -> RKNN input tensor_mem
    RgaPreprocessor rga;
    bool rga_dmabuf_ready = false;
    rknn_tensor_mem* in_mem = nullptr;
    bool use_io_mem = false;
    std::vector<uint8_t> fallback_rgb;
#endif
};

// =========================================================================
// NpuWorker (Dual-Core Async RKNN INT8 Pool)
// =========================================================================

NpuWorker::NpuWorker(bool enabled, InferFn custom_infer, int num_cores)
    : infer_fn_(std::move(custom_infer)) {
    cfg_.enabled = enabled;
    cfg_.num_cores = std::clamp(num_cores, 1, kMaxNpuCores);
}

NpuWorker::NpuWorker(const NpuPoolConfig& cfg, InferFn custom_infer)
    : cfg_(cfg), infer_fn_(std::move(custom_infer)) {
    cfg_.num_cores = std::clamp(cfg_.num_cores, 1, kMaxNpuCores);
}

NpuWorker::~NpuWorker() {
    stop();
}

bool NpuWorker::init_hw_contexts() {
#ifndef HAVE_RKNN
    rknn_hw_active_.store(false, std::memory_order_release);
    return false;
#else
    if (infer_fn_) {
        // Custom inference function injected (unit test / override).
        rknn_hw_active_.store(false, std::memory_order_release);
        return false;
    }
    if (cfg_.model_path.empty() || ::access(cfg_.model_path.c_str(), R_OK) != 0) {
        std::fprintf(stderr, "[rknn] WARN: model '%s' not accessible; falling back to mock infer\n",
                     cfg_.model_path.c_str());
        rknn_hw_active_.store(false, std::memory_order_release);
        return false;
    }

    cores_.clear();
    cores_.reserve(static_cast<size_t>(cfg_.num_cores));

    static constexpr rknn_core_mask kCoreMasks[kMaxNpuCores] = {
        RKNN_NPU_CORE_0,
        RKNN_NPU_CORE_1
    };

    for (int i = 0; i < cfg_.num_cores; ++i) {
        auto cc = std::make_unique<CoreContext>();
        cc->core_idx = i;

        int ret = RKNN_SUCC;
        if (i == 0) {
            ret = rknn_init(&cc->ctx, const_cast<char*>(cfg_.model_path.c_str()), 0, 0, nullptr);
        } else {
            // Share model weights in NPU memory via rknn_dup_context; fallback to rknn_init.
            ret = rknn_dup_context(&cores_[0]->ctx, &cc->ctx);
            if (ret != RKNN_SUCC) {
                ret = rknn_init(&cc->ctx, const_cast<char*>(cfg_.model_path.c_str()), 0, 0, nullptr);
            }
        }
        if (ret != RKNN_SUCC) {
            std::fprintf(stderr, "[rknn] ERROR: core %d init failed (ret=%d)\n", i, ret);
            destroy_hw_contexts();
            return false;
        }
        cc->ctx_valid = true;

        ret = rknn_set_core_mask(cc->ctx, kCoreMasks[i]);
        if (ret != RKNN_SUCC) {
            std::fprintf(stderr, "[rknn] WARN: core %d rknn_set_core_mask failed (ret=%d)\n", i, ret);
        }

        ret = rknn_query(cc->ctx, RKNN_QUERY_IN_OUT_NUM, &cc->io_num, sizeof(cc->io_num));
        if (ret != RKNN_SUCC || cc->io_num.n_input < 1 || cc->io_num.n_output < 1) {
            std::fprintf(stderr, "[rknn] ERROR: core %d query IN_OUT_NUM failed (ret=%d)\n", i, ret);
            destroy_hw_contexts();
            return false;
        }

        std::memset(&cc->in_attr, 0, sizeof(cc->in_attr));
        cc->in_attr.index = 0;
        ret = rknn_query(cc->ctx, RKNN_QUERY_INPUT_ATTR, &cc->in_attr, sizeof(cc->in_attr));
        if (ret != RKNN_SUCC) {
            std::fprintf(stderr, "[rknn] ERROR: core %d query INPUT_ATTR failed (ret=%d)\n", i, ret);
            destroy_hw_contexts();
            return false;
        }
        if (cc->in_attr.fmt == RKNN_TENSOR_NHWC && cc->in_attr.n_dims >= 4) {
            cc->model_h = static_cast<int>(cc->in_attr.dims[1]);
            cc->model_w = static_cast<int>(cc->in_attr.dims[2]);
            cc->model_c = static_cast<int>(cc->in_attr.dims[3]);
        } else if (cc->in_attr.n_dims >= 4) {
            cc->model_c = static_cast<int>(cc->in_attr.dims[1]);
            cc->model_h = static_cast<int>(cc->in_attr.dims[2]);
            cc->model_w = static_cast<int>(cc->in_attr.dims[3]);
        }

        cc->out_attrs.resize(cc->io_num.n_output);
        for (uint32_t o = 0; o < cc->io_num.n_output; ++o) {
            std::memset(&cc->out_attrs[o], 0, sizeof(cc->out_attrs[o]));
            cc->out_attrs[o].index = o;
            rknn_query(cc->ctx, RKNN_QUERY_OUTPUT_ATTR, &cc->out_attrs[o], sizeof(cc->out_attrs[o]));
        }

        // Allocate NPU-coherent input DMA-BUF via rknn_create_mem() and feed in_mem->fd
        // directly to RGA (eliminates rknn_create_mem_from_fd -4 / RKNN_ERR_MALLOC_FAIL and
        // avoids the 1.2 MB/frame CPU rknn_inputs_set fallback).
        if (RgaPreprocessor::is_available()) {
            const uint32_t expected_bytes =
                static_cast<uint32_t>(cc->model_w * cc->model_h * cc->model_c);
            const uint32_t alloc_bytes =
                std::max(expected_bytes, cc->in_attr.size_with_stride);
            cc->in_attr.type = RKNN_TENSOR_UINT8;
            cc->in_attr.fmt = RKNN_TENSOR_NHWC;
            cc->in_attr.pass_through = 0;
            cc->in_mem = rknn_create_mem(cc->ctx, alloc_bytes);
            if (cc->in_mem && cc->in_mem->fd >= 0) {
                int io_rc = rknn_set_io_mem(cc->ctx, cc->in_mem, &cc->in_attr);
                if (io_rc == RKNN_SUCC) {
                    cc->use_io_mem = true;
                    cc->rga_dmabuf_ready = true;
                    std::fprintf(stderr,
                                 "[rknn] core %d zero-copy RGA fd -> RKNN io_mem active (fd=%d bytes=%u)\n",
                                 i, cc->in_mem->fd, alloc_bytes);
                } else {
                    std::fprintf(stderr,
                                 "[rknn] WARN: core %d rknn_set_io_mem failed (ret=%d); using rknn_inputs_set fallback\n",
                                 i, io_rc);
                    rknn_destroy_mem(cc->ctx, cc->in_mem);
                    cc->in_mem = nullptr;
                }
            } else {
                std::fprintf(stderr,
                             "[rknn] WARN: core %d rknn_create_mem(%u) failed; using rknn_inputs_set fallback\n",
                             i, alloc_bytes);
                if (cc->in_mem) {
                    rknn_destroy_mem(cc->ctx, cc->in_mem);
                    cc->in_mem = nullptr;
                }
            }
        } else {
            std::fprintf(stderr, "[rknn] WARN: core %d RGA unavailable; using rknn_inputs_set fallback\n", i);
        }

        if (i == 0) {
            std::fprintf(stderr, "[rknn] loaded %s (%dx%dx%d, outputs=%u, cores=%d, zc_io_mem=%d)\n",
                         cfg_.model_path.c_str(), cc->model_w, cc->model_h, cc->model_c,
                         cc->io_num.n_output, cfg_.num_cores, cc->use_io_mem ? 1 : 0);
        }
        cores_.push_back(std::move(cc));
    }

    rknn_hw_active_.store(true, std::memory_order_release);
    return true;
#endif
}

void NpuWorker::destroy_hw_contexts() {
#ifdef HAVE_RKNN
    for (auto& cc : cores_) {
        if (!cc) continue;
        if (cc->in_mem && cc->ctx_valid) {
            rknn_destroy_mem(cc->ctx, cc->in_mem);
            cc->in_mem = nullptr;
        }
        cc->rga.release_dmabuf_dst();
        if (cc->ctx_valid) {
            rknn_destroy(cc->ctx);
            cc->ctx = 0;
            cc->ctx_valid = false;
        }
    }
#endif
    cores_.clear();
    rknn_hw_active_.store(false, std::memory_order_release);
}

void NpuWorker::start() {
    if (!cfg_.enabled || !threads_.empty()) return;
    stop_flag_.store(false, std::memory_order_release);

    {
        std::lock_guard<std::mutex> lk(stats_mutex_);
        fps_window_start_ns_ = mono_ns();
        fps_window_frames_ = 0;
        rknn_in_fps_ = 0.0f;
    }

    init_hw_contexts();

    const int num_threads = std::clamp(cfg_.num_cores, 1, kMaxNpuCores);
    threads_.reserve(static_cast<size_t>(num_threads));
    for (int i = 0; i < num_threads; ++i) {
        threads_.emplace_back(&NpuWorker::worker_loop, this, i);
    }
}

void NpuWorker::stop() {
    stop_flag_.store(true, std::memory_order_release);
    mailbox_.wake_all();
    for (auto& th : threads_) {
        if (th.joinable()) th.join();
    }
    threads_.clear();
    // Drain any unconsumed frame left in the mailbox so refcount drops to 0 cleanly.
    mailbox_.clear();
    destroy_hw_contexts();
}

bool NpuWorker::try_push(DmaBufRef frame) {
    if (!cfg_.enabled || !frame) return false;
    mailbox_.submit_nonblocking(std::move(frame));
    return true;
}

void NpuWorker::submit_frame_nonblocking(DmaBufRef frame) {
    (void)try_push(std::move(frame));
}

DetectionResult NpuWorker::latest_detection() const {
    std::lock_guard<std::mutex> lock(result_mutex_);
    return latest_detection_;
}

IpcNodeLatency NpuWorker::latency_snapshot() const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    return infer_latency_.snapshot();
}

NpuStats NpuWorker::stats() const {
    NpuStats st;
    IpcNodeLatency lat{};
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        lat = infer_latency_.snapshot();
        st.rknn_in_fps = rknn_in_fps_;
    }
    st.rknn_drop_cnt = mailbox_.dropped_frames();
    st.rknn_p99_ms = static_cast<float>(lat.p99_us) / 1000.0f;
    st.last_infer_us = last_infer_us_.load(std::memory_order_relaxed);
    st.p50_infer_us = lat.p50_us;
    st.p95_infer_us = lat.p95_us;
    st.p99_infer_us = lat.p99_us;
    st.submitted_frames = mailbox_.submitted_frames();
    st.infer_ok_count = infer_ok_count_.load(std::memory_order_relaxed);
    st.infer_err_count = infer_err_count_.load(std::memory_order_relaxed);
    st.active_cores = static_cast<uint32_t>(cfg_.enabled ? cfg_.num_cores : 0);
    for (int i = 0; i < kMaxNpuCores; ++i) {
        st.core_infer_counts[i] = core_infer_counts_[i].load(std::memory_order_relaxed);
    }
    st.rknn_hw_active = rknn_hw_active_.load(std::memory_order_acquire);
    return st;
}

std::vector<DetectionBox> NpuWorker::mock_infer(const DmaBufFrame& frame) const {
    // Deterministic host simulation: periodic target entry/exit so downstream
    // tests and host CI run identically without RKNN hardware.
    std::vector<DetectionBox> out;
    uint64_t phase = frame.seq() % 80;
    if (phase >= 10 && phase < 55) {
        float t = static_cast<float>(phase - 10);
        DetectionBox b;
        b.x = 200.0f + t * 14.0f;
        b.y = 180.0f + 40.0f * std::sin(t * 0.12f);
        b.w = 180.0f;
        b.h = 320.0f;
        b.score = 0.88f;
        b.class_id = 0;
        out.push_back(b);

        if (phase >= 25 && phase < 45) {
            DetectionBox b2;
            b2.x = 260.0f + t * 13.5f;
            b2.y = 200.0f + 35.0f * std::sin(t * 0.12f);
            b2.w = 160.0f;
            b2.h = 280.0f;
            b2.score = 0.79f;
            b2.class_id = 0;
            out.push_back(b2);
        }
    }
    return out;
}

std::vector<DetectionBox> NpuWorker::run_hw_infer(CoreContext& core, const DmaBufFrame& frame, bool* ok_out) {
#ifndef HAVE_RKNN
    (void)core;
    (void)frame;
    if (ok_out) *ok_out = false;
    return {};
#else
    if (ok_out) *ok_out = false;
    if (!core.ctx_valid) return {};

    // 1. Hardware RGA NV12 DMA-BUF -> RGB888 (either fd->fd zero-copy into rknn_tensor_mem or CPU fallback)
    std::string rga_err;
    if (core.use_io_mem && core.in_mem && core.in_mem->fd >= 0 && frame.dma_fd() >= 0) {
        if (!core.rga.nv12_dmabuf_to_rgb888_to_fd(frame, core.in_mem->fd, core.model_w, core.model_h, &rga_err)) {
            return {};
        }
    } else {
        if (frame.dma_fd() >= 0 && RgaPreprocessor::is_available()) {
            if (!core.rga.nv12_dmabuf_to_rgb888(frame, core.model_w, core.model_h,
                                                &core.fallback_rgb, &rga_err)) {
                return {};
            }
        } else {
            // Synthetic frame (negative fd) with HW RKNN smoke test: zero-filled RGB input
            core.fallback_rgb.assign(
                static_cast<size_t>(core.model_w) * static_cast<size_t>(core.model_h) *
                static_cast<size_t>(core.model_c), 0U);
        }

        rknn_input inputs[1];
        std::memset(inputs, 0, sizeof(inputs));
        inputs[0].index = 0;
        inputs[0].type = RKNN_TENSOR_UINT8;
        inputs[0].fmt = RKNN_TENSOR_NHWC;
        inputs[0].size = static_cast<uint32_t>(core.fallback_rgb.size());
        inputs[0].buf = core.fallback_rgb.data();
        inputs[0].pass_through = 0;
        if (rknn_inputs_set(core.ctx, 1, inputs) != RKNN_SUCC) {
            return {};
        }
    }

    // 2. Run NPU inference on this worker's bound core
    if (rknn_run(core.ctx, nullptr) != RKNN_SUCC) {
        return {};
    }

    // 3. Retrieve INT8 outputs and decode YOLOv8n boxes
    std::vector<rknn_output> outputs(core.io_num.n_output);
    for (uint32_t o = 0; o < core.io_num.n_output; ++o) {
        std::memset(&outputs[o], 0, sizeof(outputs[o]));
        outputs[o].index = o;
        outputs[o].want_float = 0;
    }
    if (rknn_outputs_get(core.ctx, core.io_num.n_output, outputs.data(), nullptr) != RKNN_SUCC) {
        return {};
    }

    auto boxes = decode_yolov8_outputs(
        outputs.data(), core.out_attrs,
        core.model_w, core.model_h,
        frame.width(), frame.height(),
        cfg_.conf_thresh, cfg_.nms_thresh);

    rknn_outputs_release(core.ctx, core.io_num.n_output, outputs.data());
    if (ok_out) *ok_out = true;
    return boxes;
#endif
}

void NpuWorker::worker_loop(int core_idx) {
    while (!stop_flag_.load(std::memory_order_acquire)) {
        DmaBufRef frame = mailbox_.wait_take(stop_flag_);
        if (!frame) continue;

        const uint64_t frame_seq = frame->seq();
        const uint64_t frame_pts = frame->pts_mono_ns();
        const int src_w = frame->width();
        const int src_h = frame->height();

        const uint64_t t0 = mono_ns();
        std::vector<DetectionBox> dets;
        bool ok = false;
        try {
            if (infer_fn_) {
                dets = infer_fn_(*frame.get());
                ok = true;
            } else if (rknn_hw_active_.load(std::memory_order_acquire) &&
                       core_idx >= 0 && static_cast<size_t>(core_idx) < cores_.size() &&
                       cores_[static_cast<size_t>(core_idx)]) {
                dets = run_hw_infer(*cores_[static_cast<size_t>(core_idx)], *frame.get(), &ok);
            } else {
                dets = mock_infer(*frame.get());
                ok = true;
            }
        } catch (...) {
            ok = false;
        }
        const uint64_t t1 = mono_ns();
        const uint32_t elapsed_us = static_cast<uint32_t>((t1 - t0) / 1000ULL);

        // Release DMA-BUF ref immediately once inference finishes so V4L2/pool slot
        // is recycled as early as possible (before touching result/stats mutexes).
        frame.reset();

        if (ok) {
            infer_ok_count_.fetch_add(1, std::memory_order_relaxed);
            if (core_idx >= 0 && core_idx < kMaxNpuCores) {
                core_infer_counts_[core_idx].fetch_add(1, std::memory_order_relaxed);
            }
        } else {
            infer_err_count_.fetch_add(1, std::memory_order_relaxed);
        }
        last_infer_us_.store(elapsed_us, std::memory_order_relaxed);

        // Update CLOCK_MONOTONIC latency window & throughput FPS under leaf stats_mutex_
        {
            std::lock_guard<std::mutex> lock(stats_mutex_);
            infer_latency_.record(elapsed_us);
            if (ok) {
                ++fps_window_frames_;
                if (fps_window_start_ns_ == 0) {
                    fps_window_start_ns_ = t1;
                } else if (t1 - fps_window_start_ns_ >= 500000000ULL) {
                    double sec = static_cast<double>(t1 - fps_window_start_ns_) / 1e9;
                    rknn_in_fps_ = static_cast<float>(static_cast<double>(fps_window_frames_) / sec);
                    fps_window_frames_ = 0;
                    fps_window_start_ns_ = t1;
                } else if (rknn_in_fps_ <= 0.0f && t1 > fps_window_start_ns_) {
                    double sec = static_cast<double>(t1 - fps_window_start_ns_) / 1e9;
                    if (sec >= 0.05) {
                        rknn_in_fps_ = static_cast<float>(static_cast<double>(fps_window_frames_) / sec);
                    }
                }
            }
        }

        // Publish standardized DetectionResult (monotonic frame_seq guard prevents
        // slower core from overwriting a newer frame's result).
        if (ok) {
            std::lock_guard<std::mutex> lock(result_mutex_);
            if (frame_seq >= latest_detection_.frame_seq) {
                DetectionResult res;
                res.frame_seq = frame_seq;
                res.pts_mono_ns = frame_pts;
                res.infer_us = elapsed_us;
                res.core_id = core_idx;
                res.src_width = src_w;
                res.src_height = src_h;
                res.boxes = dets;
                latest_detection_ = std::move(res);
            }
        }
    }
}

} // namespace edge_vision
