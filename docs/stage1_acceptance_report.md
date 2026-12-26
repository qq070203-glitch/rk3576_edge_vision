# RK3576 阶段一验收自检报告（单路视频零拷贝通流）

> **验收日期**：2026-12-24
> **目标平台**：NanoPi M5（RK3576），Ubuntu 24.04.4 LTS（Linux 6.1.141 aarch64）
> **申报目标值**：`1920×1080`、NV12 MPLANE、H.264（及 H.265 独立验证）、`30 FPS`（允许偏差 ±5%）、`4000 kbps CBR`、`GOP 30`、RTSP 端口 `8554`（`rtsp://<BOARD_IP>:8554/live/cam0`）
> **证据包目录**：`bench_logs/stage1_acceptance/`

---

## 0. 证据包索引

| 项目 | 证据文件 / 内容 | 状态 |
| :--- | :--- | :---: |
| 代码提交号 | `rk3576_edge_vision`: **`2cf4b45`**；`rk3576_ipc_ota`: **`5635a1c`** | ✅ |
| 构建命令全文 | `rm -rf build && cmake -S . -B build -DENABLE_MPP=ON -DENABLE_RGA=ON -DENABLE_ZLM=ON && cmake --build build -j$(nproc) && ./build/test_edge_vision_core` | ✅ |
| 板端干净构建日志 | `bench_logs/stage1_acceptance/01_clean_build.log`（ARM64 GCC 13.3.0，`-Wall -Wextra -Werror`，**零警告**，单测 **11/11 PASS**） | ✅ |
| 完整启动日志 | `bench_logs/stage1_acceptance/05_soak_30min_daemon.log`（L1–L28 完整启动至 `媒体注册:rtsp://__defaultVhost__/live/cam0`） | ✅ |
| H.264 & H.265 `ffprobe` | `bench_logs/stage1_acceptance/02_h264_h265_ffprobe.log`（双编码各 5s 真机硬编 + `ffprobe` + NALU 统计） | ✅ |
| LAN 拉流、首帧、重连、重启 | `bench_logs/stage1_acceptance/03_rtsp_reconnect_restart.log` + 3 张 1080p 解码截图 `03_rtsp_snapshot_1..3.jpg` | ✅ |
| 零拷贝 vs `memcpy` CPU 基线 | `bench_logs/stage1_acceptance/04_zerocopy_vs_memcpy_cpu.log` | ✅ |
| 30 分钟稳定性原始数据 | `bench_logs/stage1_acceptance/05_soak_30min.csv`（180 条 10s 间隔原始采样）+ `05_soak_30min_daemon.log` | ✅ |

---

## 1. 采集与零拷贝链路

- [x] **真实采集**：`/dev/video-camera0`（`rkisp_mainpath` / CAM415），`1920×1080 NV12 MPLANE`，非 Mock 源。
  - 证据：`05_soak_30min_daemon.log` L2：`[v4l2] started /dev/video-camera0: 1920x1080 NV12 (stride=1920x1080 size=3110400 bufs=8 DMA-BUF zero-copy)`。
- [x] **DMA-BUF 传递（热路径零整帧 `memcpy`）**：
  - V4L2 导出 DMA-BUF fd：`src/v4l2_capture.cpp` (`VIDIOC_EXPBUF`, `O_CLOEXEC | O_RDWR`)，零 CPU `mmap`。
  - RGA 硬件预处理纯 `fd→fd`：`src/rga_preprocess.cpp`（从 `/dev/dma_heap/system` 分配目标 DMA-BUF fd，`wrapbuffer_fd_t → wrapbuffer_fd_t` 调用 `imresize_t`）；证据：`05_soak_30min_daemon.log` L8 (`[rga] initialized fd->fd zero-copy dst DMA-BUF fd=37`) 及退出汇总 `rga_zc=1`。
  - MPP 硬件编码零拷贝导入：`src/mpp_encoder.cpp` (`MPP_BUFFER_TYPE_EXT_DMA`, `mpp_buffer_import`) 直接消费 V4L2 `dma_fd`。
  - **非帧拷贝如实说明**：MPP 编码输出后的压缩 NALU 码流（每帧 ~17 KB，非原始 3.11 MB YUV 帧）在用户态存入 `std::vector<uint8_t>`，用于喂入 `ZLMediaKit`（`mk_media_input_h264/h265`）与后续异步录像模块，属于压缩比特流边界，热路径原始图像帧零 `memcpy`。
- [x] **引用计数正确 & 退出零泄漏**：
  - `include/dmabuf_frame.hpp` + `src/dmabuf_frame.cpp` 使用原子引用计数（`ref_count_`），归零时自动回调 `V4L2Capture::on_frame_released` 执行 `VIDIOC_QBUF`；单测 `test_dmabuf_custom_reclaimer_and_stride` 通过（`01_clean_build.log`）。
  - 30 分钟实测退出：`dqbuf=54448 / qbuf=54456`（初始入队 8 + 回收 54448）、`qerr=0`、`inflight=0`（`05_soak_30min_daemon.log` L39）。
- [x] **背压不堵采集**：
  - `src/pipeline.cpp` 独立 V4L2 采集线程写入 1 槽丢旧保新邮箱（`CaptureMailbox`），旧帧在锁外释放触发 `VIDIOC_QBUF`，统计 `bp_drop`；30 分钟实测 `bp_drop=0`、`sw_drop=0`。

---

## 2. RGA + MPP 硬编码

- [x] **RGA 真启用**：`rga_api version 1.10.5_[11]`，`rga_zc=1`，30 分钟硬件执行 `rga_ok=54448 / rga_err=0`，单帧耗时 `~2.1 ms`（`03_rtsp_reconnect_restart.log` `Pre=2084us`）。
- [x] **MPP 真硬编（H.264 & H.265 均跑通）**：
  - 申报参数：`1920×1080`、`30 FPS`、`4000 kbps CBR`、`GOP 30`。
  - H.264 5s 实测（`02_h264_h265_ffprobe.log`）：`147 cap / 146 enc`，`mpp_ok=146 / mpp_idr=5 / mpp_err=0`，`ffprobe` 识别 `codec_name=h264, 1920x1080`，`SPS=4 / PPS=4 / IDR=5 / SLICE=141`。
  - H.265 5s 实测（`02_h264_h265_ffprobe.log`）：`147 cap / 146 enc`，`mpp_ok=146 / mpp_idr=5 / mpp_err=0`，`ffprobe` 识别 `codec_name=hevc, 1920x1080`，`VPS=4 / SPS=4 / PPS=4 / IDR=5 / TRAIL=141`。
  - **注（`IDR=5` 而参数集 `=4` 的原因）**：`MppEncoder::init()` 初始化时先调用了一次 `MPP_ENC_GET_HDR_SYNC` 拉取首帧头缓存至 `codec_header_`，裸流 `--dump-stream` 仅落盘后续 `encode_dmabuf` 输出（未重复写入 `codec_header_`），因此首帧 IDR 未重复计入、第 2–5 个周期 IDR 均完整携带内联参数集，故 H.264/H.265 均表现为 `IDR=5`、参数集 `=4`。
- [x] **时间戳单调性与帧率偏差**：
  - 30 分钟实测 `pts_reg=0`（0 次回退），`max_pts_gap_ms=33`（无停滞）。
  - 180 条 10s 采样 `cap_fps` / `str_fps`：`min=29.20, avg=30.03, max=30.60`，相对 30.0 FPS 偏差 `-2.67% ~ +2.00%`，全部在 ±5% 内（`05_soak_30min.csv`）。

---

## 3. ZLMediaKit 推流与拉流

- [x] **推流成功**：协议 RTSP（TCP/UDP），地址 `rtsp://<BOARD_IP>:8554/live/cam0`；日志见 `05_soak_30min_daemon.log` L27–L28 (`codec info: H264[1920/1080/30]`, `媒体注册:rtsp://__defaultVhost__/live/cam0`)。
- [x] **拉流出图 & 首帧耗时**：
  - Windows VLC 实时目视确认画面清晰流畅；
  - 跨局域网（WSL → RK3576）`ffprobe` 识别 `codec_name=h264, 1920x1080, r_frame_rate=30/1, probe_score=100`；
  - 3 次独立 `ffmpeg -fflags nobuffer -flags low_delay` 首帧解码落地耗时：**`124.6 ms`、`486.0 ms`、`511.9 ms`**（取决于接入时刻距下一 IDR 间隔，GOP=30 帧/1s），均输出完整 1080p JPEG 截图 `03_rtsp_snapshot_1..3.jpg`（`03_rtsp_reconnect_restart.log`）。
- [x] **端到端延迟实测方法与数值**：
  - 测量方法：板端 `CLOCK_MONOTONIC` 5 节点打点（`edge_ctl status`）+ 局域网 ICMP RTT（`ping -c 5 <BOARD_IP>`）+ 客户端 `ffmpeg` 低延迟首帧抓帧耗时。
  - 实测数值：板端采集→RGA→MPP→ZLM 推流端到端 **`P50=30.3 ms / P95=34.6 ms / P99=36.4 ms`**（30 分钟均值，见 `05_soak_30min.csv`），其中处理段 `RGA 2.08 ms + MPP 13.7 ms + ZLM 0.71 ms ≈ 16.5 ms`；局域网 RTT **`0.74 ms`**；加上客户端解码与默认缓冲（VLC 默认 1000 ms，调至 200 ms 后整链路 ~250 ms 级）。
- [x] **断线重连 & 进程重启恢复**：
  - `CLIENT_PULL_1_OK` → 断开等待 1s → `CLIENT_RECONNECT_PULL_2_OK`；
  - `pkill -TERM edge_vision` 优雅退出（`inflight=0`）→ 重启进程 → `AFTER_SERVER_RESTART_PULL_3_OK`（`03_rtsp_reconnect_restart.log`）。
- [x] **零手写 RTSP/RTP 协议栈**：全部通过 `/usr/local/lib/libmk_api.so`（ZLMediaKit C SDK）实现（`src/zlm_streamer.cpp`）。

---

## 4. 稳定性与资源（30 分钟连续运行：`05_soak_30min.csv`）

![Stage 1 30-Min Zero-Copy Soak](assets/stage1_soak30m.svg)

| 指标 | 最小值 | 平均值 | 最大值 | 起始值 → 结束值 | 判定 |
| :--- | :---: | :---: | :---: | :---: | :---: |
| 采集 / 推流 FPS | `29.20` | `30.03` | `30.60` | `29.20 → 30.00` | ✅ 无衰减（±5% 内） |
| 丢帧数（54,448 帧） | — | `0` | `0` | `bp_drop=0 / sw_drop=0` (0.000%) | ✅ 远低于 1% |
| `VmRSS` (KB) | `12,628` | `13,082` | `13,412` | `12,628 → 13,412`（预热后平稳） | ✅ 无单调泄漏 |
| `OpenFDs` | `47` | `52` | `53` | `47 → 53`（首轮拉流后恒定 52–53） | ✅ 无 FD 泄漏 |
| 进程 CPU（单核口径） | `23.69%` | `27.31%` | `35.52%` | 约占 8 核整机 `3.4%` | ✅ 详见下方 `memcpy` 对比 |
| SoC 温度 (°C) | `35.15` | `37.52` | `38.85` | `35.15 → 37.92` | ✅ 正常，无过热降频 |
| `E2E P50 / P99` (ms) | `29.9 / 33.3` | `30.3 / 36.4` | `31.0 / 42.9` | `31.0/42.2 → 30.5/33.5` | ✅ 稳定 |
| 崩溃 / 重启 / 黑匣子 / 脏读 | — | `0` | `0` | `PID 恒定 1894`，`Restarts=0` | ✅ 零异常 |
| 定时 LAN RTSP 拉流抽检 | — | — | — | 7/7 全部 `OK`（0/5/10/15/20/25/30 min） | ✅ 全程可拉流 |

- **零拷贝与 `memcpy` CPU 基线对比**（`04_zerocopy_vs_memcpy_cpu.log`）：
  - 在同一块 RK3576 上单独运行 1920×1080 NV12 @ 30 FPS 双跳 CPU `memcpy`（`186.6 MB/s`）微基准，仅内存拷贝本身就占 **`13.88%` 单核 CPU**；本零拷贝流水线包含采集+RGA+MPP+ZLM+SHM 全链路共占 `27.31%` 单核 CPU、`VmRSS` 稳定在 `13 MB` 级（同一条流水线开/关零拷贝的严格 A/B 对照留待收尾量化报告补充）。
- **日志 WARN/ERROR 逐条解释**（`05_soak_30min_daemon.log`）：
  - 30 分钟内业务/V4L2/RGA/MPP/SHM **零 WARN / 零 ERROR**；
  - 仅有 7 条 ZLMediaKit `W ... RtspSession.cpp:62 onError | RTSP播放器断开: connection reset by peer`（L29–L35），精确对应每 5 分钟一次的 `ffmpeg -frames:v 5` 自动化拉流抽检取满 5 帧后主动关闭 TCP 连接，属预期行为。

---

## 5. 文档与清单一致性

- [x] `rk3576_sp (1).md` 顶部看板与分阶段清单已同步更新，且每项勾选均指向本报告与 `bench_logs/stage1_acceptance/` 原始证据。
- [x] `rk3576_edge_vision/README.md` 核查通过：无未测虚报数字，被砍功能（RTCP ABR/强插 IDR、主子双码流、3A、ASoC、手写 RTSP/RTP 协议栈）均未被加回。
