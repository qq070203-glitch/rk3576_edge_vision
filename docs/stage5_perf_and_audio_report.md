# 阶段五 · 第 1、2 组验收报告：零拷贝 A/B、RGA→RKNN 零拷贝优化与音频同步/抗抖动汇总

> **日期**：2026-12-25  
> **仓库与分支**：`rk3576_edge_vision` 分支 `feat/stage5-acceptance`（基线 `main@44b687c`）  
> **ABI 守恒**：`include/ipc_schema.h` **零修改**（ABI v2.0）  
> **原始证据目录**：`bench_logs/stage5_perf/`、`bench_logs/stage5_audio/`（以及阶段四 `stage4_2_acceptance/`、`stage4_3_acceptance/`，`.gitignore` 已排除）  
> **安全边界**：不含任何内网 IP、SSH 别名、密钥或凭据。

---

## 一、 第 1 组：同流水线零拷贝 A/B 与 RGA→RKNN 优化前后对比

![Stage 5 Zero-Copy A/B and RKNN io_mem Fix](assets/stage5_zerocopy_ab_and_rknn.svg)

### 1.1 测试环境
- **平台**：FriendlyElec NanoPi M5（RK3576，`aarch64`），Linux `6.1.141`，GCC `13.3.0`，**Release（`-O3`）构建**，全硬件开关开启
- **输入源**：真实摄像头 `/dev/video-camera0`（`1920×1080` NV12 MPLANE，`30 FPS`，`4000 kbps CBR`，`GOP 30`，H.264）
- **采样口径**：每秒读取 `/proc/<pid>/stat`（单核等价 CPU%）、`/proc/<pid>/status`（`VmRSS`）、`/proc/<pid>/fd`、`thermal_zone0`（`soc-thermal`）及共享内存 `IpcTelemetryPayload`；剔除前 3 秒预热期取稳态均值，完整逐秒 CSV 均已归档

### 1.2 同流水线严格 A/B：DMA-BUF 零拷贝（`mpp_zc=1`） vs 单跳 CPU `memcpy`（`mpp_zc=0`）
配置：`config/stage1_acceptance.conf`、`--rtsp-port 0`（关闭 RTSP/NPU/音频以隔离采集→编码路径），各运行 `30 s`（均 `897 cap / 896 enc`，`dqbuf=897 / qbuf=905 / qerr=0 / inflight=0`，`bp_drop=0 / pts_reg=0 / max_pts_gap_ms=33`，稳态样本 `n=27`）。
- `--bench-cpu-copy` 为显式 opt-in 压测开关，路径为 `DMA-BUF mmap + DMA_BUF_IOCTL_SYNC + 单跳 memcpy -> mpp_buffer_get()`（30 s 累计拷贝 **`2,657.8 MB`** = `88.6 MB/s`）。

| 指标 | DMA-BUF 零拷贝（`mpp_zc=1`） | 单跳 CPU `memcpy`（`mpp_zc=0`） | 差值（`memcpy` 相对零拷贝） |
| :--- | :---: | :---: | :---: |
| 单核等价 CPU% | **`12.93%`** | `21.91%` | **`+8.98 pp`（`+69.5%`）** |
| `VmRSS`（KB） | **`29,772`** | `32,800` | **`+3,028 KB`（`+2.96 MB`）** |
| `OpenFDs` | **`38.0`** | `39.0` | `+1` |
| FPS | `30.01` | `29.99` | 一致 |
| `Enc P50 / P99`（ms） | **`8.89 / 11.42`** | `12.91 / 15.94` | **`+4.02 / +4.52 ms`（`+45.2% / +39.6%`）** |
| `E2E P50 / P95 / P99`（ms） | **`31.13 / 33.29 / 34.36`** | `32.19 / 35.52 / 36.97` | **`+1.06 / +2.23 / +2.61 ms`** |
| `soc-thermal`（°C） | `37.92` | `37.92` | 短时 30 s 持平 |

- **数据一致性解释**：`Enc P50` 增加 `+4.02 ms` 而 `E2E P50` 仅增加 `+1.06 ms`，因 V4L2 采集按 `30 FPS`（`33.3 ms` 周期）硬节拍驱动，部分编码耗时增长被 `Cap` 等待窗口吸收；单跳拷贝本身直接增加约 **`4.0 ms/帧`** 编码段耗时与 **`+8.98%`** 单核 CPU（初测 `ab_zerocopy_v1` `12.20%` vs `ab_cpucopy_v1` `21.88%` 高度可复现）。

### 1.3 优化前后对比：修复 `rknn_set_io_mem ret=-4`（`zc_io_mem=0 -> 1`）
- **根因**：原实现从 `/dev/dma_heap/system` 分配 fd 后以 `virt_addr=nullptr` 调用 `rknn_create_mem_from_fd()`，触发 `RKNN_ERR_MALLOC_FAIL (-4)` 并回退至 `rknn_inputs_set()`（每帧 `1.2 MB` RGB888 CPU 拷贝）。
- **修复**：改为 `rknn_create_mem(ctx, max(expected_bytes, in_attr.size_with_stride))` 分配 NPU 一致性内存并直接将 `in_mem->fd` 交给 `RgaPreprocessor::nv12_dmabuf_to_rgb888_to_fd()`（`include/rga_preprocess.hpp`、`src/rga_preprocess.cpp`、`src/npu_worker.cpp`）。
- **实测对比**（`1080p@30fps H.264 4Mbps` + 双核 RKNN INT8 `yolov8n.rknn` + `--enable-roi`，各 `20 s`，稳态 `n=17`，均 `599 cap / 598 enc / rknn_ok=598 (c0=299, c1=299) / rknn_drop=0 / rknn_err=0`）：

| 指标 | 优化前（`zc_io_mem=0`，`ret=-4` 回退） | 优化后（`zc_io_mem=1`，RGA `fd->fd` 直喂） | 差值 |
| :--- | :---: | :---: | :---: |
| 单核等价 CPU% | `56.92%` | **`48.61%`** | **`-8.31 pp`（`-14.6%`）** |
| `VmRSS`（KB） | `61,960` | **`56,288`** | **`-5,672 KB`（`-5.54 MB` / `-9.2%`）** |
| `OpenFDs` | `65.1` | **`47.1`** | **`-18` FDs** |
| `NPU P50`（ms） | `28.34` | **`25.41`** | **`-2.93 ms`（`-10.3%`）** |
| `NPU P99`（ms） | `33.92`（终态 `31.73`） | **`29.19`**（终态 `29.32`） | **`-4.73 ms`（`-13.9%`）** |
| `E2E P50 / P99`（ms） | `31.69 / 34.11` | `31.89 / 35.78` | 持平（板端 NPU 异步解耦不堵主路） |
| `-4` 回退告警 | 双核各 1 条 WARN | **0 条告警** | 彻底消除 |

### 1.4 移动目标 45 s 动态 ROI 实测（v1.0.1 真机补测，2026-12-26）

![v1.0.1 Dynamic ROI and tc netem](assets/v101_dynamic_roi_and_netem.svg)

在真实摄像头移动目标场景下运行 `45 s` 全模块联调（`--enable-npu --enable-roi --enable-prerecord`，`1080p@30 H.264 4 Mbps CBR`，原始证据 `bench_logs/v101_dynamic_roi/`）：
- **全流程吞吐与负载均衡**：编码 `1,344` 帧（`mpp_zc=1, mpp_cp_frm=0`，`54` I 帧均值 `93.2 KB` / `1,290` P 帧均值 `16.2 KB`，总码流 `26.55 MB`），双核 RKNN 推理 `1,348` 次（**`c0=674 / c1=674`** 精确 50/50 均衡，`rknn_in_fps=29.85 FPS`、`rknn_p99_ms=28.08 ms`、`rknn_drop_cnt=0`、`rknn_err=0`）。
- **动态 ROI 更新与死区节流**：全程 `53` 个 25 帧心跳窗口中 `51/53` 存在活跃跟踪目标，累计 **`roi_updates_total=234`**、**`roi_throttled_total=1,110`（82.6% 冗余更新抑制）**、**`roi_apply_err_cnt=0`**。
  - **目标静止段（`15–21 s`，目标在画面内静置）**：均值 `0.38 upd / 25 帧`（约 `0.45 Hz`，**98.5% 死区抑制**），窗口均码率 `4,569.3 kbps`。
  - **目标持续移动段（`22–44 s`）**：均值 `6.15 upd / 25 帧`（约 `7.4 Hz` 实时跟踪刷新），窗口均码率 `4,782.2 kbps`（峰值 `5,920.3 kbps`）。
  - **无目标回落**：短暂无检出窗口（如 `seq=825`、`seq=1150`）`tracks=0` 时 `roi` 同步清零（`roi=0`），目标重现后自动恢复跟踪。
- **同步与预录联跑**：`av_off_ms=0.06 ms`（最大偏差 `1.53 ms`）、`drift_ppm=-17.27`、`xrun=0`；触发报警自动原子落盘 `alarm_0001_000.mp4`（`6.02 MB`，`finalize_ms=133 ms`，`fsync_ok=1/1`，`rec_splice_ms=0.00 ms`）。

### 1.5 诚实缺口说明（未达成项不虚报）
- **`FP16` vs `INT8` 推理对比**：板端仅预置 INT8 量化模型（`yolov8n.rknn`），无 `FP16` `.rknn` 或源 `.onnx` 文件，本阶段**未实测 FP16**。
- **`Linux perf` 火焰图**：板端内核为 `6.1.141`，未预装 `perf`，apt 源仅提供 `linux-tools-6.8.0`，版本不匹配，本阶段**未采集 `perf` 火焰图**；上述优化前后对比采用 `CLOCK_MONOTONIC` 节点打点 + `/proc/<pid>/stat` 口径量化。

---

## 二、 第 2 组：音频同步与弱网抗抖动汇总

### 2.1 长时真机音画同步（Step 4.2 实测复核 + 12s 全链路冒烟）
- **120 s 真机实测**（`docs/stage4_2_acceptance_report.md`）：`KT USB Audio` 相对晶振漂移 **`-30.84 ppm`**（`-1.85 ms/min`），`resample_ratio=0.999969`，稳态 `av_off_ms=-0.02 ms`、全程最大 **`2.73 ms`**（远低于 `40 ms` 目标），`av_a_reg=0 / av_v_reg=0 / audio_realloc=0`；`fMP4`（15.04 s）与 `MPEG-TS`（15.04 s）预录拼接处 `rec_splice_ms=0.00 ms`（`fMP4` `start_diff=0.00 ms / end_diff=-23.79 ms`）。
- **12 s 全模块联合冒烟（含 `zc_io_mem=1` + RTSP + ALSA + FFmpeg）**：`audio_hw=1 audio_mode=1 dev=plughw:2,0`、`audio_pcm=600`（`600×20 ms = 12.00 s`）、`audio_xrun=0`、`audio_realloc=0`、`av_off_ms=-0.13 ms`、`av_max_off_ms=0.33 ms`、`drift_ppm=-31.64`、`rknn_ok=357 (c0=179 / c1=178)`、`rknn_drop=0`、`zlm_frm=357`。
- **12 小时联合长稳同步曲线**：随 Step 5.5 12h 拷机同步采集 `--av-sync-csv` 归档。

### 2.2 UDP 弱网 Jitter Buffer（链路/缓冲模拟口径，增补 `active_stream_only` 剔除流尾排空静音）

![Stage 5 Audio UDP Jitter Buffer](assets/stage5_audio_jitter_buffer.svg)
- 规格：`16 kHz / S16_LE / 1ch / 20 ms`，`600` 帧（`12.0 s`），固定种子 `20261224`。**宿主机与 RK3576 ARM64 Release CSV 比特级一致**（`bench_logs/stage5_audio/01_board_audio_jb_active.csv`）。
- **活跃期口径定义**：严格统计 `[first_real_pkt, last_real_pkt]` 区间，剥离初始化预缓冲与发送结束后的 16 帧排空静音，同时保留原全窗口 `stall_rate_pct` 供透明对照。

| 场景 | 模式 | 乱序重排 | 迟到丢弃 | 总丢包率 | PLC 帧 | 全窗口静音率 | **稳态活跃期静音帧 (卡顿率)** | 输出 PTS 抖动 | 平均缓冲延迟 | 终态水位 |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | :---: | ---: | ---: | ---: |
| `clean_lan` | `fixed_2f` | 0 | 0 | 0.83% | 3 | 0.33% | `0 (0.00%)` | `0.000 ms` | `40.0 ms` | 2 |
| `clean_lan` | `adaptive` | 0 | 0 | 2.28% | 3 | 1.79% | **`0 (0.00%)`** | `0.000 ms` | `43.2 ms` | 2 |
| `reorder_10pct` | `fixed_2f` | 3 | 61 | 10.91% | 64 | 0.33% | `0 (0.00%)` | `0.000 ms` | `40.0 ms` | 2 |
| `reorder_10pct` | `adaptive` | 49 | 9 | 3.75% | 12 | 1.79% | **`0 (0.00%)`** | `0.000 ms` | `76.1 ms` | 4 |
| `weak_5loss_10reorder_30jit` | `fixed_2f` | 66 | 130 | 26.99% | 157 | 0.99% | `4 (0.67%)` | `0.000 ms` | `40.0 ms` | 2 |
| `weak_5loss_10reorder_30jit` | `adaptive` | 151 | 1 | **6.71%** | **32** | 1.47% | **`0 (0.00%)`** | `0.000 ms` | `124.1 ms` | 6 |
| `burst_jitter_20_to_60ms` | `fixed_2f` | 71 | 107 | 21.69% | 121 | 1.66% | `8 (1.34%)` | `0.000 ms` | `40.0 ms` | 2 |
| `burst_jitter_20_to_60ms` | `adaptive` | 164 | 3 | **5.56%** | **25** | 1.47% | **`0 (0.00%)`** | `0.000 ms` | `162.4 ms` | 8 |

- 全场景 `pts_regressions=0`、`pcm_buffer_reallocs=0`；**严格声明本表为链路/缓冲模拟口径（`link_buffer_sim`），非公网端到端测试**。

### 2.3 真实内核 `tc netem` UDP 回环 Jitter Buffer 实测（`kernel_tc_netem_udp_lo`，2026-12-26）
- 为与上表纯用户态模拟口径严格区分，v1.0.1 在 `bench_audio_jb` 中增加 `--udp-netem` 模式：在 RK3576（Linux `6.1.141`）`lo` 网卡挂载真实内核 `tc qdisc netem`，以 20 ms 节拍经真实 POSIX UDP socket 收发 `652 B` 数据报（每场景 `400` 帧 / `8.0 s`），将同一份内核实收轨迹同时送入 `fixed_2f`（固定 40 ms）与 `adaptive`（动态 40–240 ms）做配对 A/B（原始证据 `bench_logs/v101_netem_jb/v101_netem_jb.csv`）：

| 内核 `tc netem` 场景 | 实收 UDP 包 | 模式 | 乱序重排 | 迟到丢弃 (`late`) | PLC 补偿帧 | 活跃期静音卡顿 | 实测抖动 (ms) | 平均缓冲延迟 (ms) | 终态水位 |
| :--- | :---: | :---: | ---: | ---: | ---: | :---: | ---: | ---: | ---: |
| `netem_clean_lo`（无损伤） | 400/400 | `fixed_2f` / `adaptive` | 0 / 0 | 0 / 0 | 3 / 3 | `0 / 0 (0.00%)` | 0.01 | 40.0 / 44.8 | 2 / 2 |
| `delay 20ms 10ms` (normal) | 400/400 | `fixed_2f` / `adaptive` | 32 / 32 | 0 / 0 | 3 / 3 | `0 / 0 (0.00%)` | 11.94 | 40.0 / 74.3 | 2 / 4 |
| `delay 25ms 15ms loss 5%` | 380/400 | `fixed_2f` / `adaptive` | 70 / 70 | 1 / 1 | 23 / 23 | `0 / 0 (0.00%)` | 22.88 | 40.0 / 94.5 | 2 / 5 |
| `delay 30ms 20ms loss 5% reorder 10%` | 379/400 | `fixed_2f` / `adaptive` | 46 / 46 | 0 / 0 | 23 / 24 | `0 / 0 (0.00%)` | 17.37 | 40.0 / 83.8 | 2 / 4 |
| **`delay 60ms 45ms loss 5%`** | 383/400 | `fixed_2f` | 111 | 78 | 97 | `0 (0.00%)` | 46.92 | 40.0 | 2 |
| **`delay 60ms 45ms loss 5%`** | 383/400 | **`adaptive`** | **145** | **40 (-48.7%)** | **60 (-38.1%)** | **`0 (0.00%)`** | 53.97 | 176.6 | **11** |

- 全场景 `out_pts_jitter_ms=0.000 ms`、`pts_regressions=0`、`pcm_buffer_reallocs=0`。在重度内核抖动（`60±45 ms + 5% loss`）下，`adaptive` 将迟到丢弃降低 **48.7%**、PLC 帧减少 **38.1%**，验证了在真实内核协议栈抖动/丢包下的有效性。
