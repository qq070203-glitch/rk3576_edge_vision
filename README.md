<div align="center">

# rk3576_edge_vision

**RK3576 边缘智能视觉终端 — 硬件零拷贝流水线 · 双核 NPU 动态 ROI · 断电安全预录 · 音画同步**

[![CI](https://github.com/qq070203-glitch/rk3576_edge_vision/actions/workflows/ci.yml/badge.svg?style=flat-square)](https://github.com/qq070203-glitch/rk3576_edge_vision/actions/workflows/ci.yml)
![Platform](https://img.shields.io/badge/Platform-RK3576%20%28NanoPi%20M5%29-0f172a?style=flat-square)
![C++17](https://img.shields.io/badge/C%2B%2B-17-2563eb?style=flat-square)
![Soak](https://img.shields.io/badge/12h%20Soak-0%20Hang%20%7C%200%20Leak-16a34a?style=flat-square)
![Power-Cut](https://img.shields.io/badge/Power--Cut-20%2F20%20PASS-7c3aed?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-0d9488?style=flat-square)

[系统架构](#一系统架构) · [核心指标](#二核心量化结果rk3576-真机实测) · [可视化看板](#三实验图表) · [模块与取舍](#四核心模块与技术选型) · [构建与测试](#五构建测试与复现) · [控制面仓库 →](https://github.com/qq070203-glitch/rk3576_ipc_ota)

</div>

> 面向 **FriendlyElec NanoPi M5（RK3576，Linux 6.1.141）** 的嵌入式 Linux C++17 视频终端，已完成从采集、硬编推流、双核 NPU 动态 ROI、断电安全预录到音画同步的全链路真机验证与 12 小时双进程联合拷机。核心工程聚焦：**① `DMA-BUF fd` 引用计数零拷贝生命周期与防背压解耦**、**② 双核 `RKNN INT8` 异步推理反哺 `MPP` 动态 ROI**、**③ `*.tmp + 双 fsync` 目录级断电安全预录**、**④ ALSA 热插拔自愈 + `Clock Drift` 音画同步 + 独立 UDP Jitter Buffer**。控制面联动 [rk3576_ipc_ota](https://github.com/qq070203-glitch/rk3576_ipc_ota) 实现业务假死自愈与应用层 A/B OTA 自动回滚。

---

## 一、系统架构

![rk3576_edge_vision Architecture](docs/assets/architecture.svg)

<details>
<summary><b>展开查看：双进程心跳监控、SIGSTOP 假死自愈与 OTA 回滚时序图（Mermaid）</b></summary>

```mermaid
sequenceDiagram
    participant W as edge_vision (Data Plane)
    participant S as SHM ABI v2.0 (Seqlock+CRC32)
    participant D as edge_daemon (Control Plane)
    participant WDT as /dev/watchdog (22s HW)

    loop Steady State (1 Hz Heartbeat / 1 s Keepalive)
        W->>S: Write FPS, NPU P99, XRUN, A/V offset
        D->>S: RO Read (verify seq + CRC32)
        D->>WDT: ioctl(WDIOC_KEEPALIVE)
    end
    Note over W,D: SIGSTOP Business Hang
    D->>S: Stale >= 5,022 ms
    D->>WDT: Pause keepalive
    D->>D: Blackbox (7.4 KB, cap 5 / 8 MB)
    D->>W: SIGKILL + 100 ms backoff restart
    W->>S: Resume healthy FPS
    D->>WDT: Resume keepalive
```

</details>

---

## 二、核心量化结果（RK3576 真机实测）

| 指标维度 | 实测结果 | 对比 / 裕度 | 报告 |
| :--- | :--- | :--- | :--- |
| **同流水线零拷贝 A/B**（1080p@30, 30 s） | CPU **`12.93%`** · Enc P50 **`8.89 ms`** | vs 单跳 `memcpy` `21.91%` / `12.91 ms`（省 **`8.98 pp`** CPU） | [stage5_perf](docs/stage5_perf_and_audio_report.md) |
| **`RGA → RKNN io_mem` 修复**（`zc_io_mem=0→1`） | CPU **`48.61%`** · NPU P99 **`29.19 ms`** | 修复 `ret=-4`：CPU **`-8.31 pp`**、`VmRSS -5.54 MB`、`FDs -18` | [stage5_perf](docs/stage5_perf_and_audio_report.md) |
| **12 小时双进程联合长稳** | **`1,295,965`** 帧（**`29.995 FPS`**），丢帧 **`0.00031%`** | 双核 RKNN `50%/50%`、`H08–H12` `VmRSS` 恒定 `66,516 KB`、`0 hang` | [stage5_soak12h](docs/stage5_soak12h_report.md) |
| **音画同步与热插拔**（Stage 4） | 12 h `\|av_off_ms\|` max **`2.101 ms`** | 低于 `40 ms` 目标 **19×**；拔麦 `-ENODEV` 静音兜底并自动重连 | [stage4_1](docs/stage4_1_acceptance_report.md) / [stage4_2](docs/stage4_2_acceptance_report.md) |
| **45 s 移动目标动态 ROI**（v1.0.1 真机） | 动态更新 **`234` 次** · 节流抑制 **`82.6%`** | 静止段 `0.38` vs 移动段 `6.15 upd/25f`，双核 `674/674`、`0` 错误 | [stage5_perf](docs/stage5_perf_and_audio_report.md) |
| **UDP Jitter Buffer**（模拟 + 内核 `tc netem`） | 模拟有效丢帧 **`26.99% → 6.71%`**；`netem` 迟到 **`-48.7%`** | 真机 `60±45 ms + 5% loss` PLC **`-38.1%`**，活跃期静音 **`0.00%`** | [stage4_3](docs/stage4_3_acceptance_report.md) / [stage5_perf](docs/stage5_perf_and_audio_report.md) |
| **20/20 真机物理拔电压测** | **`20 / 20 PASS`**（剔除未掉电 `r19`，`r21` 补足） | 基线 `fMP4`/`TS` 全解码 OK；87 次回滚后黑匣子仍 `5 份 / 84 KB` | [stage5_chaos](docs/stage5_chaos_powercut_report.md) |

---

## 三、实验图表

> 所有图表由零依赖脚本 [`bench/generate_charts.py`](bench/generate_charts.py) 从 `bench_logs/` 原始 CSV 确定性生成（`python3 bench/generate_charts.py`）。

### 3.1 12 小时双进程联合长稳仪表盘（42,891 / 42,422 / 2,850 采样）
![12h Joint Soak Dashboard](docs/assets/stage5_soak12h_dashboard.svg)

### 3.2 同流水线零拷贝 A/B、`RGA → RKNN` 修复与 v1.0.1 动态 ROI / `tc netem` 实测
![Stage 5 Zero-Copy A/B and RKNN Fix](docs/assets/stage5_zerocopy_ab_and_rknn.svg)

![v1.0.1 Dynamic ROI and tc netem](docs/assets/v101_dynamic_roi_and_netem.svg)

<details>
<summary><b>展开查看更多实验图表（5 张）：H01–H12 逐小时矩阵 · 20/20 物理拔电台账 · 热插拔与音画同步 · Jitter Buffer · 阶段一 30m 基线</b></summary>

#### H01–H12 逐小时稳定性剖面矩阵（H08–H12 内存零增长平台）
![12h Soak Hourly Summary](docs/assets/stage5_soak12h_hourly_summary.svg)

#### 20/20 真机物理拔电逐轮台账（`r19` 未真掉电已剔除，由 `r21` 补足）
![Stage 5 20x Physical Power-Cut Ledger](docs/assets/stage5_chaos_powercut.svg)

#### USB 麦克风热插拔自愈（30 s）与 Clock Drift 音画同步（120 s）
![Stage 4 USB Hotplug and Clock Drift A/V Sync](docs/assets/stage4_hotplug_and_avsync.svg)

#### 独立 UDP Jitter Buffer：`fixed_2f` vs `adaptive`（链路/缓冲模拟口径）
![Stage 5 Audio UDP Jitter Buffer](docs/assets/stage5_audio_jitter_buffer.svg)

#### 阶段一基线：30 分钟单路视频零拷贝通流（54,448 帧，0 丢帧）
![Stage 1 30-Min Zero-Copy Soak](docs/assets/stage1_soak30m.svg)

</details>

---

## 四、核心模块与技术选型

| 自研核心模块 | 集成的外部依赖 | 职责定位 |
| :--- | :--- | :--- |
| `DmaBufFrame`（RAII + 原子引用计数，归零 `VIDIOC_QBUF`） | `V4L2` / `RK RGA` / `RK MPP` | 视频热路径零整帧拷贝与内存生命周期闭环 |
| 单槽丢旧保新邮箱 + 双核 `RKNN INT8` `zc_io_mem=1` 直喂 | `librknnrt` | 隔离慢速 NPU 推理，消除 `ret=-4` CPU 拷贝回退 |
| `RoiController`（映射、裁剪、死区节流、500 ms 超时清空） | `ByteTrack-cpp`（MIT，保留 `LICENSE`） | 跟踪结果反哺 `MPP` 动态 ROI 码率倾斜 |
| `AsyncRecorder`（5 s IDR 预录 + 双 `fsync` 原子落盘） | `FFmpeg libavformat/libavcodec`（`DT_RPATH` 隔离） | 异步封装 `fMP4 / MPEG-TS`，断电不损历史录像 |
| `AudioCapture` / `AvSyncController` / `AudioJitterBuffer` | `ALSA (libasound)`、`ZLMediaKit`、`Eigen3` | 动态设备匹配、热插拔静音兜底、OLS 漂移补偿与弱网重排 |

**范围与设计取舍**：
- 聚焦把单路主码流的零拷贝调度、音画同步与高可用做透，暂不引入主/子双码流；码率控制采用“告警事件驱动 + 动态 ROI”，避免局域网播放器场景下 `RTCP ABR` 反馈滞后引发抖动。
- 音频侧聚焦采集容错、时钟漂移补偿与独立 UDP 弱网缓冲（与 `ZLMediaKit` 内部 RTP 缓冲解耦），不涉足 3A 音效算法与内核 ASoC 驱动。

### 已知限制与待办
- **缺少 `FP16` vs `INT8` 推理对比**：板端仅预置 INT8 量化模型（`yolov8n.rknn`），无 FP16 模型或源 ONNX。
- **缺少 `Linux perf` 火焰图**：板端内核 `6.1.141` 无匹配 `linux-tools`，改用 `CLOCK_MONOTONIC` 分段打点与 `/proc/<pid>/stat` 量化。
- **单测框架待迁移**：当前使用自研 C++ 单测入口 `src/test_core.cpp`（未迁 `GoogleTest`）；已改为不受 `NDEBUG` 影响的 `CHECK()` 宏并接入 `ctest`，支持 `Debug` 与 `Release` 双模式运行。
- **Jitter Buffer 口径区分**：已完成**链路/缓冲模拟（`link_buffer_sim`）**与 **RK3576 真实内核 `tc netem` UDP 回环（`kernel_tc_netem_udp_lo`）**两套对照验证，暂未做跨运营商公网端到端测试。

---

## 五、构建、测试与复现

```bash
# 宿主机验证（Makefile 为 CMake 薄封装，Debug / Release 均支持 ctest）
make test && make test-release
./build/bench_audio_jb

# ASan/UBSan 与 TSan（via CMake，与 CI 一致）
cmake -S . -B build_asan -DCMAKE_BUILD_TYPE=Debug -DENABLE_ALSA=ON \
  -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" \
  -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined"
cmake --build build_asan -j$(nproc) && ASAN_OPTIONS=detect_leaks=1 ./build_asan/test_edge_vision_core

# RK3576 板端全硬件构建（DT_RPATH 自动隔离系统 libav*）
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DENABLE_MPP=ON -DENABLE_RGA=ON -DENABLE_RKNN=ON \
  -DENABLE_FFMPEG=ON -DENABLE_ZLM=ON -DENABLE_ALSA=ON
cmake --build build -j$(nproc)

# 一键复现全部 CSV 矢量 SVG 图表（零第三方依赖）
python3 bench/generate_charts.py
```

### 全阶段验收报告索引
| 阶段 | 主题 | 报告 |
| :--- | :--- | :--- |
| 阶段一 | 单路视频零拷贝通流（30 min） | [stage1_acceptance_report.md](docs/stage1_acceptance_report.md) |
| 阶段二 | 双核 RKNN + 动态 ROI + 双 `fsync` 预录 | [stage2_acceptance_report.md](docs/stage2_acceptance_report.md) |
| 阶段四 4.1 | ALSA 动态匹配、XRUN 与热插拔自愈 | [stage4_1_acceptance_report.md](docs/stage4_1_acceptance_report.md) |
| 阶段四 4.2 | Clock Drift 音画同步与双轨拼接 | [stage4_2_acceptance_report.md](docs/stage4_2_acceptance_report.md) |
| 阶段四 4.3 | UDP Jitter Buffer 模拟压测与 `NDEBUG` 审计 | [stage4_3_acceptance_report.md](docs/stage4_3_acceptance_report.md) |
| 阶段五 1/2 | 零拷贝 A/B、RKNN `io_mem` 修复与音频汇总 | [stage5_perf_and_audio_report.md](docs/stage5_perf_and_audio_report.md) |
| 阶段五 4 | 12 小时联合长稳拷机与逐小时曲线 | [stage5_soak12h_report.md](docs/stage5_soak12h_report.md) |
| 阶段五 5 | 混沌灾难注入与 20/20 物理拔电 | [stage5_chaos_powercut_report.md](docs/stage5_chaos_powercut_report.md) |

---

Released under the [MIT License](LICENSE). Third-party `ByteTrack-cpp` retains its original [MIT License](third_party/ByteTrack-cpp/LICENSE).
