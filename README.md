<div align="center">

# rk3576_edge_vision

**RK3576 边缘智能视觉终端 — 硬件零拷贝流水线 · 双核 NPU 动态 ROI · 断电安全预录 · 音画同步**

![Platform](https://img.shields.io/badge/Platform-RK3576%20%28NanoPi%20M5%29-0f172a?style=flat-square)
![C++17](https://img.shields.io/badge/C%2B%2B-17-2563eb?style=flat-square)
![Zero-Copy](https://img.shields.io/badge/Video-1080p%4030%20DMA--BUF%20Zero--Copy-0d9488?style=flat-square)
![Soak](https://img.shields.io/badge/12h%20Soak-0%20Hang%20%7C%200%20Leak-16a34a?style=flat-square)
![Power-Cut](https://img.shields.io/badge/Power--Cut-20%2F20%20Real%20Reboots%20PASS-7c3aed?style=flat-square)
![ABI](https://img.shields.io/badge/IPC%20ABI-v2.0-ea580c?style=flat-square)

[架构图](#一系统架构一眼看懂) · [核心量化指标](#二核心量化结果rk3576-真机实测) · [可视化看板](#三核心可视化看板) · [工程边界](#四工程边界我亲手写了什么-vs-复用了什么) · [构建与复现](#五构建测试与图表复现) · [控制面联动仓库 →](https://github.com/qq070203-glitch/rk3576_ipc_ota)

</div>

> **30 秒速览（给面试官）**：这是一个在 **FriendlyElec NanoPi M5（RK3576，Linux 6.1.141）** 真机上跑完 **阶段一～五全部验收** 的嵌入式 Linux C++ 视频终端。外围协议/封装全部复用行业标准库（ZLMediaKit、FFmpeg、ByteTrack-cpp MIT、ALSA），只死磕 **4 个核心工程难题**：**① `DMA-BUF fd` 引用计数零拷贝生命周期与防背压解耦**、**② 双核 `RKNN INT8` 异步推理反哺 `MPP` 动态 ROI**、**③ `*.tmp + 双 fsync` 目录级断电安全预录**、**④ ALSA 热插拔自愈 + `Clock Drift` 音画同步 + 独立 UDP Jitter Buffer**。控制面联动 [rk3576_ipc_ota](https://github.com/qq070203-glitch/rk3576_ipc_ota) 完成假死自愈与 30 s A/B OTA 自动回滚。

---

## 一、系统架构（一眼看懂）

![rk3576_edge_vision Architecture](docs/assets/architecture.svg)

<details>
<summary><b>展开查看：双进程心跳监控、SIGSTOP 假死自愈与 OTA 30 秒试用回滚时序图（Mermaid）</b></summary>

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

| 指标维度 | 实测结果 | 对比 / 裕度 | 原始报告 |
| :--- | :--- | :--- | :--- |
| **同流水线零拷贝 A/B**（1080p@30, 30 s） | CPU **`12.93%`** · Enc P50 **`8.89 ms`** | vs 单跳 `memcpy` `21.91%` / `12.91 ms`（省 **`8.98 pp`** CPU） | [stage5_perf](docs/stage5_perf_and_audio_report.md) |
| **`RGA → RKNN io_mem` 修复**（`zc_io_mem=0→1`） | CPU **`48.61%`** · NPU P99 **`29.19 ms`** | 修复 `ret=-4`：CPU **`-8.31 pp`**、`VmRSS -5.54 MB`、`FDs -18` | [stage5_perf](docs/stage5_perf_and_audio_report.md) |
| **12 小时双进程联合长稳** | **`1,295,965`** 帧（**`29.995 FPS`**），丢帧 **`0.00031%`** | 双核 RKNN `50%/50%`、`H08–H12` `VmRSS` 恒定 `66,516 KB`、`0 hang` | [stage5_soak12h](docs/stage5_soak12h_report.md) |
| **音画同步与热插拔**（Stage 4） | 12 h `\|av_off_ms\|` max **`2.101 ms`** | 低于 `40 ms` 目标 **19×**；拔麦 `-ENODEV` 静音兜底并自动重连 | [stage4_1](docs/stage4_1_acceptance_report.md) / [stage4_2](docs/stage4_2_acceptance_report.md) |
| **UDP Jitter Buffer**（链路/缓冲模拟） | 弱网丢包 **`26.99% → 6.71%`**，PLC **`157 → 32`** | 稳态活跃期静音卡顿率 **`0.00%`**，`pts_reg=0` | [stage4_3](docs/stage4_3_acceptance_report.md) |
| **20/20 真机物理拔电混沌压测** | **`20 / 20 PASS`**（诚实剔除未掉电 `r19`） | 基线 `fMP4`/`TS` 全解码 OK；87 次 OTA 回滚后黑匣子仍 `5 份 / 84 KB` | [stage5_chaos](docs/stage5_chaos_powercut_report.md) |

---

## 三、核心可视化看板

> 所有图表均由零依赖脚本 [`bench/generate_charts.py`](bench/generate_charts.py) 从 `bench_logs/` 原始 CSV 确定性生成（`python3 bench/generate_charts.py`）。

### 3.1 12 小时双进程联合长稳仪表盘（42,891 / 42,422 / 2,850 采样）
![12h Joint Soak Dashboard](docs/assets/stage5_soak12h_dashboard.svg)

### 3.2 同流水线零拷贝 A/B 与 `RGA → RKNN` `io_mem` 修复对比
![Stage 5 Zero-Copy A/B and RKNN Fix](docs/assets/stage5_zerocopy_ab_and_rknn.svg)

<details>
<summary><b>展开查看更多实验图表（5 张）：H01–H12 逐小时矩阵 · 20/20 物理拔电台账 · 热插拔与音画同步 · Jitter Buffer · 阶段一 30m 基线</b></summary>

#### H01–H12 逐小时稳定性剖面矩阵（证明 H08–H12 平台零增长，而非只报首尾两点）
![12h Soak Hourly Summary](docs/assets/stage5_soak12h_hourly_summary.svg)

#### 20/20 真机物理拔电逐轮台账（`r19` 未真掉电已诚实剔除，由 `r21` 补足）
![Stage 5 20x Physical Power-Cut Ledger](docs/assets/stage5_chaos_powercut.svg)

#### USB 麦克风热插拔自愈（30 s）与 Clock Drift 音画同步（120 s）
![Stage 4 USB Hotplug and Clock Drift A/V Sync](docs/assets/stage4_hotplug_and_avsync.svg)

#### 独立 UDP Jitter Buffer：`fixed_2f` vs `adaptive`（链路/缓冲模拟口径）
![Stage 5 Audio UDP Jitter Buffer](docs/assets/stage5_audio_jitter_buffer.svg)

#### 阶段一基线：30 分钟单路视频零拷贝通流（54,448 帧，0 丢帧）
![Stage 1 30-Min Zero-Copy Soak](docs/assets/stage1_soak30m.svg)

</details>

---

## 四、工程边界：我亲手写了什么 vs 复用了什么

| 亲手实现的核心工程（面试深挖重点） | 直接复用的行业标准库（不造轮子） | 明确裁剪（严禁加回） |
| :--- | :--- | :--- |
| `RAII + 原子引用计数` `DMA-BUF` 池（归零自动 `VIDIOC_QBUF`） | `ZLMediaKit`（`libmk_api.so` RTSP） | `RTCP ABR` / 强插 `IDR` |
| 单槽丢旧保新邮箱 + 双核 `RKNN INT8` `zc_io_mem=1` 直喂 | `FFmpeg (libavformat/libavcodec)`（`DT_RPATH` 隔离） | 主 / 子双码流 |
| `RoiController`（坐标映射、裁剪、死区节流、超时清空） | `ByteTrack-cpp`（MIT，保留 `LICENSE`） | 3A 算法（AEC/ANS/AGC） |
| `*.tmp → fsync → rename → dir fsync` 断电预录线程 | `ALSA (libasound)`、`Eigen3`、`systemd` | ASoC 驱动开发 |
| `AvSyncController`（OLS 漂移补偿）+ 独立 `AudioJitterBuffer` | 共享 `include/ipc_schema.h`（ABI v2.0） | 手写 RTSP/RTP/Muxer |

### 诚实保留项（未达成绝不虚报）
- **`FP16` vs `INT8`**：板端仅预置 INT8 量化模型（`yolov8n.rknn`），未实测 FP16。
- **`Linux perf` 火焰图**：内核 `6.1.141` 无匹配 `linux-tools`，改用 `CLOCK_MONOTONIC` 节点打点 + `/proc/<pid>/stat`。
- **动态多目标非空 ROI 码率倾斜曲线**：静置镜头 `tracker_active_tracks=0`，待现场造景补测。
- **单测框架**：仍为自研 C++ 入口（`src/test_core.cpp`，未迁 `GoogleTest`），含 36 处 `assert(副作用)`，须用 **`Debug`** 构建运行 `test_edge_vision_core`。
- **Jitter Buffer 口径**：明确为**链路/缓冲模拟口径**，非公网端到端测试。

---

## 五、构建、测试与图表复现

```bash
# 宿主机验证（test_edge_vision_core 请使用 Debug 构建）
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug -DENABLE_ALSA=ON
cmake --build build -j$(nproc)
./build/test_edge_vision_core && ./build/bench_audio_jb
make test-asan && make test-tsan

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
