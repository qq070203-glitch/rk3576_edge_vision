# rk3576_edge_vision（RK3576 边缘智能视觉终端）

> **当前状态**：**阶段一～五全部完成验收并合入 `main`**（基于 NanoPi M5 / RK3576 真机完成单机全链路压测、12 小时双进程联合长稳拷机与 20/20 物理拔电混沌验证；联动控制面见 [rk3576_ipc_ota](https://github.com/qq070203-glitch/rk3576_ipc_ota)）。
> **架构哲学**：外围全面采用行业标准库、不造低价值轮子，把工程深度集中在**硬件零拷贝内存调度、AI 反哺动态 ROI 编码、目录级断电安全预录、真·音画同步与弱网抗抖动**四大核心难题。

---

## 一、系统架构与双进程联动（Mermaid）

### 1.1 视频零拷贝主链路与旁路解耦架构
```mermaid
flowchart LR
    CAM["V4L2 MPLANE (/dev/video-camera0)\n1920x1080 NV12 @ 30 FPS"]
    POOL["RAII DmaBufFrame Pool\nAtomic Refcount → VIDIOC_QBUF"]
    MBX["CaptureMailbox\n1-Slot Drop-Old / Keep-New"]
    RGA["RK RGA Hardware\nfd → fd Zero-Copy"]
    MPP["RK MPP HW Encoder\nH.264 / H.265 (EXT_DMA)"]
    ZLM["ZLMediaKit C SDK\nRTSP :8554/live/cam0"]

    NPU["Dual-Core RKNN INT8\nrknn_create_mem (zc_io_mem=1)\nSingle-Slot Overwrite"]
    BT["ByteTrack-cpp (MIT)\nMulti-Object Tracking"]
    ROI["RoiController\nMap/Clip/Deadband/Clear"]

    ALSA["ALSA Capture\nDynamic Match / XRUN / Hotplug"]
    AVS["AvSyncController\nOLS Clock Drift (audio-master)"]
    JB["AudioJitterBuffer\n16-bit Seq + Adaptive PLC"]

    RING["IDR-Aligned 5s Ring\n(+10s Post-Trigger)"]
    REC["AsyncRecorder Thread\nFFmpeg libavformat (fMP4/TS)\ntmp → fsync → rename → dir fsync"]
    IPC["libipc_bus.so Client\nSHM ABI v2.0 (Seqlock + CRC32)"]

    CAM -->|"VIDIOC_EXPBUF fd"| POOL --> MBX --> RGA --> MPP --> ZLM
    POOL -.->|"non-blocking fd ref"| NPU --> BT --> ROI -->|"Dynamic ROI QP"| MPP
    ROI -.->|"Alarm Trigger"| RING
    MPP -->|"Compressed NALU"| RING --> REC
    ALSA --> AVS -->|"AAC 16kHz/1ch"| RING
    JB -.->|"Standalone UDP Sim"| IPC
    MPP -.->|"Telemetry 1 Hz"| IPC
    AVS -.->|"drift/offset"| IPC
```

### 1.2 双项目闭环：心跳监控、假死自愈与 OTA 30 秒试用回滚
```mermaid
sequenceDiagram
    participant W as edge_vision (Data Plane)
    participant S as SHM ABI v2.0 (Seqlock+CRC32)
    participant D as edge_daemon (Control Plane)
    participant WDT as /dev/watchdog (22s HW)

    loop Steady State (1 Hz Heartbeat / 1 s Keepalive)
        W->>S: Write IpcTelemetryPayload (FPS, NPU P99, XRUN, A/V offset)
        D->>S: Zero-copy RO Read (verify odd/even seq + CRC32)
        D->>WDT: ioctl(WDIOC_KEEPALIVE)
    end

    Note over W,D: Fault Scenario: SIGSTOP Business Hang
    D->>S: Heartbeat stale >= 5,022 ms
    D->>WDT: Pause keepalive
    D->>D: Capture lightweight Blackbox (7.4 KB, capped 5 / 8 MB)
    D->>W: SIGKILL + 100 ms backoff restart
    W->>S: Resume valid FPS heartbeats
    D->>WDT: Resume keepalive

    Note over W,D: OTA Scenario: Bad v2.0.0 on slot_b (30 s trial)
    D->>W: Atomic symlink switch (dual fsync, 33.67 ms) → slot_b
    W--xD: 3x crash (exit 42) or no healthy FPS
    D->>D: Save rollback_*.json + blacklist v2.0.0
    D->>W: Atomic rollback → slot_a (~1.2 s) & recover
```

---

## 二、行业标准库选型与工程边界

| 模块领域 | 行业标准选型 | 明确弃用 / 工程边界 |
| :--- | :--- | :--- |
| **流媒体推拉流** | `ZLMediaKit`（`libmk_api.so` 喂入硬编 NALU） | 不手写 RTSP/RTP 协议栈 |
| **音视频封装** | `FFmpeg (libavformat)`（`DT_RPATH` 隔离系统库） | 不手写 TS/fMP4 Muxer |
| **音频编解码** | `FFmpeg (libavcodec)`（AAC 编码）+ `ALSA (libasound)` | 不触碰 3A 音效算法（AEC/ANS/AGC）与 ASoC 驱动 |
| **多目标跟踪** | 集成开源 `ByteTrack-cpp`（`third_party/ByteTrack-cpp`，MIT） | 不从零手写卡尔曼滤波矩阵 |
| **工程基建** | `Eigen3`、`spdlog`、`nlohmann/json`、`systemd` | 不自造日志/配置库及第二层套娃守护 |

**明确裁剪项**：
- 砍掉主/子双码流：聚焦把单路主码流的零拷贝生命周期、音画同步与高可用做透。
- 砍掉基于 `RTCP` 反馈的动态调码率（ABR）与强插 `IDR`：规避 `VLC` / `ffplay` 场景下反馈滞后导致的弱网雪崩，改用“告警事件驱动 + 动态 ROI”控码率。

---

## 三、可视化量化验收仪表盘（全部源自真实板端 CSV）

> 所有图表均由零依赖脚本 [`bench/generate_charts.py`](bench/generate_charts.py) 从 `bench_logs/` 原始采样 CSV 确定性生成（`python3 bench/generate_charts.py` 可一键复现）。

### 3.1 12 小时双进程联合长稳拷机仪表盘（42,891 / 42,422 / 2,850 采样）
![12h Joint Soak Dashboard](docs/assets/stage5_soak12h_dashboard.svg)

#### 逐小时全程剖面矩阵（H01–H12，区分预热阶跃与单调泄漏）
![12h Soak Hourly Summary](docs/assets/stage5_soak12h_hourly_summary.svg)

### 3.2 同流水线零拷贝 A/B 与 `RGA → RKNN` `io_mem` 零拷贝修复
![Stage 5 Zero-Copy A/B and RKNN Fix](docs/assets/stage5_zerocopy_ab_and_rknn.svg)

### 3.3 混沌灾难注入：20/20 真机物理拔电逐轮台账（诚实剔除未掉电 `r19`）
![Stage 5 20x Physical Power-Cut Ledger](docs/assets/stage5_chaos_powercut.svg)

### 3.4 音频工程深水区：USB 热插拔自愈 & Clock Drift 补偿 & UDP Jitter Buffer
![Stage 4 USB Hotplug and Clock Drift A/V Sync](docs/assets/stage4_hotplug_and_avsync.svg)

![Stage 5 Audio UDP Jitter Buffer](docs/assets/stage5_audio_jitter_buffer.svg)

### 3.5 阶段一基线：30 分钟单路视频零拷贝通流拷机
![Stage 1 30-Min Zero-Copy Soak](docs/assets/stage1_soak30m.svg)

---

## 四、核心指标汇总与诚实缺口

> 硬件：FriendlyElec NanoPi M5（RK3576，`aarch64`，Ubuntu 24.04.4 LTS，Linux `6.1.141`，GCC `13.3.0`）。

| 验证维度 | 关键实测值 | 报告 |
| :--- | :--- | :--- |
| 同流水线零拷贝 A/B（1080p@30, 30 s） | `mpp_zc=1` 单核 CPU **`12.93%`** / `Enc P50 8.89 ms` vs `--bench-cpu-copy` `21.91%` / `12.91 ms`（省 **`8.98 pp`** CPU） | [stage5_perf_and_audio_report.md](docs/stage5_perf_and_audio_report.md) |
| `RGA → RKNN` 零拷贝修复（`zc_io_mem=0→1`） | CPU `56.92% → 48.61%`、`VmRSS -5.54 MB`、`OpenFDs 65.1 → 47.1`、`NPU P99 33.92 → 29.19 ms`、`-4` 告警清零 | [stage5_perf_and_audio_report.md](docs/stage5_perf_and_audio_report.md) |
| 12 小时双进程联合长稳拷机 | `1,295,969 cap / 1,295,965 enc`（**`29.995 FPS`**，丢帧 **`0.00031%`**）；双核 RKNN `c0=647,982 / c1=647,983`；`\|av_off_ms\|` max **`2.101 ms`**（低于 `40 ms` 目标 **19×**）；`audio_xrun=0`；`worker VmRSS` H08–H12 恒定 `66,516 KB`、`OpenFDs 64~66`；`daemon` 恒定 `832 KB / 9 FDs`、`wdt_feeds=42,892 / errs=0`；`RTSP 24/24 OK` | [stage5_soak12h_report.md](docs/stage5_soak12h_report.md) |
| 音频热插拔与同步（Stage 4） | 拔出 `-ENODEV` 静音兜底（`339` 帧）、视频零阻塞，插回自动重连 `OpenFDs 73→72→73`；120 s `av_off_ms` max `2.73 ms`，`fMP4/TS` 拼接 `rec_splice_ms=0.00 ms` | [stage4_1](docs/stage4_1_acceptance_report.md) / [stage4_2](docs/stage4_2_acceptance_report.md) |
| UDP Jitter Buffer（**链路/缓冲模拟口径**） | `weak_5loss_10reorder_30jit` 丢包率 `26.99% → 6.71%`、`PLC 157 → 32`，稳态活跃期静音卡顿率 **`0.00%`**，`pts_reg=0` | [stage4_3](docs/stage4_3_acceptance_report.md) / [stage5_perf_and_audio_report.md](docs/stage5_perf_and_audio_report.md) |
| 混沌灾难注入 & **20/20 物理拔电** | 真实重启断电 **20/20 PASS**（`round=19` 未真掉电已诚实剔除，由 `round=21` 补足）；基线 `fMP4`/`TS` 100% 解码 OK，`.tmp` 自动清理，`dmesg` 零 `ext4` 错误；87 次 OTA 回滚后黑匣子仍严控 `5` 份 / `84 KB` | [stage5_chaos_powercut_report.md](docs/stage5_chaos_powercut_report.md) |

### 诚实保留的未完成/环境受限项
- **`FP16` vs `INT8` 推理对比**：板端仅预置 INT8 量化模型（`yolov8n.rknn`），无 FP16 模型或源 ONNX，未实测 FP16。
- **`Linux perf` 火焰图**：板端内核 `6.1.141` 无匹配 `linux-tools` 包，改用 `CLOCK_MONOTONIC` 节点打点 + `/proc/<pid>/stat` 量化。
- **动态多目标非空 ROI 码率倾斜曲线**：静置测试场景 `tracker_active_tracks=0`，动态多目标移动场景待现场造景补测。
- **单测框架与 `NDEBUG` 约束**：当前仍为自研 C++ 单测入口（`src/test_core.cpp`，未迁 `GoogleTest`），因含 36 处 `assert(副作用)`，须以 **`Debug`** 构建运行 `test_edge_vision_core`（主程序 `edge_vision` 与 `bench_audio_jb` 不受影响）。
- **Jitter Buffer 口径**：上述表格与图表严格限定为**链路/缓冲模拟口径**，非真实公网端到端测试。

---

## 五、目录结构与验收报告索引

- `src/` / `include/`：采集、RAII `DMA-BUF`、RGA 预处理、MPP 编码、ZLM 推流、双核 RKNN 池、ByteTrack 跟踪、动态 ROI、异步断电预录、ALSA 采音、Clock Drift 同步、UDP Jitter Buffer、IPC 客户端及共享协议头 `include/ipc_schema.h`
- `third_party/ByteTrack-cpp/`：开源 `ByteTrack-cpp`（保留 MIT `LICENSE`）
- `config/`：`edge_vision.conf`、`stage1_acceptance.conf`
- `cmake/`：`toolchain-aarch64.cmake`
- `models/`：模型占位目录（`.rknn` / `.onnx` 由 `.gitignore` 排除）
- `bench/`：`run_bench.py`、`run_audio_jb_bench.sh`、`generate_charts.py`（原始采样目录 `bench_logs/` 由 `.gitignore` 排除）
- `docs/assets/`：7 张由原始 CSV 生成的矢量 SVG 图表
- `docs/`：全阶段验收报告索引
  - [阶段一：单路视频零拷贝通流（30 min 拷机）](docs/stage1_acceptance_report.md)
  - [阶段二：双核 RKNN + 动态 ROI + 双 fsync 预录](docs/stage2_acceptance_report.md)
  - [阶段四 4.1：ALSA 动态匹配与热插拔自愈](docs/stage4_1_acceptance_report.md)
  - [阶段四 4.2：Clock Drift 音画同步补偿](docs/stage4_2_acceptance_report.md)
  - [阶段四 4.3：UDP Jitter Buffer 模拟压测](docs/stage4_3_acceptance_report.md)
  - [阶段五 1/2：零拷贝 A/B、RKNN `io_mem` 修复与音频汇总](docs/stage5_perf_and_audio_report.md)
  - [阶段五 4：12 小时真机联合长稳拷机](docs/stage5_soak12h_report.md)
  - [阶段五 5：混沌灾难注入与 20 次物理拔电](docs/stage5_chaos_powercut_report.md)

---

## 六、构建、测试与图表复现

### 宿主机（无 RK3576 硬件）
```bash
# CMake（推荐；test_edge_vision_core 请使用 Debug 构建）
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug -DENABLE_ALSA=ON
cmake --build build -j$(nproc)
./build/test_edge_vision_core
./build/bench_audio_jb

# Makefile 快捷目标（含 ASan/UBSan 与 TSan）
make test-asan
make test-tsan

# 从本地 bench_logs/ 一键重新生成全部矢量 SVG 图表（零第三方依赖）
python3 bench/generate_charts.py
```

### RK3576 板端全硬件构建
```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DENABLE_MPP=ON -DENABLE_RGA=ON -DENABLE_RKNN=ON \
  -DENABLE_FFMPEG=ON -DENABLE_ZLM=ON -DENABLE_ALSA=ON
cmake --build build -j$(nproc)
```

> 说明：`ENABLE_FFMPEG=ON` 通过 `DT_RPATH`（`--disable-new-dtags`）隔离系统 `/usr/lib/<arch>` 下的 `libavformat/libavcodec/libavutil`，同时保留 `/usr/local/lib` 解析 `libmk_api.so`。
