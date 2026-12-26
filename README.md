# rk3576_edge_vision（RK3576 边缘智能视觉终端）

> **当前状态**：**阶段一～五全部完成验收并合入 `main`**（基于 NanoPi M5 / RK3576 真机完成单机全链路压测、12 小时双进程联合长稳拷机与 20/20 物理拔电混沌验证；联动控制面见 [rk3576_ipc_ota](../rk3576_ipc_ota/README.md)）。
> **架构哲学**：外围全面采用行业标准库、不造低价值轮子，把工程深度集中在**硬件零拷贝内存调度、AI 反哺动态 ROI 编码、目录级断电安全预录、真·音画同步与弱网抗抖动**四大核心难题。

---

## 一、行业标准库选型与工程边界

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

## 二、核心自研工程难题与已落地解法

### 1. 多消费者 `DMA-BUF` 零拷贝生命周期与防背压解耦
- **主链路**：`V4L2 MPLANE`（`VIDIOC_EXPBUF` 导出）→ `DMA-BUF` 引用计数共享 → `RGA` 硬件缩放/转码（`fd → fd`）→ `RK MPP` 硬编码（`MPP_BUFFER_TYPE_EXT_DMA`）→ `ZLMediaKit` RTSP 推流。
- **解法**：使用 C++ **RAII + 原子引用计数**（`include/dmabuf_frame.hpp`）统一托管 `DMA-BUF fd`，归零自动回调 `VIDIOC_QBUF` 归还内核；独立采集线程写入 1 槽丢旧保新邮箱（`CaptureMailbox`）；双核 `RKNN INT8` 异步推理池采用**单槽覆写（丢旧保新）**，并修复原 `rknn_create_mem_from_fd` `ret=-4` 回退问题，改用 `rknn_create_mem()` 分配一致性内存直喂 `RGA fd → fd`（`zc_io_mem=1`）。

### 2. AI 反哺编码的业务闭环（动态 ROI）
- 集成 `third_party/ByteTrack-cpp`（MIT 许可证保留）完成多目标跟踪关联，通过 `RoiController`（坐标映射、裁剪、死区节流、500 ms 超时 `explicit_clear`）反哺 `RK MPP` 动态 ROI 编码，并触发告警预录。

### 3. 异步隔离与目录级断电安全预录
- 内存环形队列按 `IDR` 关键帧对齐滚动缓存前 5 秒音视频；告警触发后由独立异步落盘线程调用隔离系统 `FFmpeg (libavformat)` 无缝拼接前 5 秒 + 后 10 秒封装为 `fMP4 / MPEG-TS`。
- 落盘遵循 **`*.tmp` 写入 → 文件级 `fsync()` → 原子 `rename()` → 父目录级 `fsync()`**，启动自动清理断电遗留的残缺 `*.tmp`。

### 4. 音频工程深水区（XRUN 自愈、真·音画同步与弱网抗抖动）
- **ALSA 动态匹配与热插拔容错**：按声卡名动态匹配 `KT USB Audio`（零硬编码卡号）；支持 `XRUN (-EPIPE)` / Suspend 恢复；USB 麦克风运行时拔出（`-ENODEV`）立即切静音兜底保住视频主链路，插回自动重连。
- **时钟漂移（Clock Drift）补偿**：以音频时钟为主基准，采用滑窗 OLS 估计相对晶振漂移并做平滑重采样微调（限幅 `[0.998, 1.002]`），同时预分配复用 50 Hz PCM 缓冲（稳态 `audio_realloc=0`）。
- **独立音频 UDP Jitter Buffer**：支持 16-bit 序列号安全回绕、乱序重排、动态水位（非对称快升慢降滞回）与淡出/指数衰减 PLC/淡入隐藏（与 `ZLMediaKit` 内部 RTP 缓冲解耦）。

---

## 三、双项目联动闭环

- 与 `rk3576_ipc_ota` 逐字节共享 `include/ipc_schema.h`（ABI v2.0 `0x00020000U`），经无锁 Seqlock + IEEE 802.3 CRC32 共享内存总线每秒上报采集/推流 `FPS`、推理 `P99`、音频 `XRUN`、音画同步偏移与队列水位。
- 配合 `edge_daemon` 的 `epoll + signalfd` + 硬件 `/dev/watchdog` 实现业务假死（排除启动缓冲期后连续 5 秒 `FPS == 0` / 心跳停滞）黑匣子留证 + 指数退避拉起 + 应用层 A/B OTA 30 秒试用期自动回滚。

---

## 四、关键真机实测结果（RK3576 / NanoPi M5）

> 硬件：FriendlyElec NanoPi M5（RK3576，`aarch64`，Ubuntu 24.04.4 LTS，Linux `6.1.141`，GCC `13.3.0`）。详细原始数据口径与边界说明见第五节各验收报告。

| 验证维度 | 关键实测值 | 报告 |
| :--- | :--- | :--- |
| 同流水线零拷贝 A/B（1080p@30, 30 s） | `mpp_zc=1` 单核 CPU **`12.93%`** / `Enc P50 8.89 ms` vs `--bench-cpu-copy` `21.91%` / `12.91 ms`（省 **`8.98 pp`** CPU） | [stage5_perf_and_audio_report.md](docs/stage5_perf_and_audio_report.md) |
| `RGA → RKNN` 零拷贝修复（`zc_io_mem=0→1`） | CPU `56.92% → 48.61%`、`VmRSS -5.54 MB`、`OpenFDs 65.1 → 47.1`、`NPU P99 33.92 → 29.19 ms`、`-4` 告警清零 | [stage5_perf_and_audio_report.md](docs/stage5_perf_and_audio_report.md) |
| 12 小时双进程联合长稳拷机 | `1,295,969 cap / 1,295,965 enc`（**`29.995 FPS`**，丢帧 **`0.00031%`**）；双核 RKNN `c0=647,982 / c1=647,983`；`\|av_off_ms\|` max **`2.101 ms`**（远低于 `40 ms`）；`audio_xrun=0`；`worker VmRSS` H08–H12 恒定 `66,516 KB`、`OpenFDs 64~66`；`daemon` 恒定 `832 KB / 9 FDs`、`wdt_feeds=42,892 / errs=0`；`RTSP 24/24 OK` | [stage5_soak12h_report.md](docs/stage5_soak12h_report.md) |
| 音频热插拔与同步（Stage 4） | 拔出 `-ENODEV` 静音兜底（`339` 帧）、视频零阻塞，插回自动重连 `OpenFDs 73→72→73`；120 s `av_off_ms` max `2.73 ms`，`fMP4/TS` 拼接 `rec_splice_ms=0.00 ms` | [stage4_1](docs/stage4_1_acceptance_report.md) / [stage4_2](docs/stage4_2_acceptance_report.md) |
| UDP Jitter Buffer（**链路/缓冲模拟口径**） | `weak_5loss_10reorder_30jit` 丢包率 `26.99% → 6.71%`、`PLC 157 → 32`，稳态活跃期静音卡顿率 **`0.00%`**，`pts_reg=0` | [stage4_3](docs/stage4_3_acceptance_report.md) / [stage5_perf_and_audio_report.md](docs/stage5_perf_and_audio_report.md) |
| 混沌灾难注入 & **20/20 物理拔电** | 真实重启断电 **20/20 PASS**（`round=19` 未真掉电已诚实剔除，由 `round=21` 补足）；基线 `fMP4`/`TS` 100% 解码 OK，`.tmp` 自动清理，`dmesg` 零 `ext4` 错误；87 次 OTA 回滚后黑匣子仍严控 `5` 份 / `84 KB` | [stage5_chaos_powercut_report.md](docs/stage5_chaos_powercut_report.md) |

### 诚实保留的未完成/环境受限项
- **`FP16` vs `INT8` 推理对比**：板端仅预置 INT8 量化模型（`yolov8n.rknn`），无 FP16 模型或源 ONNX，未实测 FP16。
- **`Linux perf` 火焰图**：板端内核 `6.1.141` 无匹配 `linux-tools` 包，改用 `CLOCK_MONOTONIC` 节点打点 + `/proc/<pid>/stat` 量化。
- **动态多目标非空 ROI 码率倾斜曲线**：静置测试场景 `tracker_active_tracks=0`，动态多目标移动场景待现场造景补测。
- **单测框架与 `NDEBUG` 约束**：当前仍为自研 C++ 单测入口（`src/test_core.cpp`，未迁 `GoogleTest`），因含 36 处 `assert(副作用)`，须以 **`Debug`** 构建运行 `test_edge_vision_core`（主程序 `edge_vision` 与 `bench_audio_jb` 不受影响）。
- **Jitter Buffer 口径**：上述表格为链路/缓冲模拟口径，非真实公网端到端测试。

---

## 五、目录结构与验收报告索引

- `src/` / `include/`：采集、RAII `DMA-BUF`、RGA 预处理、MPP 编码、ZLM 推流、双核 RKNN 池、ByteTrack 跟踪、动态 ROI、异步断电预录、ALSA 采音、Clock Drift 同步、UDP Jitter Buffer、IPC 客户端及共享协议头 `include/ipc_schema.h`
- `third_party/ByteTrack-cpp/`：开源 `ByteTrack-cpp`（保留 MIT `LICENSE`）
- `config/`：`edge_vision.conf`、`stage1_acceptance.conf`
- `cmake/`：`toolchain-aarch64.cmake`
- `models/`：模型占位目录（`.rknn` / `.onnx` 由 `.gitignore` 排除）
- `bench/`：`run_bench.py`、`run_audio_jb_bench.sh`（原始采样目录 `bench_logs/` 由 `.gitignore` 排除）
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

## 六、构建与测试

### 宿主机（无 RK3576 硬件，验证核心逻辑与单测）
```bash
# CMake（推荐；test_edge_vision_core 请使用 Debug 构建）
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug -DENABLE_ALSA=ON
cmake --build build -j$(nproc)
./build/test_edge_vision_core
./build/bench_audio_jb

# 或使用 Makefile 快捷目标（含 ASan/UBSan 与 TSan）
make test-asan
make test-tsan
```

### RK3576 板端全硬件构建
```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DENABLE_MPP=ON -DENABLE_RGA=ON -DENABLE_RKNN=ON \
  -DENABLE_FFMPEG=ON -DENABLE_ZLM=ON -DENABLE_ALSA=ON
cmake --build build -j$(nproc)
```

> 说明：`ENABLE_FFMPEG=ON` 通过 `DT_RPATH`（`--disable-new-dtags`）隔离系统 `/usr/lib/<arch>` 下的 `libavformat/libavcodec/libavutil`，同时保留 `/usr/local/lib` 解析 `libmk_api.so`。
