# rk3576_edge_vision（RK3576 边缘智能视觉哨兵终端）

> 状态：立项锁死 · 计划 2027.01 寒假上板开发（对标车载哨兵模式 / 工业智能 IPC / 无人机图传，直指大四秋招 SP 级深度）

## 一、架构总览

- **硬件零拷贝视觉流水线**：`V4L2 + ALSA` 采集 → `DMA-BUF` 全链路零拷贝共享 → `RGA` 硬件缩放与色彩空间转换（`NV12`）→ `RK MPP` 主/子双码流硬编码（支持基于 `RTCP` 反馈的硬件动态调码率 `ABR` 与强插 `IDR` 防花屏）
- **工业标准流媒体协议**：标准 `RTSP / RTP / RTCP` 推拉流（支持 `RTP over UDP` 与 `TCP Interleaved` 交织模式，`VLC` / `ffplay` 直接播放）
- **双核 NPU 异步推理 + C++ 多目标跟踪**：基于 `RKNN-Toolkit2` 将 `YOLOv5s/v8n` 做 `INT8` 量化，在 `RK3576` 双核 NPU 上跑异步推理池，结合自研 `C++ ByteTrack`（卡尔曼滤波 + 轨迹关联）实现区域越界计数与逗留时长去重告警
- **断电安全预录闭环**：内存环形缓冲区按 `GOP` 的 `IDR` 关键帧对齐滚动缓存最近 5 秒画面（保护 TF 卡寿命）；告警触发后用 `FFmpeg (libavformat)` 无缝合并前 5 秒 + 后 10 秒封装为 `TS` / `fMP4` + `fsync` 落盘，拔电源不损坏录像
- **真机打点与性能剖析**：基于 `CLOCK_MONOTONIC` 在采集 / 预处理 / 编码 / 推理 / 推流 5 节点打点统计 `P50` / `P95` / `P99` 延迟，结合 `Linux perf` 火焰图做热点调优

## 二、目录结构

- `src/`：应用层核心源代码（采集、RGA、RK MPP、RTSP、双核 NPU 池、ByteTrack 跟踪、IDR 环形预录与封装落盘）
- `include/`：模块头文件、零拷贝 `DMA-BUF` 封装与线程安全双缓冲/无锁队列定义
- `cmake/`：`ARM64` 交叉编译工具链（`toolchain-aarch64.cmake`）与构建脚本
- `models/`：`ONNX` / `INT8` 量化 `RKNN` 模型目录（大文件已在 `.gitignore` 中忽略）
- `bench/`：`CLOCK_MONOTONIC` 全链路打点脚本、`perf` 火焰图与量化对比实验记录
- `docs/`：真机接线图、系统架构图、压测报告与调试笔记

## 三、寒假 3 周开发与压测清单

1. **第 1 步（单路硬件通流）**：搭好 `CMake` + `ARM64` 交叉编译链，打通 `V4L2 → DMA-BUF → RGA → RK MPP → RTSP`，`VLC` 稳定拉流出画面
2. **第 2 步（双核 NPU + ByteTrack + 预录防断电）**：接入异步 `RKNN` 双核池与 `C++ ByteTrack` 跟踪，落地 `IDR` 5 秒环形预录与 `TS/fMP4 + fsync` 拔电源实测
3. **第 3 步（双码流 ABR + 压测调优）**：接入主/子双码流与 `RTCP` 联动 `ABR`/强插 `IDR`，产出 3 组真机硬核量化对比数据（零拷贝 vs `memcpy`、`FP16` vs `INT8`、`perf` 优化前后及 `P50/P95/P99` 延迟）
