# 阶段四 · Step 4.2 验收报告：Clock Drift 音画同步补偿（长时误差 < 40 ms）

> **仓库**：`rk3576_edge_vision`（分支 `feat/stage4-2-clock-drift-avsync`，基线 `feat/stage4-1-alsa-audio@4ea6215`）
> **ABI 合规**：`include/ipc_schema.h` 零改动（只读对照 `rk3576_ipc_ota` ABI v2.0，完全一致）。
> **边界合规**：未触碰 3A 音效算法（AEC/ANS/AGC）与 ASoC 驱动；未手写 TS/fMP4 Muxer（全程使用隔离系统 `FFmpeg libavcodec/libavformat`）；未加回 `RTCP ABR` / 双码流；未提前改动 Step 4.3 的 UDP 弱网 `Jitter Buffer`；未包含任何内网 IP、SSH 别名、密钥或凭据。

---

## 一、 测试环境

- **宿主机**：Ubuntu x86_64，GCC 11.4.0，CMake 3.22.1，libasound 1.2.6.1
- **板端**：NanoPi M5（RK3576, ARM64），Linux 6.1.141，GCC 13.3.0，全硬件开关开启（`ENABLE_MPP=ON ENABLE_RGA=ON ENABLE_RKNN=ON ENABLE_FFMPEG=ON ENABLE_ZLM=ON ENABLE_ALSA=ON`），隔离系统 `libavformat.so.60` / `libavcodec.so.60` / `libavutil.so.58`（`/usr/lib/aarch64-linux-gnu`）
- **输入源**：摄像头 `/dev/video-camera0`（1920×1080 NV12 @ 30fps）+ USB 声卡 `KT USB Audio`（`USB-Audio`，16000 Hz / S16_LE / 单声道，`period=320`，`buffer=1280`）

---

## 二、 申报指标 vs 实测结果对照

![Stage 4 USB Hotplug and Clock Drift A/V Sync](assets/stage4_hotplug_and_avsync.svg)

| 指标项 | 申报目标值 | 实测结果 | 判定 | 证据位置 |
| :--- | :--- | :--- | :--- | :--- |
| 长时音画同步误差上限 | `|av_sync_offset_ms| < 40.0 ms`（稳态目标 P99 `< 15.0 ms`），音/视频 `pts_regressions == 0` | **板端 120 s 真机实测**：`KT USB Audio` 相对晶振漂移 `-30.84 ppm`（`-1.85 ms/min`），`resample_ratio=0.999969`，稳态 `av_off_ms=-0.02 ms`，全程最大 `2.73 ms`（`<< 40 ms`），`av_a_reg=0`、`av_v_reg=0`；**宿主机 6 分钟 `±200 ppm` 注入**：未补偿漂移 `> 50 ms`（~72 ms），补偿后最大 `< 10.0 ms`、稳态 `< 5.0 ms` | 通过 | `bench_logs/stage4_2_acceptance/03_board_120s_avsync_fmp4.log`、`03_board_120s_avsync.csv`、`01_host_sanitizers.log` |
| 预录拼接处跳变上限 | 预录→实时拼接边界额外 PTS 跳变 `< 20.0 ms`，拼接后 `|av_sync_offset_ms| < 40.0 ms`，`ffprobe`/解码 100% 通过 | **板端 `fMP4`（15.04 s = 5 s 预录 + 10 s 后录）**：`v_frames=448 / a_frames=747 / a_pkts=235`（`747*320/1024=233.4 + 1 flush = 235` 严密闭环），`rec_splice_ms=0.00 ms`，`ffprobe` 双轨 `v_reg=0 / a_reg=0`，`start_diff=0.00 ms`、`end_diff=-23.79 ms`（`< 40 ms`），`FMP4_DECODE_OK`；**板端 `MPEG-TS`（15.04 s）**：`v_frames=447 / a_frames=747 / a_pkts=235`，`rec_splice_ms=0.00 ms`，`v_reg=0 / a_reg=0`，`TS_DECODE_OK` | 通过 | `bench_logs/stage4_2_acceptance/04_board_splice_fmp4_ts.log`、`04_board_splice_fmp4.csv` |
| 漂移估计与平滑补偿收敛时间 | `±50 ~ ±500 ppm` 在 `<= 10 s` 收敛至 `±15 ppm` 内；`±2000 ppm` 限幅微调，`40 ms` 相位扰动 `<= 25 s` 拉回 `< 5 ms` | 宿主机单测：`+200/-200 ppm`（叠加 `±1.2 ms` USB 抖动）在 `10 s` 收敛至 `±15 ppm` 内；`40 ms` 阶跃扰动在 `1003` 帧（`20.06 s <= 25 s`）平滑拉回 `< 5 ms`，`resample_ratio` 严守 `[0.998, 1.002]`，静音切换 2 s 零回退 | 通过 | `bench_logs/stage4_2_acceptance/01_host_sanitizers.log` |
| 50 Hz 缓冲复用（Step 4.1 AICR 闭环） | 稳态 0 次逐帧堆重分配 | `AudioCapture` 与 `AvSyncController` 均复用预分配 `PCM` 缓冲，宿主机单测与板端 120 s / 30 s 实测 `audio_realloc=0` | 通过 | `01_host_sanitizers.log`、`03_board_120s_avsync_fmp4.log`、`04_board_splice_fmp4_ts.log` |
| 宿主机编译与 Sanitizer | `-Wall -Wextra -Werror` 0 告警；单测 100%；`ASan/UBSan` 0 错；`TSan` 0 竞争 | 干净编译 0 告警；17/17 PASS；`ASan/UBSan`（`detect_leaks=1`）17/17 PASS；`TSan` 17/17 PASS | 通过 | `bench_logs/stage4_2_acceptance/01_host_sanitizers.log` |
| 板端编译与运行期资源波动 | ARM64 0 新增告警；稳态 `VmRSS <= +5 MB`、`OpenFDs <= +4`；`bp_drop=0`、`rknn_err=0` | GCC 13.3.0 0 告警，17/17 ARM64 单测 PASS；120 s 稳态 `VmRSS: 64720 -> 64984 KB`（`+0.26 MB`）、`OpenFDs: 76 -> 76`（净增 `0`）；30 s 双轨录像 `OpenFDs: 76 -> 77 (录) -> 76 (落盘)`、`VmRSS` 落盘后回落至 `78144 KB` 持平；全程 `bp_drop=0`、`rknn_err=0` | 通过 | `02_board_clean_build.log`、`03_board_120s_avsync.csv`、`04_board_splice_fmp4.csv` |

---

## 三、 AICR 自审查结论（按 AGENTS.md 第 7 节）

1. **并发与生命周期**：
   - `AvSyncController` 共享状态由私有细粒度 `mtx_` 保护，临界区仅含 O(N) 滑窗回归与单帧插值，不嵌套调用任何外部锁（锁图严格无环）；`EdgeVisionPipeline` 成员声明顺序保证 `recorder_`、`av_sync_`、`audio_sync_out_` 晚于 `audio_` 析构。宿主机 `TSan` 17/17 零数据竞争。
   - `AsyncRecorder` 中音/视频去重游标（`last_written_video_pts_ns` / `last_written_audio_pts_ns`）仅在单线程 `io_loop()` 中访问，无锁竞争。
2. **资源泄漏**：
   - `AsyncRecorder::release_mux_resources()` 统一释放 `audio_avpkt`、`audio_frame`、`audio_enc_ctx`、`avpkt`、`fmt_ctx->pb`、`fmt_ctx` 及 `audio_pcm_fifo`，`finalize_mux_session()` 显式补齐 1024 采样尾帧并执行 `avcodec_send_frame(nullptr)` EOF flush 后再写 trailer。
   - 板端 30 s 双轨录制后 `OpenFDs` 精确回归 `76 -> 77 -> 76`，`VmRSS` 从录制期 `79004 KB` 回落至 `78144 KB` 稳态；120 s 长跑 `VmRSS` 仅 `+0.26 MB`、`OpenFDs` 恒定 `76`；宿主机 `ASan/LSan` 0 泄漏。
3. **热路径性能**：
   - 视频零拷贝热路径（`V4L2 -> DMA-BUF -> RGA -> MPP`）零整帧拷贝；视频侧每帧仅做一次微秒级 `align_video_pts()`。
   - 音频 50 Hz 采音与重采样复用预分配缓冲（板端实测 `audio_realloc=0`）。
   - **低置信观察项（Low × Low）**：`pipeline.cpp` 音频回调将同步后的 640 B PCM 封装为 `EncodedPacket` 推入 `AsyncRecorder::PrerecordRing` 时仍有 50 Hz × 640 B（32 KB/s）的 `std::vector<uint8_t>` 拷贝；因 `PrerecordRing` 需按包独立缓存 5 s（~250 包）以支持异步快照，此拷贝不可避免且实测对 CPU/RSS 影响可忽略。
4. **异常恢复**：
   - `AvSyncController` 在 `is_silence == true`（XRUN/热插拔降级）或硬件帧间隔 `> 120 ms` 时自动重置 OLS 滑窗并保持上一次有效 `drift_ppm`，防止拔插瞬间斜率污染与相位硬跳变。
   - `PrerecordRing::snapshot_idr_aligned()` 与 `write_mux_packet()` 双重拦截早于 `base_pts_ns` 的音频包，避免负 PTS 与交错报错；同步修复了 `IDLE` 抽帧态下 MPP 跳帧导致 `is_idr` 嵌套内 `alarm_triggered` 丢失的隐患。
   - **低置信观察项（Low × Medium）**：`MPEG-TS` 封装下 `ffprobe` 报告首包 `start_diff=47.93 ms`（视频 `0.0479 s` vs 音频 `0.0000 s`），根因是 FFmpeg `mpegts` muxer 对 AAC 编码器 1024-sample priming delay 的起始 PCR 偏移（`fMP4` 编辑列表下为 `0.00 ms`，运行期音画同步偏移实测为 `0.21 ms`），且双轨全帧解码 `TS_DECODE_OK`、无 PTS 回退；如后续对 TS 播放器首帧绝对起播对齐有更严要求，可在 `mpegts` 模式下跳过首个 AAC priming 包或配置 `output_ts_offset`。
5. **规范一致性**：
   - `include/ipc_schema.h` 零改动；无 3A、无 ASoC、无手写 Muxer、未提前触碰 Step 4.3 `Jitter Buffer`；代码/日志/文档无任何内网 IP、SSH 别名或凭据。
