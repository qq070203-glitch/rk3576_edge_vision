# 阶段四 · Step 4.1 验收报告：ALSA 按名称动态匹配采音 + XRUN / 热插拔自愈

> **仓库**：`rk3576_edge_vision`（分支 `feat/stage4-1-alsa-audio`，基线 `main@c5c33d7`；注：原脱敏提交 `9359392` 已在公开前历史清理中折叠进阶段一报告）
> **ABI 合规**：`include/ipc_schema.h` 零改动（只读对照 `rk3576_ipc_ota` ABI v2.0）。
> **边界合规**：未触碰 3A 音效算法（AEC/ANS/AGC）与 ASoC 驱动；未提前实现 Step 4.2（Clock Drift 重采样）或 Step 4.3（UDP Jitter Buffer）；未包含任何内网 IP、SSH 别名、密钥或凭据。

---

## 一、 测试环境

- **宿主机**：Ubuntu x86_64，GCC 11.4.0，CMake 3.22.1，libasound 1.2.6.1
- **板端**：NanoPi M5（RK3576, ARM64），Linux 6.1.141，GCC 13.3.0，libasound（`/usr/lib/aarch64-linux-gnu/libasound.so`），全硬件开关开启（`ENABLE_MPP=ON ENABLE_RGA=ON ENABLE_RKNN=ON ENABLE_FFMPEG=ON ENABLE_ZLM=ON ENABLE_ALSA=ON`）
- **输入源**：摄像头 `/dev/video-camera0`（1920×1080 NV12 @ 30fps）+ USB 声卡 `KT USB Audio`（`USB-Audio`，16000 Hz / S16_LE / 单声道）

---

## 二、 申报指标 vs 实测结果对照

![Stage 4 USB Hotplug and Clock Drift A/V Sync](assets/stage4_hotplug_and_avsync.svg)

| 指标项 | 申报目标值 | 实测结果 | 判定 | 证据位置 |
| :--- | :--- | :--- | :--- | :--- |
| 设备名动态匹配成功率（`KT USB Audio`） | `100%`（零硬编码索引，无设备时不静默冒充） | 插卡动态命中 `card=2 id='Audio' name='KT USB Audio' driver='USB-Audio' -> plughw:2,0`；未插卡时显式报 `err=-19` 进降级态，未回退板载 `card 0` | 通过 | `bench_logs/stage4_1_acceptance/03_board_unplugged_degrade.log`、`04_board_unplug_replug.log` |
| 采音格式与缓冲配置 | `16000 Hz / S16_LE / 1ch`，`period=320 (20 ms)`，`buffer=1280 (80 ms)`，`pts_reg=0` | 协商后实际参数 `rate=16000 ch=1 period=320 buffer=1280`；全程 `audio_pts_reg=0`，静音兜底阶段 `max_pts_gap_ms=20 ms`，含拔插重连全程 `max_pts_gap_ms=32 ms` | 通过 | `04_board_unplug_replug.log` |
| XRUN（`-EPIPE`）单次恢复耗时 | `< 50 ms` | 宿主机与板端确定性单测 `xrun_cnt=2` 均在 `0~1 us` 完成 `prepare()` + 静音帧兜底；板端 30 s 真采音在 `buffer=1280 (4 periods)` 调优下实测 `audio_xrun=0` | 通过（板端自然 0 XRUN，单测覆盖恢复路径） | `01_host_sanitizers.log`、`02_board_clean_build.log`、`04_board_unplug_replug.log` |
| 热插拔拔出静音兜底切换 | `< 100 ms` 切 `DEGRADED_VIDEO_ONLY` 并 20 ms 节拍填静音，主链路 0 崩/0 阻塞 | 拔出瞬间捕获 `-19 (ENODEV)`，立即关闭失效句柄（`OpenFDs 73->72`），切入静音帧输出（339 帧 = 6.78 s，与 6771 ms 断开窗严密闭合）；视频 `899 cap / 179 enc`、`bp_drop=0`、`rknn_err=0` | 通过 | `04_board_unplug_replug.log`、`04_board_unplug_replug_sample.csv` |
| 热插拔插回自动重连耗时 | 内核节点就绪后 `< 1500 ms` 恢复 `IPC_AUDIO_ACTIVE` | `sec=24` 内核重新枚举 `KT USB Audio` 同秒即完成自动重连（轮询周期 `250 ms`），`audio_unplug=1`、`audio_reconn=1`，恢复 `audio_hw=1 audio_mode=1`；帧数闭环：`1162 PCM + 339 silence = 1501 frames ≈ 30.02 s` | 通过 | `04_board_unplug_replug.log`、`04_board_unplug_replug_sample.csv` |
| 宿主机编译与 Sanitizer | `-Wall -Wextra -Werror` 0 告警；单测 100%；`ASan/UBSan` 0 错；`TSan` 0 竞争 | 干净编译 0 告警；15/15 单测 PASS；`ASan/UBSan` 15/15 PASS（0 leak）；`TSan` 15/15 PASS（0 race） | 通过 | `01_host_sanitizers.log` |
| 板端运行期资源波动上限 | `VmRSS <= +5 MB`；`OpenFDs <= +4` | 稳态（sec 2..30）`VmRSS: 64452 -> 64520 KB`（`+0.07 MB`）；`OpenFDs: 73 -> 72 (拔出) -> 73 (重连)`（净增 `0`，无泄漏） | 通过 | `04_board_unplug_replug_sample.csv` |

---

## 三、 AICR 自审查结论（按 AGENTS.md 第 7 节）

1. **并发与生命周期**：
   - `AudioCapture` 线程具备明确的 `start()` / `stop()` / `join()` 路径；重连与静音等待使用 `std::condition_variable::wait_until` / `wait_for`，`stop()` 唤醒可毫秒级退出（单测验证 `< 200 ms`）。
   - 统计计数使用 `std::atomic`，字符串元数据与协商硬件参数由 `meta_mtx_` 保护，宿主机 `TSan` 零数据竞争。
   - **低置信观察项（Low × Low）**：在 `IPC_AUDIO_ACTIVE` 状态下 `snd_pcm_readi()` 为阻塞调用（1 个 period = 20 ms），正常情况下 `stop()` 最多等待 20 ms；极端 USB 驱动挂死场景下若 `snd_pcm_readi()` 长时间不返回，`stop()` 需等待内核超时。后续如需进一步收紧，可在 `AlsaAudioBackend` 中增加 `snd_pcm_wait(handle_, 100)` 超时轮询。
2. **资源泄漏**：
   - `AlsaAudioBackend::enumerate_capture_devices()` 每次 `snd_ctl_open` 均有对应 `snd_ctl_close`；`open()` 失败与 `enter_degraded()` 均立即 `snd_pcm_close`。
   - 板端实测 `OpenFDs` 在拔插周期呈现 `73 -> 72 -> 73`，`VmRSS` 全程平稳（`+68 KB`），无内存或 FD 泄漏；宿主机 `ASan/LSan` 0 泄漏。
3. **热路径性能**：
   - 音频采集运行在独立线程，不阻塞视频零拷贝主链路（板端实测 `bp_drop=0`、`rknn_in_fps=30.03`、`rknn_drop_cnt=0`）。
   - 降级日志已做限频（每 20 次重连失败打 1 条 WARN），热路径无逐帧 INFO 日志。
   - **低置信观察项（Low × Medium）**：`emit_silence_frame()` 与 PCM 回调每帧构造 `AudioFrame` 的 `std::vector<int16_t>`（640 字节 @ 50 Hz = 32 KB/s），在 50 Hz 音频频率下开销可忽略，Step 4.2 接入重采样/音频编码环形缓冲时可按需复用预分配缓冲区。
4. **异常恢复**：
   - 完整覆盖 `-EPIPE`（XRUN `prepare` + 静音帧）、`-ESTRPIPE`（Suspend `resume`/`prepare` + 静音帧）、`-ENODEV`/`-EIO`/`-ESHUTDOWN`（关句柄 + 20 ms 静音帧推进单调 PTS + 定期重枚举重连）。
   - 真实板端拔插实测验证断连不崩、重连自动恢复。
5. **规范一致性**：
   - 未触碰任何禁止项（无 3A、无 ASoC、无手写协议栈、未提前做 Step 4.2/4.3）；`ipc_schema.h` 零改动；未在代码/文档中写入任何内网 IP、SSH 别名或凭据。
   - 指标口径诚实：实测记录中明确区分了「物理拔出+插回总耗时 `6771 ms`」与「内核注册后重连轮询周期 `250 ms`」，以及「板端自然 `0 XRUN` vs 单测注入 `2 XRUN`」。
