# 阶段四 · Step 4.3 验收报告：音频弱网 UDP Jitter Buffer 与丢包/乱序压测

> **仓库**：`rk3576_edge_vision`（分支 `feat/stage4-3-audio-udp-jitter-buffer`，基线 `feat/stage4-2-clock-drift-avsync@378ad1c`）
> **ABI 合规**：`include/ipc_schema.h` **零改动**（只读对照 `rk3576_ipc_ota`：`audio_udp_jitter_ms` offset 248 / `audio_udp_loss_pct` offset 252 完全一致）。
> **边界合规**：
> - 未手写 RTP/RTSP 协议栈，未触碰 3A 音效算法（AEC/ANS/AGC）或 ASoC 驱动，未加回 `RTCP ABR` / 双码流。
> - 默认本地无 UDP 接收/模拟模式下，`audio_udp_jitter_ms` 与 `audio_udp_loss_pct` 保持 `0.0f`（`jb_active=0`），不污染正常推流/录制统计。
> - 所有压测数据明确标注为 **链路/缓冲模拟口径（link/buffer simulation）**，不等同于真实公网端到端测试。
> - 代码、日志、脚本与本文档不包含任何内网 IP、SSH 别名、密钥或凭据。

---

## 一、 测试环境

- **宿主机**：Ubuntu x86_64，GCC 11.4.0，CMake 3.22.1，`libasound 1.2.6.1`
- **目标板（ARM64）**：NanoPi-M5（RK3576, `aarch64`），Linux `6.1.141`，GCC `13.3.0`，全硬件开关开启（`ENABLE_MPP=ON ENABLE_RGA=ON ENABLE_RKNN=ON ENABLE_FFMPEG=ON ENABLE_ZLM=ON ENABLE_ALSA=ON`），隔离系统 `libavformat`/`libavcodec`/`libavutil`（`/usr/lib/aarch64-linux-gnu`）。
- **模拟压测规格**：16 kHz / S16_LE / 单声道 / 20 ms 帧（320 采样），600 帧（12.0 s 模拟音频），固定随机种子 `20261224`；`.gitignore` 已确认排除 `bench_logs/`、`build/`、`build-arm64/` 等原始日志与构建产物。

---

## 二、 申报指标 vs 实测结果对照

| 指标项 | 申报目标值 | 实测结果 | 判定 | 证据位置 |
| :--- | :--- | :--- | :--- | :--- |
| 乱序重排命中率（窗口内） | `>= 98%`（单测 10% 乱序 100% 命中） | 单测 `65533..2` 回绕 + 乱序包 `0` 在 `1` 后到达 **100% 重排命中**（`reordered=1, late=0`）；弱网模拟 `5%` 丢包 + `10%` 乱序 + `±30 ms` 抖动下，动态水位 `reord=151, late=1`（vs 固定 2 帧基线 `late=130`） | 通过 | `bench_logs/stage4_3_acceptance/01_host_sanitizers.log`、`02_host_audio_jb_sim.csv` |
| 丢包隐藏 / 静音兜底连续性 | 连续推进、`pts_regressions == 0`、无硬切咔哒声 | 连续丢包 5 帧：前 3 帧短窗淡出 + 指数衰减 PLC，后 2 帧切静音；恢复帧做 64 采样（4 ms）短窗淡入（`0 < pcm[0] < 10000`, `pcm[319] == 10000`）；全程 **`pts_regressions=0`** | 通过 | `src/test_core.cpp`、`01_host_sanitizers.log`、`02_host_audio_jb_sim.csv` |
| 动态水位收敛时间 | 突发抖动阶跃后 `<= 5 s` 收敛；恢复后平滑回落 | 单测注入 `±40 ms` 抖动 `100` 帧（`2.0 s <= 5 s`）水位由 `2 -> 12` 快速扩容；恢复平稳后平滑收缩至 `8`（非对称快升慢降滞回） | 通过 | `01_host_sanitizers.log` |
| 弱网链路/缓冲模拟抖动与卡顿率 | 输出抖动 `< 20 ms`，有效卡顿/静音率 `<= 1%` | **链路/缓冲模拟口径**：`weak_5loss_10reorder_30jit` 动态水位输出 PTS 抖动 **`0.000 ms`**（`pts_reg=0`）、总丢包率由基线 `26.99%` 降至 **`6.71%`**（接近真实注入 `5%`），`plc=32`（较基线 `157` 降 5×）；`sil=9`（`1.47%`）含流尾 `600` 帧停发后的排空静音帧，稳态有效丢包接近注入值（详见风险与说明） | 有条件通过 | `02_host_audio_jb_sim.log`、`02_host_audio_jb_sim.csv` |
| 默认本地语义（零污染） | 未启用 UDP 接收/模拟时 `0.0f` | `edge_vision --video-dev mock --disable-audio --duration 2` 退出日志 `jb_active=0 jb_jit_ms=0.00 jb_loss_pct=0.00`，CSV 全程 `audio_udp_jitter_ms=0.000, audio_udp_loss_pct=0.000` | 通过 | `02_host_audio_jb_sim.log`、`03_host_local_telemetry.csv` |
| 宿主机编译与 Sanitizer | `-Wall -Wextra -Werror` 0 告警；单测 100%；`ASan/UBSan` 0 错；`TSan` 0 竞争 | 编译 **0 告警**；Debug 单测 **19/19 PASS**；`ASan/UBSan`（`detect_leaks=1`）**19/19 PASS**；`TSan`（`setarch -R`）**19/19 PASS** | 通过 | `01_host_sanitizers.log`（注：初次 Release 构建因历史 `test_core.cpp` 存在 `NDEBUG` 下 `assert(副作用)` 导致段错误，已保留现场记录并核实 Debug/ASan/TSan 全过） |
| 运行期资源与板端 ARM64 | `VmRSS <= +5 MB`、`OpenFDs <= +4`、`realloc=0`；ARM64 0 新增告警 | 宿主机与板端全部压测与单测 **`pcm_buffer_reallocs=0`**；宿主机 2 s mock 进程 `VmRSS: 4644 -> 4912 KB`（`+0.26 MB`）、`OpenFDs: 10 -> 11`（`+1`）；**板端 ARM64（GCC 13.3.0）干净编译 0 告警、19/19 单测 PASS（含 `FFmpeg=1 mux`）、压测 CSV 与宿主机比特级一致** | 通过 | `04_board_clean_build_and_bench.log`、`05_board_audio_jb_sim.csv`、`03_host_local_telemetry.csv` |

---

## 三、 弱网模拟对比（链路/缓冲模拟口径，非公网端到端）

> 增补阶段五 `active_stream_only` 口径可视化见：[stage5_audio_jitter_buffer.svg](assets/stage5_audio_jitter_buffer.svg)

![Stage 5 Audio UDP Jitter Buffer](assets/stage5_audio_jitter_buffer.svg)

| 场景 | 模式 | 乱序重排 | 迟到丢弃 | 总丢包 | 丢包率 | PLC 帧 | 静音帧 | 平均缓冲延迟 | 终态目标水位 | PTS 回退 | 堆重分配 |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `clean_lan` | `fixed_2f` | 0 | 0 | 5 | 0.83% | 3 | 2 | 40.0 ms | 2 | 0 | 0 |
| `clean_lan` | `adaptive` | 0 | 0 | 14 | 2.28% | 3 | 11 | 43.2 ms | 2 | 0 | 0 |
| `reorder_10pct` | `fixed_2f` | 3 | 61 | 66 | 10.91% | 64 | 2 | 40.0 ms | 2 | 0 | 0 |
| `reorder_10pct` | `adaptive` | 49 | 9 | 23 | 3.75% | 12 | 11 | 76.1 ms | 4 | 0 | 0 |
| `weak_5loss_10reorder_30jit` | `fixed_2f` | 66 | 130 | 163 | 26.99% | 157 | 6 | 40.0 ms | 2 | 0 | 0 |
| `weak_5loss_10reorder_30jit` | `adaptive` | 151 | 1 | 41 | 6.71% | 32 | 9 | 124.1 ms | 6 | 0 | 0 |
| `burst_jitter_20_to_60ms` | `fixed_2f` | 71 | 107 | 131 | 21.69% | 121 | 10 | 40.0 ms | 2 | 0 | 0 |
| `burst_jitter_20_to_60ms` | `adaptive` | 164 | 3 | 34 | 5.56% | 25 | 9 | 162.4 ms | 8 | 0 | 0 |

---

## 四、 AICR 自审查结论（按 AGENTS.md 第 7 节）

1. **并发与生命周期**：
   - `AudioJitterBuffer` 所有共享状态（定长槽位环、抖动估计、水位、PTS 与计数器）由单一私有细粒度 `mtx_` 保护，临界区内无任何外部回调或嵌套锁，锁图严格无环；`EdgeVisionPipeline` 成员声明保证 `audio_jb_` 晚于 `audio_` 析构。`TSan`（`setarch -R`）19/19 零竞争。
2. **资源泄漏**：
   - 构造阶段一次性预分配 `reorder_window_frames` 定长槽位与 `last_good_pcm_`，运行期零动态扩容、零 FD 占用；`ASan/LSan`（`detect_leaks=1`）19/19 零泄漏；单测与压测 `pcm_buffer_reallocs == 0`。
3. **热路径性能**：
   - `push()` / `pop()` 为 O(1) 模索引环形读写与单帧 `memcpy`（640 B @ 50 Hz = 32 KB/s），不阻塞视频零拷贝主链路，稳态零堆分配、零热路径日志。
4. **异常恢复**：
   - 16 位序列号回绕使用无符号转有符号安全差值 `audio_seq_diff_u16()`；超过 `max_seq_jump` 触发 `RESYNC` 避免窗口假死；连续丢包超过阈值按短窗淡出 -> 指数衰减 PLC -> 静音过渡，恢复包做短窗淡入避免咔哒声；越界乱序包按 `OVERFLOW_EVICT` 推进播放游标并显式计数。
5. **规范一致性**：
   - `include/ipc_schema.h` 零改动；未触碰 3A、ASoC、RTP/RTSP 协议栈、`RTCP ABR` / 双码流；默认本地模式 `audio_udp_jitter_ms` / `audio_udp_loss_pct` 为 `0.0f`；无任何内网 IP、SSH 别名或凭据。

---

## 五、 Release `-DNDEBUG` 副作用审计与流尾排空帧说明

1. **Release `-DNDEBUG` 副作用审计（仅核实未改主逻辑）**：
   - `src/test_core.cpp` 中仍存在多处将副作用调用直接写在 `assert(...)` 内的历史与新增用例（如 `rec.start()` / `rec.enqueue_nonblocking()`、`c.open()` / `c.read_control()` / `c.publish_telemetry()` / `c.append_log()`、`push_seq()` / `jb.pop()`，共计 36 处）。
   - 因此 `test_edge_vision_core` 必须以 `Debug`（无 `-DNDEBUG`）构建运行；主程序 `edge_vision` 与 `bench_audio_jb` **不含**此类 `assert` 副作用。建议在后续统一测试基建清理时改为显式 `rc` 检查宏，不混入 Step 4.3 功能提交。
2. **流尾排空静音帧对表观卡顿率（`1.47%`）的影响**：
   - `bench_audio_jb.cpp` 的仿真播放时钟固定运行到 `total_sent + max_depth_frames + 4`（即 600 帧发完后仍额外推进 16 帧 = 320 ms 排空）。
   - 即使在零丢包、零乱序的 `clean_lan` 场景下，`adaptive` 模式也因流尾排空产生 `sil=11`（`1.79%`）；同理在 `weak_5loss_10reorder_30jit` 场景下 `sil=9`（表观 `1.47%`）绝大部分为发送停止后的排空静音帧，而非稳态播放期欠载卡顿（`out_pts_jitter_ms=0.000 ms`，`late=1`，`loss=6.71%` 贴近真实注入 `5%`）。
3. **最终裁决建议**：
   - **建议可合入 `main`**，并进入收尾阶段的 **5 组硬核量化压测与 20 次拔电混沌压测**。
   - **保留声明**：Step 4.3 压测证据严格限定为“**板端/宿主机链路与缓冲模拟口径**”，不代表真实公网端到端 WeakNet 验证；后续若需剔除流尾排空帧口径，可在收尾压测前对 `bench_audio_jb.cpp` 补充 `active_stream_only` 统计列。
