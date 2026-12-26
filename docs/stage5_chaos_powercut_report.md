# 阶段五 · 第 5 组验收报告：混沌灾难注入与 20 次真机物理拔电汇总

> **日期**：2026-12-26  
> **仓库与分支**：`rk3576_edge_vision` 分支 `feat/stage5-acceptance`（基线 `abd572c`）+ 联动 `rk3576_ipc_ota`（`feat/stage5-shm-bench@8830667`）  
> **ABI 守恒**：`include/ipc_schema.h` **零修改**（ABI v2.0）  
> **原始证据目录**：`bench_logs/stage5_powercut/`（`powercut_ledger.csv`、各轮日志、`ota/state/`、`ota/incidents/`，`.gitignore` 已排除）  
> **安全边界**：全部 OTA 拔电严格限定于隔离目录 `bench_logs/stage5_powercut/ota/`（未触碰 U-Boot / Kernel / Rootfs / `/dev/watchdog`）；文档不含任何内网 IP、SSH 别名、密钥或凭据。

---

## 一、 全项目混沌灾难注入总览（阶段三～五闭环）

| 混沌用例 | 验收指标 | 实测结果 | 判定 | 证据位置 |
| :--- | :--- | :--- | :---: | :--- |
| 强杀写进程零死锁（`SIGKILL`） | 不死锁、`CRC32`/奇偶序拦截脏读、重连恢复 | `shm_read_telemetry_ro()` **`0 us`** 返回 `-11 (-EAGAIN)`、`dirty_read_drop_count=1`、前序合法槽无损，重连自 `seq=3` 续写 | ✅ PASS | `rk3576_ipc_ota/docs/stage5_shm_bus_report.md` |
| 业务假死检测与自愈（`SIGSTOP`） | `5.0 s ± 0.5 s` 判定、停喂+黑匣子+强杀+退避拉起 | **`5,022 ms`** 精准触发 → 停喂 WDT → 黑匣子 `7,588 B` → 强杀 → `100 ms` 退避拉起恢复心跳 | ✅ PASS | `rk3576_ipc_ota/docs/stage3_step1_acceptance_report.md` |
| USB 麦克风运行时热插拔 | 拔出不崩、静音兜底、插回自动重连 | 拔出捕获 `-19 (ENODEV)` 切静音兜底（`339 帧 = 6.78 s`），视频零阻塞；插回自动重连 `unplug=1 / reconn=1`，`OpenFDs 73→72→73` | ✅ PASS | `docs/stage4_1_acceptance_report.md` |
| 坏包 / 假签名 / 黑名单拦截 | 100% 拦截丢弃、0 误切槽 | 伪造 Ed25519 拦截 `rc=4` 并 `unlink`；黑名单拦截 `rc=2`；双份状态单份损坏 100% 自愈 | ✅ PASS | `rk3576_ipc_ota/docs/stage3_step2_acceptance_report.md` |
| 录像 + OTA **20 次真机物理拔电** | 历史录像 100% 可解码、`.tmp` 自动清理、OTA 软链/双份 CRC32 100% 完好/自动回滚 | **真实重启断电 20 / 20 PASS**（详见第二节明细；另 1 次 `round=19` 未实际掉电重启已诚实剔除不计入）；`dmesg` 零 `ext4` 报错；黑匣子经历 87 次自动回滚仍严格轮转保留 **5 份 / 84 KB**（配额 8 MB） | ✅ PASS | `bench_logs/stage5_powercut/powercut_ledger.csv` |

---

## 二、 20 次真机物理拔电逐轮明细（`powercut_ledger.csv`）

![Stage 5 20x Physical Power-Cut Ledger](assets/stage5_chaos_powercut.svg)

- **基线录像**（`round=0` 落盘并 `sync`，每轮重启后均复核 SHA-256 + `ffmpeg -v error -f null -` 全帧解码）：
  - `rec_baseline/fmp4/alarm_0001_000.mp4`：`14.976 s` / `8,064,419 B`（`H.264 1920×1080 + AAC`）→ 拔电 20 次后 **`FINAL_DECODE_OK`**
  - `rec_baseline/ts/alarm_0001_000.ts`：`15.040 s` / `8,281,400 B`（`H.264 1920×1080 + AAC`）→ 拔电 20 次后 **`FINAL_DECODE_OK`**
- **计次诚信说明**：逐轮核查 `boot_uptime_s` 与 `uptime -s`。`round=17`（`06:33:23 - 420.7s = 06:26:22`，晚于 `06:25:55` arm 时刻）**确为真重启**；`round=19`（`boot_since=06:34:07` 与 `round=18` 相同）**未实际掉电重启，已诚实排除出 20 次计数**，由 `round=21` 补足满额 **20 次真实物理断电重启**。

| 真实序号 | 脚本轮次 | 场景阶段 | 启动 `uptime` (s) | 基线解码 | 在途 `.tmp`/成品 | OTA 软链与哈希 | 双份 CRC32 | 关键现场证据 | 判定 |
| :---: | :---: | :--- | ---: | :---: | :---: | :---: | :---: | :--- | :---: |
| 1 | 1 | `rec_fmp4` | 34.6 | OK | `1.84 MB .tmp` → `1→0` | `slot_a` OK | `2/2` | 无损坏成品 `.mp4`，启动自动清理 `.tmp` | PASS |
| 2 | 2 | `rec_fmp4` | 27.7 | OK | `1.84 MB .tmp` → `1→0` | `slot_a` OK | `2/2` | 同上 | PASS |
| 3 | 3 | `rec_fmp4` | 19.4 | OK | `1.84 MB .tmp` → `1→0` | `slot_a` OK | `2/2` | 同上 | PASS |
| 4 | 4 | `rec_fmp4` | 22.7 | OK | `2.10 MB .tmp` → `1→0` | `slot_a` OK | `2/2` | 同上 | PASS |
| 5 | 5 | `rec_fmp4` | 19.2 | OK | `2.10 MB .tmp` → `1→0` | `slot_a` OK | `2/2` | 同上 | PASS |
| 6 | 6 | `rec_ts` | 26.2 | OK | `2.62 MB .tmp` → `1→0` | `slot_a` OK | `2/2` | 无损坏成品 `.ts`，启动自动清理 `.tmp` | PASS |
| 7 | 7 | `rec_ts` | 46.4 | OK | `2.62 MB .tmp` → `1→0` | `slot_a` OK | `2/2` | 同上 | PASS |
| 8 | 8 | `rec_ts` | 25.0 | OK | `2.62 MB .tmp` → `1→0` | `slot_a` OK | `2/2` | 同上 | PASS |
| 9 | 9 | `rec_ts` | 33.6 | OK | `2.62 MB .tmp` → `1→0` | `slot_a` OK | `2/2` | 同上 | PASS |
| 10 | 10 | `rec_ts` | 35.3 | OK | `2.62 MB .tmp` → `1→0` | `slot_a` OK | `2/2` | 同上 | PASS |
| 11 | 11 | `ota_switch` | 63.6 | OK | `tmp_left=0` | `slot_a` OK | `2/2` | `gen=31`，击中在途 `ota_staged.bin`（56 B），重启后无缝切槽 | PASS |
| 12 | 12 | `ota_switch` | 48.2 | OK | `tmp_left=0` | `slot_a` OK | `2/2` | `gen=53` | PASS |
| 13 | 13 | `ota_switch` | 24.3 | OK | `tmp_left=0` | `slot_a` OK | `2/2` | `gen=173`（已完成 120 轮切换后断电） | PASS |
| 14 | 14 | `ota_switch` | 140.9 | OK | `tmp_left=0` | `slot_a` OK | `2/2` | `gen=293` | PASS |
| 15 | 15 | `ota_switch` | 160.7 | OK | `tmp_left=0` | `slot_a` OK | `2/2` | `gen=315`，击中在途 `ota_staged.bin`（56 B） | PASS |
| 16 | 16 | `ota_bad` | 23.6 | OK | `tmp_left=0` | `slot_a` OK | `2/2` | `gen=5`，`2.0.0-bad-r16` 已拉黑 `bl=1`，arm 时捕到 `ota_state.b.bin.tmp.901` | PASS |
| 17 | 17 | `ota_bad` | 420.7 | OK | `tmp_left=0` | `slot_a` OK | `2/2` | `gen=30`，重启后状态为 **`act=1 (slot_b) st=1 (TRIAL)`**，`edge_daemon` 自动回滚至 `slot_a` | PASS |
| 18 | 18 | `ota_bad` | 71.5 | OK | `tmp_left=0` | `slot_a` OK | `2/2` | `gen=25`，`bl=6` | PASS |
| — | *19* | *`ota_bad`* | *226.6* | *OK* | *`tmp_left=0`* | *`slot_a` OK* | *`2/2`* | *未真掉电重启（与 r18 同 `boot_since`），**不计入 20 次*** | *排除* |
| 19 | 20 | `ota_bad` | 101.6 | OK | `tmp_left=0` | `slot_a` OK | `2/2` | `gen=29`，`bl=7`，新冷启动 `06:47:39` | PASS |
| 20 | 21 | `ota_bad` | 91.1 | OK | `tmp_left=0` | `slot_a` OK | `2/2` | `gen=61`，`bl=8`，新冷启动 `06:50:45` | PASS |

---

## 三、 附加验证：黑匣子配额与文件系统完整性

- **黑匣子硬配额实测**：`ota_bad` 连续循环累计触发 **`87` 次自动回滚**（`ota/incidents/` 下落盘 87 份 `rollback_*.json`，共 `1.3 MB`），但 `ota/blackbox/` 严格自动轮转维持在 **`5` 份 / `84 KB`**（远低于 `8 MB` 硬配额，未撑爆 TF 卡）。
- **文件系统复核**：最终 `dmesg` 无 `ext4` error/corruption 报错。
- **阶段五全量报告索引**：
  - 第 1、2 组：[stage5_perf_and_audio_report.md](stage5_perf_and_audio_report.md)
  - 第 3 组：`rk3576_ipc_ota/docs/stage5_shm_bus_report.md`
  - 第 4 组：[stage5_soak12h_report.md](stage5_soak12h_report.md)
  - 第 5 组：本报告（`docs/stage5_chaos_powercut_report.md`）

> **合入与边界说明**：双仓库阶段五分支（`rk3576_ipc_ota@feat/stage5-shm-bench`、`rk3576_edge_vision@feat/stage5-acceptance`）均已合入各自 `main` 并同步更新双仓库 `README.md`；阶段五已明确记录的缺口（无 FP16 模型、内核 `6.1.141` 无匹配 `perf`、静置镜头无动态多目标 ROI 码率曲线、手写单测框架未迁 GoogleTest 与 `test_core.cpp` `assert(副作用)`）保持诚实未勾/注明。
