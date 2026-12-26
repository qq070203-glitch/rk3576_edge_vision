# RK3576 阶段二验收自检报告（AI 动态 ROI + 断电安全预录）

> **验收日期**：2026-12-24
> **目标平台**：RK3576 开发板（Ubuntu 24.04.4 LTS，Linux 6.1.141 aarch64，GCC 13.3.0）
> **申报目标值**：`1920×1080` NV12 MPLANE、H.264、`30 FPS`（±5%）、`4000 kbps CBR`、`GOP 30`、双核 RKNN INT8 `yolov8n.rknn`（640×640）异步单槽覆写推理、ByteTrack 反哺 MPP 动态 ROI、FFmpeg (`libavformat`) 前 5s + 后 10s `fMP4`/`MPEG-TS` 封装 + 双 `fsync`
> **证据包目录**：`bench_logs/stage2_acceptance/`

---

## 0. 证据包索引

| 项目 | 证据文件 / 内容 | 状态 |
| :--- | :--- | :---: |
| 阶段二提交链 | `rk3576_edge_vision`：`e45d0d2`（Step 2.1 双核 RKNN）、`ebd3ac5`（Step 2.2 ByteTrack + 动态 ROI）、`72360b5`（Step 2.3 FFmpeg 冲突隔离 + 双 `fsync` 预录） | ✅ |
| 板端干净构建 + `ldd` 隔离 + 单测 | `bench_logs/stage2_acceptance/01_board_clean_build_and_ldd.log`（ARM64 GCC 13.3.0，`-Wall -Wextra -Werror` 零告警，`DT_RPATH` 隔离 `/usr/lib/aarch64-linux-gnu`，单测 **14/14 PASS**） | ✅ |
| 宿主机全套 Sanitizer 与单测 | `bench_logs/stage2_acceptance/02_host_sanitizers.log`（`ENABLE_FFMPEG=OFF`、`ENABLE_FFMPEG=ON`、`ASan+UBSan+LSan`、`TSan` 四组均 **14/14 PASS**） | ✅ |
| 20s 真机全开启动日志 | `bench_logs/stage2_acceptance/03_stage2_live_daemon.log`（V4L2 + MPP + 双核 RKNN + ByteTrack + RoiController + ZLMediaKit + FFmpeg fMP4） | ✅ |
| 20s 原始 SHM 采样 CSV | `bench_logs/stage2_acceptance/03_stage2_live_sample.csv`（10 条 2s 间隔原始采样：FPS、NPU P99、丢帧、RSS、FD、温度） | ✅ |
| `fMP4` & `MPEG-TS` `ffprobe` + 全帧解码 | `bench_logs/stage2_acceptance/04_ffprobe_fmp4_ts.log`（`ffprobe` + `ffmpeg -v error -i ... -f null -` 双格式解码 OK） | ✅ |
| 物理拔电实测 | 单次真机硬断电实测通过（`uptime: up 0 min` 重启后 `alarm_0001_000.mp4` 6.3 MB / 11.93s 全帧解码 OK，重启无卡死）；**20 次连续拔电待收尾混沌压测** | ⚠️ 部分完成 |

---

## 1. 计数闭环核对（`03_stage2_live_daemon.log` & `03_stage2_live_sample.csv`）

运行命令（板端）：
```bash
./build/edge_vision --config config/stage1_acceptance.conf \
  --enable-npu --enable-roi --enable-prerecord \
  --record-format fmp4 --record-dir /tmp/s2_rec_csv \
  --rknn-model /home/pi/models/yolov8n-rk3576-i8/yolov8n.rknn \
  --shm /rk3576_s2_csv --trigger-alarm-sec 6 --duration 20
```

| 核对维度 | 原始数据 | 闭环校验 |
| :--- | :--- | :---: |
| 采集 / 编码 / 推流帧数 | `599 cap / 598 enc / mpp_ok=598 / zlm_frm=598`（20s） | ✅ `598 / 20s = 29.90 FPS`，`mpp_ok == zlm_frm == enc` |
| DMA-BUF 生命周期 | `v4l2_bufs=8`, `dqbuf=599`, `qbuf=607`, `qerr=0`, `inflight=0` | ✅ `8 + 599 == 607`，零泄漏 |
| 双核 RKNN 均衡 | `rknn_ok=597`, `rknn_c0=299`, `rknn_c1=298`, `rknn_drop_cnt=0`, `rknn_err=0` | ✅ `299 + 298 == 597`，双核均衡 |
| 动态 ROI 节流 | `roi_updates_total=1`, `roi_throttled_total=597`, `roi_apply_err_cnt=0` | ✅ `1 + 597 == 598 == enc` |
| 告警预录落盘 | `rec_ffmpeg=1`, `rec_files=1`（448 帧 / 7.82 MB）, `rec_drop=0`, `rec_fsync_file=1`, `rec_fsync_dir=1`, `rec_fsync_err=0`, `rec_mux_err=0` | ✅ FD 在第 7s `74→75` 开文件，第 17s `75→74` 闭环释放 |
| 内存与温度曲线 | `VmRSS`: 预热 `64228 kB` → 录制态 `73256~73784 kB` → 13s–19s 恒定 `73784 kB`；`Temp`: `47.15~49.92 °C` | ✅ 区分预热爬升与稳态，无单调泄漏 |

---

## 2. `ffprobe` 与解码校验（`04_ffprobe_fmp4_ts.log`）

- **`fMP4`（5s 预录 + 10s 后录）**：`alarm_0001_000.mp4`（`7,990,685 B`），`format_name=mov,mp4,m4a,3gp,3g2,mj2`，`h264 1920x1080 30/1`，`duration=14.932933s`，`ffmpeg -v error -i ... -f null -` 返回 `[fmp4_decode] OK`。
- **`MPEG-TS`（第 4s 触发，10s 运行）**：`alarm_0001_000.ts`（`5,405,752 B`），`format_name=mpegts`，`h264 1920x1080 30/1`，`duration=9.932989s`，`ffmpeg -v error -i ... -f null -` 返回 `[ts_decode] OK`。
- **断电验证状态**：单次真机物理拔电已通过（`uptime: up 0 min` 重启后历史 `alarm_0001_000.mp4` 6.3 MB / 11.93s `ffprobe` + 全帧解码 OK，重启无卡死）；**20 次连续拔电待收尾混沌压测**。

---

## 3. AICR 自审查（`AGENTS.md` 第 7 节）

| 审查维度 | 发现项 | 严重程度 × 置信度 | 说明与处置建议 |
| :--- | :--- | :---: | :--- |
| 1. 并发与生命周期 | `NpuWorker` 三把叶锁无嵌套；`ByteTrackAdapter` 与 `RoiController` 主路单线程无锁；`AsyncRecorder` 先解锁 `q_mutex_` 再访问 `PrerecordRing`；TSan 14/14 零竞态。唯一可优化点：`AsyncRecorder::set_video_params()` 若在运行中动态调用不会热更新已打开的 `MuxSession`。 | 低 × 中 | 当前仅在 `start()` 前调用一次，无风险；后续支持动态分辨率切换时再扩展。 |
| 2. 资源泄漏 | 20s 实测 `dqbuf=599 / qbuf=607 / inflight=0`，`open_fds` 录制前后 `74→75→74` 闭环，`VmRSS` 后半段恒定 `73784 kB`，ASan/LSan 零泄漏。 | 无阻塞项 | 仍需在收尾阶段完成 12–24h 长时拷机曲线验证。 |
| 3. 热路径性能 | 原始板端日志出现 `[rknn] WARN: core 0/1 rknn_set_io_mem failed (ret=-4); using rknn_inputs_set fallback`（`zc_io_mem=0`），说明 NPU 旁路预处理走 RGA→CPU 缓冲→`rknn_inputs_set`（640×640×3 = 1.2 MB/帧，位于异步 NPU 线程，不阻塞视频主路 V4L2→MPP DMA-BUF 零拷贝）。 | 中 × 高 | 须如实标注为非阻塞旁路回退，不构成主路热路径 `memcpy` 红线违例；后续可排查 `rknn_create_mem_from_fd` 传入 `in_attr.fmt/size` 消除 `-4` 告警以进一步降 CPU。 |
| 4. 异常恢复 | 无目标/超时（500ms）即时 `explicit_clear`；FFmpeg 写盘失败累加 `mux_err_cnt`、fsync 失败累加 `fsync_err_cnt`；单次真实拔电已验证通过。**局限**：真机静态摄像头场景 `tracker_active_tracks=0`，动态多目标持续移动下的真实 VEPU510 非空 ROI 码率倾斜曲线尚未录屏对比；20 次连续拔电尚未执行。 | 中 × 高 | 均记录为明确未完成项，归入收尾量化与混沌压测清单，不隐瞒。 |
| 5. 规范与安全一致性 | 1) 阶段一历史归档文件（`docs/stage1_acceptance_report.md`、`bench_logs/stage1_acceptance/03_*.log`、`05_*.log`）含私有网段内网 IP；阶段二新增代码与文档均已脱敏零敏感信息。2) `third_party/ByteTrack-cpp` 保留 MIT `LICENSE` 署名。3) 看板同步状态记录于验收时点。 | 中 × 高 | **后续已闭环**：`docs/stage1_acceptance_report.md` 已脱敏并完成公开前 git 历史清理（原 `9359392` 已折叠），`bench_logs/` 已由 `.gitignore` 排除，双仓库 README 与阶段看板已同步。 |
