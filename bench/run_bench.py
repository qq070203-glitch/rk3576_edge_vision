#!/usr/bin/env python3
"""Structured JSON-first benchmark runner & Markdown renderer for rk3576_edge_vision.

Collects real git commit hash, chip temperature, CPU frequencies, and executes
host/board verification checks. Never invents or estimates missing hardware metrics.
"""

import argparse
import datetime
import json
import os
import platform
import subprocess
import sys
import time
from pathlib import Path


def run_cmd(cmd, cwd):
    t0 = time.monotonic()
    proc = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    dt_ms = round((time.monotonic() - t0) * 1000.0, 2)
    return {
        "cmd": " ".join(cmd),
        "exit_code": proc.returncode,
        "duration_ms": dt_ms,
        "stdout_tail": proc.stdout.strip().splitlines()[-10:],
        "stderr_tail": proc.stderr.strip().splitlines()[-10:],
    }


def read_git_info(repo_dir):
    try:
        commit = subprocess.check_output(
            ["git", "rev-parse", "--short", "HEAD"], cwd=repo_dir, text=True
        ).strip()
        dirty = bool(
            subprocess.check_output(
                ["git", "status", "--porcelain"], cwd=repo_dir, text=True
            ).strip()
        )
        return commit, dirty
    except Exception:
        return "unknown", False


def read_soc_temp_c():
    zones = sorted(Path("/sys/class/thermal").glob("thermal_zone*/temp"))
    for z in zones:
        try:
            raw = z.read_text().strip()
            return round(int(raw) / 1000.0, 2)
        except Exception:
            continue
    return None


def read_cpu_freqs_khz():
    freqs = {}
    for p in sorted(Path("/sys/devices/system/cpu").glob("cpu[0-9]*/cpufreq/scaling_cur_freq")):
        try:
            cpu_name = p.parts[-3]
            freqs[cpu_name] = int(p.read_text().strip())
        except Exception:
            continue
    if freqs:
        return freqs
    # Fallback to /proc/cpuinfo (WSL / x86_64 hosts without cpufreq sysfs)
    cpuinfo = Path("/proc/cpuinfo")
    if cpuinfo.exists():
        idx = 0
        for line in cpuinfo.read_text(errors="ignore").splitlines():
            if line.lower().startswith("cpu mhz"):
                try:
                    mhz = float(line.split(":", 1)[1].strip())
                    freqs[f"cpu{idx}"] = int(round(mhz * 1000.0))
                    idx += 1
                    if idx >= 8:
                        break
                except Exception:
                    continue
    return freqs


def render_markdown(data):
    meta = data["metadata"]
    lines = [
        f"# Benchmark Report: {data['project']}",
        "",
        "## Environment Metadata",
        "",
        "| Field | Value |",
        "| :--- | :--- |",
        f"| Timestamp (UTC) | `{meta['timestamp_utc']}` |",
        f"| Git Commit | `{meta['git_commit']}` (dirty: `{meta['git_dirty']}`) |",
        f"| Architecture | `{meta['arch']}` |",
        f"| Kernel | `{meta['kernel']}` |",
        f"| SoC Temp (C) | `{meta['soc_temp_c'] if meta['soc_temp_c'] is not None else 'N/A'}` |",
        f"| CPU Freqs (kHz) | `{json.dumps(meta['cpu_freq_khz'], ensure_ascii=False)}` |",
        "",
        "## Executed Checks",
        "",
        "| Check | Exit Code | Duration (ms) | Command |",
        "| :--- | :---: | :---: | :--- |",
    ]
    for r in data["results"]:
        lines.append(
            f"| {r['name']} | `{r['exit_code']}` | `{r['duration_ms']}` | `{r['cmd']}` |"
        )
    lines.append("")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description="JSON-first benchmark runner for rk3576_edge_vision")
    parser.add_argument("--json-out", help="Output path for structured JSON results")
    parser.add_argument("--md-out", help="Optional output path for rendered Markdown report")
    parser.add_argument("--render-only", help="Render Markdown from an existing JSON file")
    args = parser.parse_args()

    repo_dir = Path(__file__).resolve().parent.parent

    if args.render_only:
        data = json.loads(Path(args.render_only).read_text())
        md = render_markdown(data)
        if args.md_out:
            Path(args.md_out).parent.mkdir(parents=True, exist_ok=True)
            Path(args.md_out).write_text(md)
        else:
            sys.stdout.write(md)
        return 0

    commit, dirty = read_git_info(repo_dir)
    ts = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    json_out = Path(args.json_out) if args.json_out else repo_dir / "bench_logs" / f"edge_vision_{ts}.json"
    json_out.parent.mkdir(parents=True, exist_ok=True)

    results = []
    test_bin = repo_dir / "build" / "test_edge_vision_core"
    if test_bin.exists():
        r = run_cmd([str(test_bin)], repo_dir)
        r["name"] = "unit_tests_core"
        results.append(r)

    payload = {
        "project": "rk3576_edge_vision",
        "metadata": {
            "timestamp_utc": ts,
            "git_commit": commit,
            "git_dirty": dirty,
            "arch": platform.machine(),
            "kernel": platform.release(),
            "soc_temp_c": read_soc_temp_c(),
            "cpu_freq_khz": read_cpu_freqs_khz(),
        },
        "results": results,
    }

    json_out.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n")
    print(f"[bench] wrote JSON: {json_out}")

    if args.md_out:
        md_path = Path(args.md_out)
        md_path.parent.mkdir(parents=True, exist_ok=True)
        md_path.write_text(render_markdown(payload))
        print(f"[bench] wrote Markdown: {md_path}")

    return 0 if all(r["exit_code"] == 0 for r in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
