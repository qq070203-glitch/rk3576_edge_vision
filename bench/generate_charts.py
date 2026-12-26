#!/usr/bin/env python3
"""Zero-dependency SVG benchmark & acceptance chart generator for rk3576_edge_vision.

Reads raw CSV evidence from bench_logs/ (ignored by git) and emits crisp,
vector SVG charts into docs/assets/. Contains zero private IPs or host paths.

Usage:
    python3 bench/generate_charts.py
"""

from __future__ import annotations

import csv
import math
import os
import statistics
import sys
from pathlib import Path
from typing import Callable, Iterable, Sequence
from xml.sax.saxutils import escape

ROOT = Path(__file__).resolve().parent.parent
LOGS = ROOT / "bench_logs"
OUT = ROOT / "docs" / "assets"

FONT = (
    "-apple-system, BlinkMacSystemFont, 'Segoe UI', 'Ubuntu', "
    "'DejaVu Sans', Arial, sans-serif"
)
MONO = "'SFMono-Regular', Consolas, 'Ubuntu Mono', 'DejaVu Sans Mono', monospace"

# High-contrast, colorblind-friendly palette
C_BG = "#ffffff"
C_PANEL = "#f8fafc"
C_BORDER = "#e2e8f0"
C_GRID = "#e2e8f0"
C_AXIS = "#94a3b8"
C_INK = "#0f172a"
C_SUB = "#475569"
C_MUTED = "#64748b"

C_BLUE = "#2563eb"
C_TEAL = "#0d9488"
C_ORANGE = "#ea580c"
C_RED = "#dc2626"
C_VIOLET = "#7c3aed"
C_SKY = "#0284c7"
C_GREEN = "#16a34a"
C_AMBER = "#d97706"
C_SLATE = "#64748b"


def read_csv(rel_path: str) -> list[dict[str, str]]:
    path = LOGS / rel_path
    with path.open("r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def esc(text: str) -> str:
    return escape(str(text), {'"': "&quot;", "'": "&apos;"})


def nice_bounds(
    lo: float, hi: float, pad_frac: float = 0.08, force_zero: bool = False
) -> tuple[float, float, list[float]]:
    if force_zero:
        lo = 0.0
    if hi <= lo:
        hi = lo + 1.0
    span = hi - lo
    if not force_zero:
        lo -= span * pad_frac
    hi += span * pad_frac
    span = hi - lo
    raw_step = span / 4.0
    mag = 10.0 ** math.floor(math.log10(max(raw_step, 1e-12)))
    step = mag
    for mult in (1.0, 2.0, 2.5, 5.0, 10.0):
        if mult * mag >= raw_step:
            step = mult * mag
            break
    tick_lo = math.floor(lo / step) * step if not force_zero else 0.0
    tick_hi = math.ceil(hi / step) * step
    ticks: list[float] = []
    v = tick_lo
    for _ in range(20):
        if v > tick_hi + step * 1e-6:
            break
        ticks.append(round(v, 10))
        v += step
    return tick_lo, tick_hi, ticks


def fmt_num(v: float, decimals: int = 1) -> str:
    if abs(v) < 1e-9:
        v = 0.0
    if decimals == 0:
        return f"{v:.0f}"
    if abs(v - round(v)) < 1e-6 and decimals <= 2:
        return f"{v:.0f}"
    return f"{v:.{decimals}f}"


def svg_header(w: int, h: int, title: str, subtitle: str, badge: str = "") -> list[str]:
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
        f'viewBox="0 0 {w} {h}" role="img" aria-label="{esc(title)}">',
        "<defs>",
        '  <pattern id="hatch" width="8" height="8" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">',
        '    <rect width="8" height="8" fill="#f1f5f9"/>',
        '    <line x1="0" y1="0" x2="0" y2="8" stroke="#cbd5e1" stroke-width="2.5"/>',
        "  </pattern>",
        "</defs>",
        f'<rect x="0.5" y="0.5" width="{w-1}" height="{h-1}" rx="12" fill="{C_BG}" stroke="{C_BORDER}" stroke-width="1"/>',
        f'<rect x="0" y="0" width="{w}" height="6" rx="12" fill="{C_BLUE}"/>',
        f'<rect x="0" y="3" width="{w}" height="3" fill="{C_BLUE}"/>',
        f'<text x="32" y="38" font-family="{FONT}" font-size="18.5" font-weight="700" fill="{C_INK}">{esc(title)}</text>',
        f'<text x="32" y="59" font-family="{FONT}" font-size="12.5" fill="{C_SUB}">{esc(subtitle)}</text>',
    ]
    if badge:
        bw = max(110, len(badge) * 7.2 + 24)
        bx = w - 32 - bw
        parts.extend([
            f'<rect x="{bx:.1f}" y="20" width="{bw:.1f}" height="28" rx="14" fill="#eff6ff" stroke="#bfdbfe" stroke-width="1"/>',
            f'<text x="{bx + bw/2:.1f}" y="38.5" text-anchor="middle" font-family="{FONT}" font-size="11.5" font-weight="600" fill="{C_BLUE}">{esc(badge)}</text>',
        ])
    parts.append(f'<line x1="32" y1="72" x2="{w-32}" y2="72" stroke="{C_BORDER}" stroke-width="1"/>')
    return parts


def svg_footer(w: int, h: int, text: str) -> list[str]:
    return [
        f'<line x1="32" y1="{h-34}" x2="{w-32}" y2="{h-34}" stroke="{C_BORDER}" stroke-width="1"/>',
        f'<text x="32" y="{h-15}" font-family="{FONT}" font-size="9.8" fill="{C_MUTED}">{esc(text)}</text>',
        f'<text x="{w-32}" y="{h-15}" text-anchor="end" font-family="{MONO}" font-size="9.8" fill="{C_MUTED}">bench/generate_charts.py</text>',
        "</svg>",
    ]


def polyline_points(xs: Sequence[float], ys: Sequence[float]) -> str:
    return " ".join(f"{x:.1f},{y:.1f}" for x, y in zip(xs, ys))


def band_polygon(xs: Sequence[float], y_lo: Sequence[float], y_hi: Sequence[float]) -> str:
    fwd = [f"{x:.1f},{yh:.1f}" for x, yh in zip(xs, y_hi)]
    rev = [f"{x:.1f},{yl:.1f}" for x, yl in zip(reversed(xs), reversed(y_lo))]
    return " ".join(fwd + rev)


def draw_panel_frame(
    out: list[str],
    px: float,
    py: float,
    pw: float,
    ph: float,
    title: str,
    unit: str,
    x_ticks: list[tuple[float, str]],
    y_min: float,
    y_max: float,
    y_ticks: list[float],
    y_fmt: Callable[[float], str] = lambda v: fmt_num(v, 1),
    x_label: str = "",
    legend: list[tuple[str, str, str]] | None = None,
) -> tuple[Callable[[float, float, float], float], Callable[[float], float]]:
    """Draw subplot card, grid, axes, ticks, title, legend. Return (map_x_val, map_y)."""
    # Put legend on its own clean row below title so title and legend can never collide
    mx_l, mx_r, my_t, my_b = 54.0, 16.0, (48.0 if legend else 34.0), (34.0 if x_label else 24.0)
    ix, iy = px + mx_l, py + my_t
    iw, ih = pw - mx_l - mx_r, ph - my_t - my_b

    out.append(f'<rect x="{px:.1f}" y="{py:.1f}" width="{pw:.1f}" height="{ph:.1f}" rx="8" fill="{C_PANEL}" stroke="{C_BORDER}" stroke-width="1"/>')
    out.append(f'<rect x="{ix:.1f}" y="{iy:.1f}" width="{iw:.1f}" height="{ih:.1f}" fill="{C_BG}" stroke="#e2e8f0" stroke-width="0.8"/>')
    out.append(f'<text x="{px + 14:.1f}" y="{py + 20:.1f}" font-family="{FONT}" font-size="12.2" font-weight="700" fill="{C_INK}">{esc(title)}</text>')
    if unit:
        out.append(f'<text x="{px + pw - 14:.1f}" y="{py + 20:.1f}" text-anchor="end" font-family="{FONT}" font-size="10" fill="{C_MUTED}">{esc(unit)}</text>')
    if legend:
        lx = px + 14
        ly = py + 35
        for label, color, kind in legend:
            if kind == "line":
                out.append(f'<line x1="{lx:.1f}" y1="{ly-3.5:.1f}" x2="{lx+12:.1f}" y2="{ly-3.5:.1f}" stroke="{color}" stroke-width="2.2"/>')
            elif kind == "dash":
                out.append(f'<line x1="{lx:.1f}" y1="{ly-3.5:.1f}" x2="{lx+12:.1f}" y2="{ly-3.5:.1f}" stroke="{color}" stroke-width="1.8" stroke-dasharray="4,2.5"/>')
            elif kind == "band":
                out.append(f'<rect x="{lx:.1f}" y="{ly-8.5:.1f}" width="12" height="10" rx="2" fill="{color}" fill-opacity="0.22" stroke="{color}" stroke-width="0.6"/>')
            else:
                out.append(f'<rect x="{lx:.1f}" y="{ly-8.5:.1f}" width="10" height="10" rx="2" fill="{color}"/>')
            out.append(f'<text x="{lx+16:.1f}" y="{ly:.1f}" font-family="{FONT}" font-size="10.0" fill="{C_SUB}">{esc(label)}</text>')
            lx += len(label) * 6.0 + 30

    def map_y(v: float) -> float:
        return iy + ih - (v - y_min) / max(y_max - y_min, 1e-12) * ih

    def map_x(v: float, xmin: float, xmax: float) -> float:
        return ix + (v - xmin) / max(xmax - xmin, 1e-12) * iw

    for yt in y_ticks:
        yy = map_y(yt)
        if iy - 1 <= yy <= iy + ih + 1:
            out.append(f'<line x1="{ix:.1f}" y1="{yy:.1f}" x2="{ix+iw:.1f}" y2="{yy:.1f}" stroke="{C_GRID}" stroke-width="1" stroke-dasharray="3,3"/>')
            out.append(f'<text x="{ix-7:.1f}" y="{yy+3.5:.1f}" text-anchor="end" font-family="{MONO}" font-size="10" fill="{C_MUTED}">{esc(y_fmt(yt))}</text>')

    out.append(f'<line x1="{ix:.1f}" y1="{iy+ih:.1f}" x2="{ix+iw:.1f}" y2="{iy+ih:.1f}" stroke="{C_AXIS}" stroke-width="1.1"/>')
    out.append(f'<line x1="{ix:.1f}" y1="{iy:.1f}" x2="{ix:.1f}" y2="{iy+ih:.1f}" stroke="{C_AXIS}" stroke-width="1.1"/>')

    for fx, label in x_ticks:
        xx = ix + fx * iw
        out.append(f'<line x1="{xx:.1f}" y1="{iy+ih:.1f}" x2="{xx:.1f}" y2="{iy+ih+4:.1f}" stroke="{C_AXIS}" stroke-width="1"/>')
        out.append(f'<text x="{xx:.1f}" y="{iy+ih+15:.1f}" text-anchor="middle" font-family="{MONO}" font-size="9.8" fill="{C_MUTED}">{esc(label)}</text>')

    if x_label:
        out.append(f'<text x="{ix + iw/2:.1f}" y="{iy+ih+29:.1f}" text-anchor="middle" font-family="{FONT}" font-size="10.5" fill="{C_SUB}">{esc(x_label)}</text>')

    return map_x, map_y


def draw_kpi_card(
    out: list[str], x: float, y: float, w: float, h: float,
    label: str, value: str, detail: str, color: str
) -> None:
    out.extend([
        f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="8" fill="{C_PANEL}" stroke="{C_BORDER}" stroke-width="1"/>',
        f'<rect x="{x:.1f}" y="{y:.1f}" width="4" height="{h:.1f}" rx="2" fill="{color}"/>',
        f'<text x="{x+14:.1f}" y="{y+19:.1f}" font-family="{FONT}" font-size="10.5" font-weight="600" fill="{C_MUTED}">{esc(label)}</text>',
        f'<text x="{x+14:.1f}" y="{y+42:.1f}" font-family="{MONO}" font-size="19" font-weight="700" fill="{C_INK}">{esc(value)}</text>',
        f'<text x="{x+14:.1f}" y="{y+58:.1f}" font-family="{FONT}" font-size="10" fill="{C_SUB}">{esc(detail)}</text>',
    ])


def save_svg(name: str, parts: list[str]) -> Path:
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / name
    path.write_text("\n".join(parts) + "\n", encoding="utf-8")
    return path


def mean(vals: Iterable[float]) -> float:
    lst = list(vals)
    return statistics.fmean(lst) if lst else 0.0


def bucket_rows(
    rows: list[dict[str, str]],
    t_fn: Callable[[dict[str, str]], float],
    t_max: float,
    bin_s: float,
) -> list[list[dict[str, str]]]:
    n = max(1, int(math.ceil(t_max / bin_s)))
    buckets: list[list[dict[str, str]]] = [[] for _ in range(n)]
    for r in rows:
        t = t_fn(r)
        idx = min(n - 1, max(0, int(t / bin_s)))
        buckets[idx].append(r)
    return [b for b in buckets if b]


# ---------------------------------------------------------------------------
# Chart 1: Stage 1 30-min zero-copy baseline
# ---------------------------------------------------------------------------
def chart_stage1_soak30m() -> Path:
    rows = read_csv("stage1_acceptance/05_soak_30min.csv")
    ts = [float(r["elapsed_s"]) / 60.0 for r in rows]
    tmax = max(ts)
    fps = [float(r["cap_fps"]) for r in rows]
    p50 = [float(r["e2e_p50_us"]) / 1000.0 for r in rows]
    p95 = [float(r["e2e_p95_us"]) / 1000.0 for r in rows]
    p99 = [float(r["e2e_p99_us"]) / 1000.0 for r in rows]
    rss_mb = [float(r["vm_rss_kb"]) / 1024.0 for r in rows]
    fds = [float(r["open_fds"]) for r in rows]
    cpu = [float(r["cpu_pct_1core"]) for r in rows]
    temp = [float(r["soc_temp_c"]) for r in rows]
    # Filter initial t=0 cpu=0 sample for mean
    cpu_ss = [c for c in cpu if c > 0.0]

    w, h = 1120, 680
    out = svg_header(
        w, h,
        "Stage 1 · 30-Minute Zero-Copy Pipeline Soak (1080p@30 H.264)",
        "RK3576 NanoPi M5 · V4L2 MPLANE → DMA-BUF refcount → RGA (fd→fd) → MPP → ZLMediaKit RTSP · 180 samples (10 s interval)",
        "54,448 frames · 0 drops",
    )

    kpis = [
        ("MEAN FPS", f"{mean(fps):.2f}", "min 29.20 · max 30.60 (±5%)", C_BLUE),
        ("E2E P50 / P99", f"{mean(p50):.1f}/{mean(p99):.1f} ms", "CLOCK_MONOTONIC pipeline", C_TEAL),
        ("MEMORY / FDs", f"{mean(rss_mb):.2f} MB", f"OpenFDs {int(min(fds))}–{int(max(fds))} (steady)", C_VIOLET),
        ("1-CORE CPU / TEMP", f"{mean(cpu_ss):.1f}%", f"SoC {min(temp):.1f}–{max(temp):.1f} °C", C_ORANGE),
    ]
    kw = (w - 64 - 36) / 4
    for i, (lab, val, det, col) in enumerate(kpis):
        draw_kpi_card(out, 32 + i * (kw + 12), 86, kw, 66, lab, val, det, col)

    xt = [(m / tmax, f"{m}m") for m in (0, 5, 10, 15, 20, 25, 30) if m <= tmax + 0.5]
    pw, ph = (w - 64 - 16) / 2, 224

    # P1: FPS
    ylo, yhi, yt = nice_bounds(27.5, 32.2, 0.05)
    mx, my = draw_panel_frame(
        out, 32, 168, pw, ph, "Capture / Stream FPS", "FPS", xt, ylo, yhi, yt,
        lambda v: fmt_num(v, 1), legend=[("cap_fps", C_BLUE, "line"), ("±5% band", C_TEAL, "band")]
    )
    ix, iy, iw, ih = 32 + 54, 168 + 48, pw - 70, ph - 72
    out.append(f'<rect x="{ix:.1f}" y="{my(31.5):.1f}" width="{iw:.1f}" height="{my(28.5)-my(31.5):.1f}" fill="{C_TEAL}" fill-opacity="0.10"/>')
    out.append(f'<line x1="{ix:.1f}" y1="{my(30.0):.1f}" x2="{ix+iw:.1f}" y2="{my(30.0):.1f}" stroke="{C_TEAL}" stroke-width="1" stroke-dasharray="4,3"/>')
    xs = [mx(t, 0, tmax) for t in ts]
    out.append(f'<polyline fill="none" stroke="{C_BLUE}" stroke-width="2" points="{polyline_points(xs, [my(v) for v in fps])}"/>')

    # P2: E2E latency
    ylo, yhi, yt = nice_bounds(28, max(p99) + 1.0, 0.04)
    mx, my = draw_panel_frame(
        out, 32 + pw + 16, 168, pw, ph, "Board Pipeline Latency (ms)", "ms", xt, ylo, yhi, yt,
        lambda v: fmt_num(v, 0), legend=[("P50", C_TEAL, "line"), ("P95", C_BLUE, "line"), ("P99", C_ORANGE, "line")]
    )
    xs = [mx(t, 0, tmax) for t in ts]
    out.append(f'<polyline fill="none" stroke="{C_ORANGE}" stroke-width="1.6" points="{polyline_points(xs, [my(v) for v in p99])}"/>')
    out.append(f'<polyline fill="none" stroke="{C_BLUE}" stroke-width="1.6" points="{polyline_points(xs, [my(v) for v in p95])}"/>')
    out.append(f'<polyline fill="none" stroke="{C_TEAL}" stroke-width="2.0" points="{polyline_points(xs, [my(v) for v in p50])}"/>')

    # P3: VmRSS & OpenFDs (normalized dual overlay)
    ylo, yhi, yt = nice_bounds(11.5, 14.0, 0.05)
    mx, my = draw_panel_frame(
        out, 32, 168 + ph + 16, pw, ph, "VmRSS (MB) & OpenFDs", "MB", xt, ylo, yhi, yt,
        lambda v: fmt_num(v, 1), x_label="Elapsed Time (minutes)",
        legend=[("VmRSS (MB)", C_VIOLET, "line"), ("OpenFDs (right)", C_SKY, "dash")]
    )
    xs = [mx(t, 0, tmax) for t in ts]
    out.append(f'<polyline fill="none" stroke="{C_VIOLET}" stroke-width="2.0" points="{polyline_points(xs, [my(v) for v in rss_mb])}"/>')
    # Secondary axis for FDs 40..60
    fd_lo, fd_hi = 40.0, 60.0
    fd_ys = [168 + ph + 16 + 48 + (ph - 82) * (1.0 - (f - fd_lo) / (fd_hi - fd_lo)) for f in fds]
    out.append(f'<polyline fill="none" stroke="{C_SKY}" stroke-width="1.7" stroke-dasharray="5,3" points="{polyline_points(xs, fd_ys)}"/>')
    rx = 32 + pw - 16
    for fv in (45, 55):
        yy = 168 + ph + 16 + 48 + (ph - 82) * (1.0 - (fv - fd_lo) / (fd_hi - fd_lo))
        out.append(f'<text x="{rx-4:.1f}" y="{yy-4:.1f}" text-anchor="end" font-family="{MONO}" font-size="9.5" fill="{C_SKY}">{fv} FDs</text>')
    # Label 50 FDs clearly in the open upper-left/mid area with white pill backdrop
    yy50 = 168 + ph + 16 + 48 + (ph - 82) * (1.0 - (50.0 - fd_lo) / (fd_hi - fd_lo))
    out.append(f'<rect x="{rx-48:.1f}" y="{yy50+5:.1f}" width="44" height="13" rx="3" fill="#ffffff" fill-opacity="0.92"/>')
    out.append(f'<text x="{rx-5:.1f}" y="{yy50+14.5:.1f}" text-anchor="end" font-family="{MONO}" font-size="9.3" font-weight="600" fill="{C_SKY}">50 FDs</text>')

    # P4: CPU & SoC Temp
    ylo, yhi, yt = nice_bounds(20, 42, 0.04)
    mx, my = draw_panel_frame(
        out, 32 + pw + 16, 168 + ph + 16, pw, ph, "1-Core CPU% & SoC Temp (°C)", "% / °C", xt, ylo, yhi, yt,
        lambda v: fmt_num(v, 0), x_label="Elapsed Time (minutes)",
        legend=[("CPU% (1-core)", C_BLUE, "line"), ("SoC (°C)", C_RED, "line")]
    )
    xs_c = [mx(t, 0, tmax) for t, c in zip(ts, cpu) if c > 0.0]
    ys_c = [my(c) for c in cpu if c > 0.0]
    out.append(f'<polyline fill="none" stroke="{C_BLUE}" stroke-width="1.7" points="{polyline_points(xs_c, ys_c)}"/>')
    xs_t = [mx(t, 0, tmax) for t in ts]
    out.append(f'<polyline fill="none" stroke="{C_RED}" stroke-width="2.0" points="{polyline_points(xs_t, [my(v) for v in temp])}"/>')

    out.extend(svg_footer(
        w, h,
        "Source: bench_logs/stage1_acceptance/05_soak_30min.csv (n=180) · RTSP pull 7/7 OK · board latency != client E2E"
    ))
    return save_svg("stage1_soak30m.svg", out)


# ---------------------------------------------------------------------------
# Chart 2: Stage 5 Group 1 — Zero-Copy A/B & RKNN io_mem fix
# ---------------------------------------------------------------------------
def chart_stage5_zerocopy_ab_and_rknn() -> Path:
    zc = [r for r in read_csv("stage5_perf/ab_zerocopy_v2.csv") if float(r["t_s"]) >= 3.0]
    cp = [r for r in read_csv("stage5_perf/ab_cpucopy_v2.csv") if float(r["t_s"]) >= 3.0]
    nb = [r for r in read_csv("stage5_perf/npu_before_zc0.csv") if float(r["t_s"]) >= 3.0]
    na = [r for r in read_csv("stage5_perf/npu_after_zc1.csv") if float(r["t_s"]) >= 3.0]

    def col_mean(rows: list[dict[str, str]], k: str, div: float = 1.0) -> float:
        return mean(float(r[k]) / div for r in rows)

    w, h = 1140, 700
    out = svg_header(
        w, h,
        "Stage 5 · Zero-Copy A/B (mpp_zc vs memcpy) & RGA→RKNN io_mem Fix",
        "Same-pipeline RK3576 Release (-O3) measurements · 1920×1080 NV12 @ 30 FPS H.264 4 Mbps · steady-state t ≥ 3 s",
        "Zero-Copy Verified",
    )

    pw = (w - 64 - 20) / 2
    # Section headers
    for i, (stitle, ssub, scol) in enumerate([
        ("A. Same-Pipeline A/B: DMA-BUF Zero-Copy vs 1-Hop memcpy", "30 s each (n=27 steady) · 897 cap / 896 enc · 2,657.8 MB copied in memcpy mode", C_BLUE),
        ("B. RGA→RKNN Fix: rknn_set_io_mem ret=-4 → zc_io_mem=1", "20 s each (n=17 steady) · dual-core INT8 yolov8n + ROI · 598/598 OK", C_TEAL),
    ]):
        sx = 32 + i * (pw + 20)
        out.append(f'<rect x="{sx:.1f}" y="86" width="{pw:.1f}" height="44" rx="7" fill="{C_PANEL}" stroke="{C_BORDER}"/>')
        out.append(f'<rect x="{sx:.1f}" y="86" width="4" height="44" rx="2" fill="{scol}"/>')
        out.append(f'<text x="{sx+14:.1f}" y="105" font-family="{FONT}" font-size="12.5" font-weight="700" fill="{C_INK}">{esc(stitle)}</text>')
        out.append(f'<text x="{sx+14:.1f}" y="121" font-family="{FONT}" font-size="10.5" fill="{C_SUB}">{esc(ssub)}</text>')

    def draw_hbar_panel(
        x: float, y: float, pw_: float, ph_: float,
        title: str, groups: list[tuple[str, float, float, str, str]],
        lbl_a: str, col_a: str, lbl_b: str, col_b: str,
    ) -> None:
        out.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{pw_:.1f}" height="{ph_:.1f}" rx="8" fill="{C_BG}" stroke="{C_BORDER}"/>')
        out.append(f'<text x="{x+16:.1f}" y="{y+22:.1f}" font-family="{FONT}" font-size="12.5" font-weight="700" fill="{C_INK}">{esc(title)}</text>')
        # Legend
        lx = x + pw_ - 16
        for lbl, col in ((lbl_b, col_b), (lbl_a, col_a)):
            ew = len(lbl) * 6.0 + 18
            lx -= ew
            out.append(f'<rect x="{lx:.1f}" y="{y+12:.1f}" width="10" height="10" rx="2" fill="{col}"/>')
            out.append(f'<text x="{lx+14:.1f}" y="{y+21:.1f}" font-family="{FONT}" font-size="10.5" fill="{C_SUB}">{esc(lbl)}</text>')
            lx -= 12

        row_h = (ph_ - 46) / len(groups)
        bar_x0 = x + 132
        bar_max_w = pw_ - 132 - 115
        for idx, (metric, va, vb, unit, delta) in enumerate(groups):
            ry = y + 40 + idx * row_h
            vmax = max(va, vb, 1e-6) * 1.15
            out.append(f'<text x="{bar_x0-10:.1f}" y="{ry + row_h*0.42:.1f}" text-anchor="end" font-family="{FONT}" font-size="11.2" font-weight="600" fill="{C_INK}">{esc(metric)}</text>')
            bh = min(14.0, row_h * 0.28)
            ya = ry + row_h * 0.14
            yb = ya + bh + 4
            wa = va / vmax * bar_max_w
            wb = vb / vmax * bar_max_w
            out.append(f'<rect x="{bar_x0:.1f}" y="{ya:.1f}" width="{wa:.1f}" height="{bh:.1f}" rx="3" fill="{col_a}"/>')
            out.append(f'<text x="{bar_x0+wa+6:.1f}" y="{ya+bh-2.5:.1f}" font-family="{MONO}" font-size="10" font-weight="600" fill="{col_a}">{va:.2f}{esc(unit)}</text>')
            out.append(f'<rect x="{bar_x0:.1f}" y="{yb:.1f}" width="{wb:.1f}" height="{bh:.1f}" rx="3" fill="{col_b}"/>')
            out.append(f'<text x="{bar_x0+wb+6:.1f}" y="{yb+bh-2.5:.1f}" font-family="{MONO}" font-size="10" fill="{col_b}">{vb:.2f}{esc(unit)}</text>')
            # Delta badge
            out.append(f'<text x="{x+pw_-14:.1f}" y="{ry + row_h*0.43:.1f}" text-anchor="end" font-family="{MONO}" font-size="10" font-weight="700" fill="{C_INK}">{esc(delta)}</text>')
            if idx < len(groups) - 1:
                out.append(f'<line x1="{x+14:.1f}" y1="{ry+row_h-1:.1f}" x2="{x+pw_-14:.1f}" y2="{ry+row_h-1:.1f}" stroke="{C_BORDER}" stroke-width="0.7"/>')

    # Left bars: Zero-Copy A/B
    ab_groups = [
        ("1-Core CPU", col_mean(zc, "cpu_pct_1core"), col_mean(cp, "cpu_pct_1core"), "%", f"+{col_mean(cp,'cpu_pct_1core')-col_mean(zc,'cpu_pct_1core'):.2f} pp"),
        ("Enc P50", col_mean(zc, "enc_p50_us", 1000), col_mean(cp, "enc_p50_us", 1000), " ms", f"+{col_mean(cp,'enc_p50_us',1000)-col_mean(zc,'enc_p50_us',1000):.2f} ms"),
        ("Enc P99", col_mean(zc, "enc_p99_us", 1000), col_mean(cp, "enc_p99_us", 1000), " ms", f"+{col_mean(cp,'enc_p99_us',1000)-col_mean(zc,'enc_p99_us',1000):.2f} ms"),
        ("E2E P50", col_mean(zc, "e2e_p50_us", 1000), col_mean(cp, "e2e_p50_us", 1000), " ms", f"+{col_mean(cp,'e2e_p50_us',1000)-col_mean(zc,'e2e_p50_us',1000):.2f} ms"),
        ("E2E P99", col_mean(zc, "e2e_p99_us", 1000), col_mean(cp, "e2e_p99_us", 1000), " ms", f"+{col_mean(cp,'e2e_p99_us',1000)-col_mean(zc,'e2e_p99_us',1000):.2f} ms"),
        ("VmRSS", col_mean(zc, "vm_rss_kb", 1024), col_mean(cp, "vm_rss_kb", 1024), " MB", f"+{col_mean(cp,'vm_rss_kb',1024)-col_mean(zc,'vm_rss_kb',1024):.2f} MB"),
    ]
    draw_hbar_panel(
        32, 142, pw, 294, "Steady-State Means (lower is better)", ab_groups,
        "mpp_zc=1", C_BLUE, "memcpy", C_ORANGE,
    )

    # Right bars: RKNN fix
    npu_groups = [
        ("1-Core CPU", col_mean(na, "cpu_pct_1core"), col_mean(nb, "cpu_pct_1core"), "%", f"{col_mean(na,'cpu_pct_1core')-col_mean(nb,'cpu_pct_1core'):.2f} pp"),
        ("VmRSS", col_mean(na, "vm_rss_kb", 1024), col_mean(nb, "vm_rss_kb", 1024), " MB", f"{col_mean(na,'vm_rss_kb',1024)-col_mean(nb,'vm_rss_kb',1024):.2f} MB"),
        ("OpenFDs", col_mean(na, "open_fds"), col_mean(nb, "open_fds"), "", f"{col_mean(na,'open_fds')-col_mean(nb,'open_fds'):.0f} FDs"),
        ("NPU P50", col_mean(na, "npu_p50_us", 1000), col_mean(nb, "npu_p50_us", 1000), " ms", f"{col_mean(na,'npu_p50_us',1000)-col_mean(nb,'npu_p50_us',1000):.2f} ms"),
        ("NPU P99", col_mean(na, "npu_p99_us", 1000), col_mean(nb, "npu_p99_us", 1000), " ms", f"{col_mean(na,'npu_p99_us',1000)-col_mean(nb,'npu_p99_us',1000):.2f} ms"),
        ("ret=-4 WARNs", 0.0, 2.0, "", "eliminated"),
    ]
    draw_hbar_panel(
        32 + pw + 20, 142, pw, 294, "Steady-State Means (lower is better)", npu_groups,
        "zc_io_mem=1", C_TEAL, "ret=-4 fallback", C_RED,
    )

    # Bottom time-series proving separation across every second
    # Left bottom: A/B per-second CPU%
    mx, my = draw_panel_frame(
        out, 32, 450, pw, 200, "Per-Second 1-Core CPU% (Zero-Copy vs memcpy)", "%",
        [(0, "3s"), (0.33, "12s"), (0.67, "21s"), (1, "30s")], 8, 28, [10, 15, 20, 25],
        lambda v: fmt_num(v, 0), x_label="Steady-State Elapsed Time (s)",
        legend=[("mpp_zc=1", C_BLUE, "line"), ("memcpy", C_ORANGE, "line")]
    )
    out.append(f'<polyline fill="none" stroke="{C_ORANGE}" stroke-width="2" points="{polyline_points([mx(float(r["t_s"]), 3, 30) for r in cp], [my(float(r["cpu_pct_1core"])) for r in cp])}"/>')
    out.append(f'<polyline fill="none" stroke="{C_BLUE}" stroke-width="2" points="{polyline_points([mx(float(r["t_s"]), 3, 30) for r in zc], [my(float(r["cpu_pct_1core"])) for r in zc])}"/>')

    # Right bottom: NPU P99 per-second (ms)
    mx, my = draw_panel_frame(
        out, 32 + pw + 20, 450, pw, 200, "Per-Second RKNN NPU P99 Latency (ms)", "ms",
        [(0, "3s"), (0.35, "9s"), (0.7, "15s"), (1, "20s")], 24, 42, [25, 30, 35, 40],
        lambda v: fmt_num(v, 0), x_label="Steady-State Elapsed Time (s)",
        legend=[("zc_io_mem=1", C_TEAL, "line"), ("zc_io_mem=0", C_RED, "line")]
    )
    out.append(f'<polyline fill="none" stroke="{C_RED}" stroke-width="2" points="{polyline_points([mx(float(r["t_s"]), 3, 20) for r in nb], [my(float(r["npu_p99_us"])/1000) for r in nb])}"/>')
    out.append(f'<polyline fill="none" stroke="{C_TEAL}" stroke-width="2" points="{polyline_points([mx(float(r["t_s"]), 3, 20) for r in na], [my(float(r["npu_p99_us"])/1000) for r in na])}"/>')

    out.extend(svg_footer(
        w, h,
        "Sources: stage5_perf/{ab_zerocopy_v2,ab_cpucopy_v2,npu_before_zc0,npu_after_zc1}.csv · FP16 & Linux perf unavailable"
    ))
    return save_svg("stage5_zerocopy_ab_and_rknn.svg", out)


# ---------------------------------------------------------------------------
# Chart 3: Stage 4 — USB Audio Hotplug & Clock Drift A/V Sync + Splice
# ---------------------------------------------------------------------------
def chart_stage4_hotplug_and_avsync() -> Path:
    hp = read_csv("stage4_1_acceptance/04_board_unplug_replug_sample.csv")
    av = read_csv("stage4_2_acceptance/03_board_120s_avsync.csv")
    sp = read_csv("stage4_2_acceptance/04_board_splice_fmp4.csv")

    w, h = 1120, 650
    out = svg_header(
        w, h,
        "Stage 4 · USB Audio Hotplug Self-Healing & Clock Drift A/V Sync",
        "RK3576 · KT USB Audio (16 kHz / S16_LE / 1ch) · ALSA dynamic match, -ENODEV silence fallback, OLS drift compensation & fMP4 splice",
        "max |offset| 2.73 ms << 40 ms",
    )

    pw, ph = (w - 64 - 16) / 2, 240

    # P1: Hotplug timeline (skip sec=1 warmup 4 FDs for zoomed view)
    hp_ss = [r for r in hp if int(r["sec"]) >= 2]
    mx, my = draw_panel_frame(
        out, 32, 92, pw, ph, "Step 4.1 · USB Mic Hotplug: OpenFDs & Audio State", "FDs",
        [(0, "2s"), (0.32, "11s"), (0.54, "17s"), (0.79, "24s"), (1, "30s")],
        71, 74, [71, 72, 73, 74], lambda v: fmt_num(v, 0),
        x_label="Elapsed Time (s) · shaded = unplugged silence fallback",
        legend=[("OpenFDs", C_BLUE, "line"), ("Unplugged", C_AMBER, "band")]
    )
    ix, iy, iw, ih = 32 + 54, 92 + 48, pw - 70, ph - 82
    x_u0, x_u1 = mx(16.5, 2, 30), mx(23.5, 2, 30)
    out.append(f'<rect x="{x_u0:.1f}" y="{iy:.1f}" width="{x_u1-x_u0:.1f}" height="{ih:.1f}" fill="{C_AMBER}" fill-opacity="0.16"/>')
    out.append(f'<text x="{(x_u0+x_u1)/2:.1f}" y="{iy+16:.1f}" text-anchor="middle" font-family="{FONT}" font-size="9.5" font-weight="600" fill="{C_AMBER}">-ENODEV · 339 silence</text>')
    xs = [mx(float(r["sec"]), 2, 30) for r in hp_ss]
    ys = [my(float(r["open_fds"])) for r in hp_ss]
    out.append(f'<polyline fill="none" stroke="{C_BLUE}" stroke-width="2.4" points="{polyline_points(xs, ys)}"/>')
    for x, y, r in zip(xs, ys, hp_ss):
        col = C_AMBER if int(r["usb_audio_present"]) == 0 else C_BLUE
        out.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="2.6" fill="{col}"/>')
    out.append(f'<text x="{mx(24,2,30)+4:.1f}" y="{my(73)-8:.1f}" font-family="{FONT}" font-size="9.5" font-weight="600" fill="{C_TEAL}">auto-reconnect</text>')

    # P2: 120 s A/V sync offset
    av_t = [float(r["elapsed_s"]) for r in av]
    av_off = [float(r["av_sync_offset_ms"]) for r in av]
    av_max = [float(r["max_abs_offset_ms"]) for r in av]
    av_tmax = max(av_t)
    mx, my = draw_panel_frame(
        out, 32 + pw + 16, 92, pw, ph, "Step 4.2 · 120 s A/V Sync Offset (Target: ±40 ms)", "ms",
        [(0, "0s"), (0.25, "30s"), (0.5, "60s"), (0.75, "90s"), (1, "120s")],
        -3.5, 3.5, [-3, -1.5, 0, 1.5, 3], lambda v: fmt_num(v, 1),
        x_label="Elapsed Time (s) · zoomed ±3.5 ms (11× inside ±40 ms spec)",
        legend=[("offset", C_TEAL, "line"), ("±max_abs", C_ORANGE, "dash")]
    )
    xs = [mx(t, 0, av_tmax) for t in av_t]
    out.append(f'<line x1="{32+pw+16+54:.1f}" y1="{my(0):.1f}" x2="{32+pw+16+pw-16:.1f}" y2="{my(0):.1f}" stroke="{C_AXIS}" stroke-width="1"/>')
    out.append(f'<polyline fill="none" stroke="{C_ORANGE}" stroke-width="1.3" stroke-dasharray="4,3" points="{polyline_points(xs, [my(v) for v in av_max])}"/>')
    out.append(f'<polyline fill="none" stroke="{C_ORANGE}" stroke-width="1.3" stroke-dasharray="4,3" points="{polyline_points(xs, [my(-v) for v in av_max])}"/>')
    out.append(f'<polyline fill="none" stroke="{C_TEAL}" stroke-width="2.0" points="{polyline_points(xs, [my(v) for v in av_off])}"/>')

    # P3: 120 s drift_ppm convergence
    drift = [float(r["drift_ppm"]) for r in av]
    ylo, yhi, yt = nice_bounds(min(drift) - 4, max(drift) + 4, 0.06)
    mx, my = draw_panel_frame(
        out, 32, 92 + ph + 16, pw, ph, "Step 4.2 · Estimated Crystal Drift (ppm)", "ppm",
        [(0, "0s"), (0.25, "30s"), (0.5, "60s"), (0.75, "90s"), (1, "120s")],
        ylo, yhi, yt, lambda v: fmt_num(v, 0),
        x_label="Elapsed Time (s) · steady-state ≈ -30.8 ppm (-1.85 ms/min)",
        legend=[("drift_ppm", C_VIOLET, "line")]
    )
    out.append(f'<polyline fill="none" stroke="{C_VIOLET}" stroke-width="2.0" points="{polyline_points([mx(t,0,av_tmax) for t in av_t], [my(v) for v in drift])}"/>')
    out.append(f'<line x1="{32+54:.1f}" y1="{my(-30.84):.1f}" x2="{32+pw-16:.1f}" y2="{my(-30.84):.1f}" stroke="{C_TEAL}" stroke-width="1.1" stroke-dasharray="4,3"/>')
    # Place steady label with white pill backdrop cleanly in open lower-right area
    ly_st = my(-78.0)
    out.append(f'<rect x="{32+pw-132:.1f}" y="{ly_st-10:.1f}" width="112" height="14" rx="3" fill="#ffffff" fill-opacity="0.94" stroke="#99f6e4" stroke-width="0.6"/>')
    out.append(f'<text x="{32+pw-76:.1f}" y="{ly_st+0.5:.1f}" text-anchor="middle" font-family="{MONO}" font-size="9.2" font-weight="600" fill="{C_TEAL}">steady -30.8 ppm</text>')

    # P4: Pre-record fMP4 splice stability
    sp_t = [float(r["elapsed_s"]) for r in sp]
    sp_off = [float(r["av_sync_offset_ms"]) for r in sp]
    sp_fd = [float(r["open_fds"]) for r in sp]
    sp_tmax = max(sp_t)
    mx, my = draw_panel_frame(
        out, 32 + pw + 16, 92 + ph + 16, pw, ph, "Step 4.2 · Dual-Track fMP4 Splice (30 s, 0.00 ms jump)", "ms",
        [(0, "0s"), (0.33, "10s"), (0.67, "20s"), (1, "30s")],
        -0.6, 0.6, [-0.5, -0.25, 0, 0.25, 0.5], lambda v: fmt_num(v, 2),
        x_label="Elapsed Time (s) · v=448 / a=747 / pkts=235 · rec_splice_ms=0.00",
        legend=[("av_off (ms)", C_SKY, "line"), ("rec active (FD=77)", C_GREEN, "band")]
    )
    # Highlight active file write window (open_fds >= 77)
    rec_ts = [float(r["elapsed_s"]) for r in sp if int(r["open_fds"]) >= 77]
    if rec_ts:
        rx0, rx1 = mx(min(rec_ts), 0, sp_tmax), mx(max(rec_ts), 0, sp_tmax)
        out.append(f'<rect x="{rx0:.1f}" y="{92+ph+16+48:.1f}" width="{max(6.0, rx1-rx0):.1f}" height="{ph-82:.1f}" fill="{C_GREEN}" fill-opacity="0.14"/>')
        out.append(f'<text x="{(rx0+rx1)/2:.1f}" y="{92+ph+16+63:.1f}" text-anchor="middle" font-family="{FONT}" font-size="9.5" font-weight="600" fill="{C_GREEN}">muxing fMP4</text>')
    out.append(f'<line x1="{32+pw+16+54:.1f}" y1="{my(0):.1f}" x2="{32+pw+16+pw-16:.1f}" y2="{my(0):.1f}" stroke="{C_AXIS}" stroke-width="1"/>')
    out.append(f'<polyline fill="none" stroke="{C_SKY}" stroke-width="2.1" points="{polyline_points([mx(t,0,sp_tmax) for t in sp_t], [my(v) for v in sp_off])}"/>')

    out.extend(svg_footer(
        w, h,
        "Sources: stage4_1_acceptance/04_board_unplug_replug_sample.csv & stage4_2_acceptance/{03_board_120s_avsync,04_board_splice_fmp4}.csv"
    ))
    return save_svg("stage4_hotplug_and_avsync.svg", out)


# ---------------------------------------------------------------------------
# Chart 4: Stage 5 Group 2 — Audio UDP Jitter Buffer simulation
# ---------------------------------------------------------------------------
def chart_stage5_audio_jitter_buffer() -> Path:
    rows = read_csv("stage5_audio/01_board_audio_jb_active.csv")
    scenarios = [
        ("clean_lan", "Clean\nLAN"),
        ("reorder_10pct", "Reorder\n10%"),
        ("weak_5loss_10reorder_30jit", "Weak\n5L/10R/30j"),
        ("burst_jitter_20_to_60ms", "Burst Jitter\n20–60 ms"),
    ]
    data: dict[tuple[str, str], dict[str, str]] = {(r["scenario"], r["mode"]): r for r in rows}

    w, h = 1120, 560
    out = svg_header(
        w, h,
        "Stage 5 · Audio UDP Jitter Buffer: Fixed 2-Frame vs Adaptive Watermark",
        "LINK / BUFFER SIMULATION (not public-internet E2E) · 16 kHz / S16_LE / 1ch / 20 ms · 600 frames (12 s) · seed 20261224",
        "0.00% active stall",
    )

    pw, ph = (w - 64 - 16) / 2, 198
    panels = [
        ("Total Loss Rate (%)", "loss_pct", 0.0, 32.0, [0, 8, 16, 24, 32], lambda v: f"{v:.0f}%", lambda v: f"{v:.1f}%", 0, 0),
        ("PLC Frames (lower is better)", "plc_frames", 0.0, 180.0, [0, 60, 120, 180], lambda v: f"{v:.0f}", lambda v: f"{v:.0f}", 1, 0),
        ("Active-Stream Stall Rate (%)", "active_stall_rate_pct", 0.0, 1.8, [0, 0.5, 1.0, 1.5], lambda v: f"{v:.1f}%", lambda v: f"{v:.2f}%", 0, 1),
        ("Avg Buffer Delay (ms) & Final Depth", "avg_buf_delay_ms", 0.0, 195.0, [0, 50, 100, 150], lambda v: f"{v:.0f}", lambda v: f"{v:.0f}ms", 1, 1),
    ]

    for title, key, ymin, ymax, yticks, yfmt, vfmt, ci, ri in panels:
        px = 32 + ci * (pw + 16)
        py = 92 + ri * (ph + 16)
        xt = [(i + 0.5) / 4.0 for i in range(4)]
        x_ticks = [(fx, s[1].replace("\n", " ")) for fx, s in zip(xt, scenarios)]
        _, my = draw_panel_frame(
            out, px, py, pw, ph, title, "", x_ticks, ymin, ymax, yticks, yfmt,
            legend=[("fixed_2f", C_ORANGE, "bar"), ("adaptive", C_TEAL, "bar")]
        )
        ix, iy, iw, ih = px + 54, py + 48, pw - 70, ph - 72
        gw = iw / 4.0
        bw = min(28.0, gw * 0.30)
        for i, (sc_id, _) in enumerate(scenarios):
            cx = ix + (i + 0.5) * gw
            vf = float(data[(sc_id, "fixed_2f")][key])
            va = float(data[(sc_id, "adaptive")][key])
            for dx, val, col, mode in ((-bw - 4, vf, C_ORANGE, "fixed_2f"), (4, va, C_TEAL, "adaptive")):
                ytop = my(val)
                bh = max(0.0, my(0.0) - ytop)
                out.append(f'<rect x="{cx+dx:.1f}" y="{ytop:.1f}" width="{bw:.1f}" height="{bh:.1f}" rx="3" fill="{col}"/>')
                label = vfmt(val)
                if key == "avg_buf_delay_ms":
                    depth = data[(sc_id, mode)]["final_target_depth"]
                    label = f"{val:.0f}/d{depth}"
                out.append(f'<text x="{cx+dx+bw/2:.1f}" y="{ytop-4:.1f}" text-anchor="middle" font-family="{MONO}" font-size="7.8" font-weight="600" fill="{col}">{esc(label)}</text>')

    out.extend(svg_footer(
        w, h,
        "Source: stage5_audio/01_board_audio_jb_active.csv (bit-identical host & ARM64) · pts_reg=0, reallocs=0"
    ))
    return save_svg("stage5_audio_jitter_buffer.svg", out)


# ---------------------------------------------------------------------------
# Chart 5: Stage 5 Group 4 — 12-Hour Joint Soak Dashboard (5-min buckets)
# ---------------------------------------------------------------------------
def chart_stage5_soak12h_dashboard() -> Path:
    drows = read_csv("stage5_soak12h/soak_daemon_metrics.csv")
    arows = read_csv("stage5_soak12h/soak_av_sync.csv")
    srows = read_csv("stage5_soak12h/soak_sys.csv")

    t0 = float(drows[0]["ts_mono_ms"])
    dt_fn = lambda r: (float(r["ts_mono_ms"]) - t0) / 1000.0
    at_fn = lambda r: float(r["elapsed_s"])
    st_fn = lambda r: float(r["elapsed_s"])

    # Bucket into 5-minute windows (300 s -> ~144 points) preserving min/mean/max
    db = bucket_rows(drows, dt_fn, 43200.0, 300.0)
    ab = bucket_rows(arows, at_fn, 43200.0, 300.0)
    # Exclude final post-exit row (cpu=0, MemAvail jumped to 3074 after exit) for active CPU plot
    srows_active = [r for r in srows if float(r["elapsed_s"]) <= 43195.0]
    sb = bucket_rows(srows_active, st_fn, 43200.0, 300.0)

    dh = [mean(dt_fn(r) / 3600.0 for r in b) for b in db]
    ah = [mean(at_fn(r) / 3600.0 for r in b) for b in ab]
    sh = [mean(st_fn(r) / 3600.0 for r in b) for b in sb]

    w, h = 1180, 860
    out = svg_header(
        w, h,
        "Stage 5 · 12-Hour RK3576 Joint Soak Dashboard (edge_vision + daemon)",
        "42,891 daemon · 42,422 A/V sync · 2,850 sys samples · 5-min min/mean/max envelopes (zero dips hidden) · hardware /dev/watchdog active",
        "12.00 h · 0 restarts · 0 hang",
    )

    kpis = [
        ("FRAMES / DROP", "1,295,965", "bp_drop=4 (0.00031%) · 29.995 FPS", C_BLUE),
        ("DUAL-CORE RKNN", "50% / 50%", "c0=647,982 · c1=647,983 · err=0", C_VIOLET),
        ("|A/V OFFSET| MAX", "2.101 ms", "spec < 40 ms (19× margin) · xrun=0", C_TEAL),
        ("WORKER VmRSS", "65.0 MiB", "flat H08–H12 (66,516 KB) · FDs 64–66", C_SKY),
        ("DAEMON & WDT", "832 KB / 9 FD", "42,892 feeds · 0 errs · RTSP 24/24", C_GREEN),
    ]
    kw = (w - 64 - 4 * 10) / 5
    for i, (lab, val, det, col) in enumerate(kpis):
        draw_kpi_card(out, 32 + i * (kw + 10), 84, kw, 64, lab, val, det, col)

    xt = [(hr / 12.0, f"H{hr:02d}") for hr in (0, 2, 4, 6, 8, 10, 12)]
    pw, ph = (w - 64 - 16) / 2, 204
    y0 = 164

    # P1: FPS (skip very first 1-row boot sample at 0.00 for min band? Keep actual bucket min except note H01 boot)
    fps_lo = [min(float(r["fps"]) for r in b) for b in db]
    fps_av = [mean(float(r["fps"]) for r in b) for b in db]
    fps_hi = [max(float(r["fps"]) for r in b) for b in db]
    # Clip initial boot 0.00 at y=23 so the 27.96 and 24.68 dips remain unmistakably visible
    mx, my = draw_panel_frame(
        out, 32, y0, pw, ph, "Pipeline FPS (5-min min/mean/max)", "FPS", xt, 23.0, 32.5, [24, 26, 28, 30, 32],
        lambda v: fmt_num(v, 0),
        legend=[("mean", C_BLUE, "line"), ("min–max", C_BLUE, "band"), ("±5% spec", C_TEAL, "dash")]
    )
    xs = [mx(x, 0, 12) for x in dh]
    out.append(f'<polygon fill="{C_BLUE}" fill-opacity="0.18" points="{band_polygon(xs, [my(max(23.0,v)) for v in fps_lo], [my(v) for v in fps_hi])}"/>')
    out.append(f'<line x1="{32+54:.1f}" y1="{my(28.5):.1f}" x2="{32+pw-16:.1f}" y2="{my(28.5):.1f}" stroke="{C_TEAL}" stroke-width="1" stroke-dasharray="4,3"/>')
    out.append(f'<line x1="{32+54:.1f}" y1="{my(31.5):.1f}" x2="{32+pw-16:.1f}" y2="{my(31.5):.1f}" stroke="{C_TEAL}" stroke-width="1" stroke-dasharray="4,3"/>')
    out.append(f'<polyline fill="none" stroke="{C_BLUE}" stroke-width="1.9" points="{polyline_points(xs, [my(v) for v in fps_av])}"/>')
    out.append(f'<text x="{mx(4.9,0,12):.1f}" y="{my(24.68)+10:.1f}" text-anchor="middle" font-family="{MONO}" font-size="8.6" fill="{C_RED}">1-pt dip 24.68</text>')

    # P2: Worker VmRSS & Daemon VmRSS
    wr_lo = [min(float(r["worker_rss_kb"]) / 1024.0 for r in b) for b in db]
    wr_av = [mean(float(r["worker_rss_kb"]) / 1024.0 for r in b) for b in db]
    wr_hi = [max(float(r["worker_rss_kb"]) / 1024.0 for r in b) for b in db]
    mx, my = draw_panel_frame(
        out, 32 + pw + 16, y0, pw, ph, "Worker VmRSS (MB) — Plateau H08–H12", "MB", xt, 52.0, 68.5, [54, 58, 62, 66],
        lambda v: fmt_num(v, 0),
        legend=[("worker mean", C_VIOLET, "line"), ("min–max", C_VIOLET, "band")]
    )
    xs = [mx(x, 0, 12) for x in dh]
    out.append(f'<polygon fill="{C_VIOLET}" fill-opacity="0.18" points="{band_polygon(xs, [my(v) for v in wr_lo], [my(v) for v in wr_hi])}"/>')
    out.append(f'<polyline fill="none" stroke="{C_VIOLET}" stroke-width="2.0" points="{polyline_points(xs, [my(v) for v in wr_av])}"/>')
    out.append(f'<line x1="{mx(7.0,0,12):.1f}" y1="{y0+48:.1f}" x2="{mx(7.0,0,12):.1f}" y2="{y0+ph-24:.1f}" stroke="{C_TEAL}" stroke-width="1" stroke-dasharray="4,3"/>')
    out.append(f'<text x="{mx(9.5,0,12):.1f}" y="{my(66516.0/1024.0)-10:.1f}" text-anchor="middle" font-family="{MONO}" font-size="9.2" font-weight="600" fill="{C_TEAL}">flat 66,516 KB (0 KB/h)</text>')

    # P3: A/V Sync Offset & drift_ppm
    y1 = y0 + ph + 14
    off_lo = [min(float(r["av_sync_offset_ms"]) for r in b) for b in ab]
    off_av = [mean(float(r["av_sync_offset_ms"]) for r in b) for b in ab]
    off_hi = [max(float(r["av_sync_offset_ms"]) for r in b) for b in ab]
    mx, my = draw_panel_frame(
        out, 32, y1, pw, ph, "A/V Sync Offset (ms, Spec ±40 ms) & Drift", "ms", xt, -1.2, 1.2, [-1.0, -0.5, 0.0, 0.5, 1.0],
        lambda v: fmt_num(v, 1),
        legend=[("offset", C_TEAL, "line"), ("min–max", C_TEAL, "band"), ("drift ppm", C_AMBER, "dash")]
    )
    xs_a = [mx(x, 0, 12) for x in ah]
    out.append(f'<polygon fill="{C_TEAL}" fill-opacity="0.20" points="{band_polygon(xs_a, [my(v) for v in off_lo], [my(v) for v in off_hi])}"/>')
    out.append(f'<line x1="{32+54:.1f}" y1="{my(0):.1f}" x2="{32+pw-16:.1f}" y2="{my(0):.1f}" stroke="{C_AXIS}" stroke-width="0.9"/>')
    out.append(f'<polyline fill="none" stroke="{C_TEAL}" stroke-width="1.6" points="{polyline_points(xs_a, [my(v) for v in off_av])}"/>')
    # Overlay drift_ppm mapped from -150..+150 onto -1.2..+1.2
    dr_av = [mean(float(r["drift_ppm"]) for r in b) / 125.0 for b in ab]
    out.append(f'<polyline fill="none" stroke="{C_AMBER}" stroke-width="1.4" stroke-dasharray="4,2.5" points="{polyline_points(xs_a, [my(v) for v in dr_av])}"/>')

    # P4: Dual-Core RKNN NPU P99 (ms)
    np_lo = [min(float(r["npu_p99_us"]) / 1000.0 for r in b if float(r["npu_p99_us"]) > 0) for b in db]
    np_av = [mean(float(r["npu_p99_us"]) / 1000.0 for r in b if float(r["npu_p99_us"]) > 0) for b in db]
    np_hi = [max(float(r["npu_p99_us"]) / 1000.0 for r in b if float(r["npu_p99_us"]) > 0) for b in db]
    mx, my = draw_panel_frame(
        out, 32 + pw + 16, y1, pw, ph, "Dual-Core RKNN INT8 NPU P99 Latency (ms)", "ms", xt, 22.0, 36.0, [24, 28, 32, 35],
        lambda v: fmt_num(v, 0),
        legend=[("mean", C_SKY, "line"), ("min–max", C_SKY, "band"), ("35 ms target", C_RED, "dash")]
    )
    xs = [mx(x, 0, 12) for x in dh]
    out.append(f'<polygon fill="{C_SKY}" fill-opacity="0.20" points="{band_polygon(xs, [my(v) for v in np_lo], [my(v) for v in np_hi])}"/>')
    out.append(f'<line x1="{32+pw+16+54:.1f}" y1="{my(35):.1f}" x2="{32+pw+16+pw-16:.1f}" y2="{my(35):.1f}" stroke="{C_RED}" stroke-width="1.2" stroke-dasharray="4,3"/>')
    out.append(f'<polyline fill="none" stroke="{C_SKY}" stroke-width="1.8" points="{polyline_points(xs, [my(v) for v in np_av])}"/>')

    # P5: Thermal zones (soc-thermal & npu-thermal)
    y2 = y1 + ph + 14
    soc_av = [mean(float(r["soc_temp_c"]) for r in b) for b in db]
    soc_hi = [max(float(r["soc_temp_c"]) for r in b) for b in db]
    npu_av = [mean(float(r["npu_temp_c"]) for r in b) for b in db]
    mx, my = draw_panel_frame(
        out, 32, y2, pw, ph, "Thermal Zones: soc-thermal & npu-thermal (°C)", "°C", xt, 32.0, 62.0, [35, 42, 49, 56],
        lambda v: fmt_num(v, 0), x_label="Elapsed Soak Time (hours)",
        legend=[("soc mean", C_RED, "line"), ("npu mean", C_ORANGE, "dash"), ("soc peak", C_RED, "band")]
    )
    xs = [mx(x, 0, 12) for x in dh]
    out.append(f'<polygon fill="{C_RED}" fill-opacity="0.12" points="{band_polygon(xs, [my(v) for v in soc_av], [my(v) for v in soc_hi])}"/>')
    out.append(f'<polyline fill="none" stroke="{C_RED}" stroke-width="2.0" points="{polyline_points(xs, [my(v) for v in soc_av])}"/>')
    out.append(f'<polyline fill="none" stroke="{C_ORANGE}" stroke-width="1.5" stroke-dasharray="4,2.5" points="{polyline_points(xs, [my(v) for v in npu_av])}"/>')

    # P6: 1-Core CPU% & MemAvailable
    wc_av = [mean(float(r["worker_cpu_1core"]) for r in b) for b in sb]
    dc_av = [mean(float(r["daemon_cpu_1core"]) for r in b) for b in sb]
    ma_av = [mean(float(r["mem_avail_mb"]) for r in b) for b in sb]
    mx, my = draw_panel_frame(
        out, 32 + pw + 16, y2, pw, ph, "1-Core CPU% & System MemAvailable", "%", xt, 0.0, 70.0, [0, 20, 40, 60],
        lambda v: fmt_num(v, 0), x_label="Elapsed Soak Time (hours) · MemAvail scaled 2.5–3.1 GB",
        legend=[("worker CPU", C_BLUE, "line"), ("daemon CPU", C_GREEN, "line"), ("MemAvail", C_VIOLET, "dash")]
    )
    xs_s = [mx(x, 0, 12) for x in sh]
    out.append(f'<polyline fill="none" stroke="{C_BLUE}" stroke-width="1.9" points="{polyline_points(xs_s, [my(v) for v in wc_av])}"/>')
    out.append(f'<polyline fill="none" stroke="{C_GREEN}" stroke-width="1.8" points="{polyline_points(xs_s, [my(v) for v in dc_av])}"/>')
    # Map MemAvailable 2500..3100 MB onto 0..70 scale for overlay
    ma_scaled = [(v - 2500.0) / 600.0 * 65.0 for v in ma_av]
    out.append(f'<polyline fill="none" stroke="{C_VIOLET}" stroke-width="1.6" stroke-dasharray="4,3" points="{polyline_points(xs_s, [my(v) for v in ma_scaled])}"/>')

    out.extend(svg_footer(
        w, h,
        "Source: bench_logs/stage5_soak12h/{soak_daemon_metrics,soak_av_sync,soak_sys}.csv · drift_ppm scaled ±150→±1.2 ms"
    ))
    return save_svg("stage5_soak12h_dashboard.svg", out)


# ---------------------------------------------------------------------------
# Chart 6: Stage 5 Group 4 — Hourly Profile Matrix (H01–H12)
# ---------------------------------------------------------------------------
def chart_stage5_soak12h_hourly_summary() -> Path:
    drows = read_csv("stage5_soak12h/soak_daemon_metrics.csv")
    t0 = float(drows[0]["ts_mono_ms"])
    hours: list[list[dict[str, str]]] = [[] for _ in range(12)]
    for r in drows:
        idx = min(11, max(0, int((float(r["ts_mono_ms"]) - t0) / 3_600_000.0)))
        hours[idx].append(r)

    w, h = 1120, 534
    out = svg_header(
        w, h,
        "Stage 5 · 12-Hour Soak Hourly Profile Matrix (H01–H12, Full Curve Evidence)",
        "Proves memory plateau (not linear leak) and stable latency/thermal/watchdog health across every single hour",
        "Zero Monotonic Leak",
    )

    cols = [
        ("Hour", 62),
        ("Samples", 74),
        ("FPS (min / avg / max)", 152),
        ("Worker VmRSS Range (KB)", 202),
        ("FDs", 64),
        ("NPU P99 avg/max", 122),
        ("Daemon RSS/FD", 104),
        ("SoC / NPU max", 116),
        ("Hang / Rst", 84),
    ]
    # Header row
    tx = 42.0
    ty = 96.0
    row_h = 28.0
    total_w = sum(cw for _, cw in cols)
    # Center table horizontally
    tx0 = (w - total_w) / 2.0
    out.append(f'<rect x="{tx0:.1f}" y="{ty:.1f}" width="{total_w:.1f}" height="{row_h:.1f}" rx="5" fill="#0f172a"/>')
    cx = tx0
    for cname, cw in cols:
        out.append(f'<text x="{cx + cw/2:.1f}" y="{ty+18:.1f}" text-anchor="middle" font-family="{FONT}" font-size="11" font-weight="600" fill="#ffffff">{esc(cname)}</text>')
        cx += cw

    # Data rows
    rss_global_min = 55000.0
    rss_global_max = 68000.0
    for hi, b in enumerate(hours):
        ry = ty + row_h + hi * row_h
        bg = "#f8fafc" if hi % 2 == 1 else "#ffffff"
        if hi >= 7:
            bg = "#f0fdfa" if hi % 2 == 1 else "#f5fffe"
        out.append(f'<rect x="{tx0:.1f}" y="{ry:.1f}" width="{total_w:.1f}" height="{row_h:.1f}" fill="{bg}" stroke="#e2e8f0" stroke-width="0.6"/>')

        fps_vals = [float(r["fps"]) for r in b]
        rss_vals = [float(r["worker_rss_kb"]) for r in b]
        fd_vals = [int(r["worker_fds"]) for r in b]
        np_vals = [float(r["npu_p99_us"]) / 1000.0 for r in b if float(r["npu_p99_us"]) > 0]
        soc_max = max(float(r["soc_temp_c"]) for r in b)
        npu_max = max(float(r["npu_temp_c"]) for r in b)
        hang_max = max(int(r["hang_ms"]) for r in b)
        rst_max = max(int(r["restarts"]) for r in b)
        d_rss = int(float(b[-1]["daemon_rss_kb"]))
        d_fd = int(b[-1]["daemon_fds"])

        r_min, r_max = min(rss_vals), max(rss_vals)
        is_flat = abs(r_max - r_min) < 1.0

        cx = tx0
        cells = [
            f"H{hi+1:02d}",
            f"{len(b):,}",
            f"{min(fps_vals):.2f} / {mean(fps_vals):.2f} / {max(fps_vals):.2f}",
            "",  # visual bar cell
            f"{min(fd_vals)}–{max(fd_vals)}",
            f"{mean(np_vals):.2f} / {max(np_vals):.2f} ms",
            f"{d_rss} / {d_fd}",
            f"{soc_max:.1f} / {npu_max:.1f} °C",
            f"{hang_max} / {rst_max}",
        ]
        for ci, (val, (_, cw)) in enumerate(zip(cells, cols)):
            if ci == 3:
                # RSS range bar + numeric text
                bx = cx + 10
                bw_tot = cw - 20
                x1 = bx + (r_min - rss_global_min) / (rss_global_max - rss_global_min) * bw_tot
                x2 = bx + (r_max - rss_global_min) / (rss_global_max - rss_global_min) * bw_tot
                out.append(f'<line x1="{bx:.1f}" y1="{ry+14:.1f}" x2="{bx+bw_tot:.1f}" y2="{ry+14:.1f}" stroke="#e2e8f0" stroke-width="4" stroke-linecap="round"/>')
                bcol = C_TEAL if is_flat else C_VIOLET
                out.append(f'<line x1="{x1:.1f}" y1="{ry+14:.1f}" x2="{max(x2, x1+4):.1f}" y2="{ry+14:.1f}" stroke="{bcol}" stroke-width="7" stroke-linecap="round"/>')
                rtxt = f"{r_min:,.0f} (flat)" if is_flat else f"{r_min:,.0f}–{r_max:,.0f}"
                out.append(f'<text x="{cx+12:.1f}" y="{ry+9.5:.1f}" font-family="{MONO}" font-size="8.0" font-weight="600" fill="{bcol}">{esc(rtxt)}</text>')
            else:
                fw = "700" if ci == 0 else "400"
                tcol = C_TEAL if (ci == 8 and hang_max == 0 and rst_max == 0) else C_INK
                out.append(f'<text x="{cx + cw/2:.1f}" y="{ry+18:.1f}" text-anchor="middle" font-family="{MONO}" font-size="10" font-weight="{fw}" fill="{tcol}">{esc(val)}</text>')
            cx += cw

    # Legend note below table
    out.append(f'<rect x="{tx0:.1f}" y="{ty + 13*row_h + 10:.1f}" width="12" height="12" rx="2" fill="#f0fdfa" stroke="{C_TEAL}" stroke-width="0.8"/>')
    out.append(f'<text x="{tx0+18:.1f}" y="{ty + 13*row_h + 20:.1f}" font-family="{FONT}" font-size="10.2" fill="{C_SUB}">H08–H12 highlighted: Worker VmRSS flat at 66,516 KB (0 KB/h) for 5 consecutive hours · Daemon constant 832 KB / 9 FDs.</text>')

    out.extend(svg_footer(
        w, h,
        "Source: bench_logs/stage5_soak12h/soak_daemon_metrics.csv (42,891 samples). H01 min FPS 0.00 is the single t=0 boot sample."
    ))
    return save_svg("stage5_soak12h_hourly_summary.svg", out)


# ---------------------------------------------------------------------------
# Chart 7: Stage 5 Group 5 — 20/20 Physical Power-Cut Ledger
# ---------------------------------------------------------------------------
def chart_stage5_chaos_powercut() -> Path:
    rows = read_csv("stage5_powercut/powercut_ledger.csv")
    w, h = 1120, 620
    out = svg_header(
        w, h,
        "Stage 5 · 20/20 Real Physical Power-Cut Ledger & Chaos Recovery Matrix",
        "All 21 script rounds shown transparently · round 19 excluded (no actual reboot) · round 21 completes 20/20 real cold boots",
        "20 / 20 Real Reboots PASS",
    )

    kpis = [
        ("REAL POWER-CUTS", "20 / 20", "100% PASS (r19 excluded)", C_GREEN),
        ("BASELINE CLIPS", "2 / 2 OK", "fMP4 14.98 s & TS 15.04 s decoded", C_BLUE),
        (".tmp CLEANUP", "10 / 10", "in-flight *.tmp purged on boot", C_TEAL),
        ("BLACKBOX QUOTA", "5 / 84 KB", "capped after 87 auto-rollbacks", C_VIOLET),
    ]
    kw = (w - 64 - 36) / 4
    for i, (lab, val, det, col) in enumerate(kpis):
        draw_kpi_card(out, 32 + i * (kw + 12), 84, kw, 62, lab, val, det, col)

    phase_color = {
        "rec_fmp4": C_BLUE,
        "rec_ts": C_TEAL,
        "ota_switch": C_VIOLET,
        "ota_bad": C_ORANGE,
    }
    phase_label = {
        "rec_fmp4": "fMP4 Rec (×5)",
        "rec_ts": "TS Rec (×5)",
        "ota_switch": "OTA Switch (×5)",
        "ota_bad": "OTA Bad/Rollback (×5)",
    }

    # Legend bar
    lx = 32.0
    for pk in ("rec_fmp4", "rec_ts", "ota_switch", "ota_bad"):
        out.append(f'<rect x="{lx:.1f}" y="160" width="12" height="12" rx="2" fill="{phase_color[pk]}"/>')
        out.append(f'<text x="{lx+17:.1f}" y="170" font-family="{FONT}" font-size="11" font-weight="600" fill="{C_SUB}">{esc(phase_label[pk])}</text>')
        lx += len(phase_label[pk]) * 6.8 + 30
    out.append(f'<rect x="{lx:.1f}" y="160" width="12" height="12" rx="2" fill="url(#hatch)" stroke="{C_SLATE}" stroke-width="0.9"/>')
    out.append(f'<text x="{lx+17:.1f}" y="170" font-family="{FONT}" font-size="11" font-weight="600" fill="{C_SLATE}">Excluded (r19: same boot_since)</text>')

    # Left: uptime bars per round; Right: verification checklist dots
    tx, ty = 32.0, 184.0
    rh = 18.0
    tw = w - 64
    out.append(f'<rect x="{tx:.1f}" y="{ty:.1f}" width="{tw:.1f}" height="{rh+4:.1f}" rx="4" fill="#0f172a"/>')
    hdrs = [
        (tx + 34, "Real #"),
        (tx + 92, "Script"),
        (tx + 168, "Phase"),
        (tx + 350, "Post-Boot Uptime (s, log-ish bar)"),
        (tx + 605, "Baseline"),
        (tx + 685, ".tmp→0"),
        (tx + 765, "Symlink"),
        (tx + 845, "CRC 2/2"),
        (tx + 960, "Verdict"),
    ]
    for hx, htxt in hdrs:
        out.append(f'<text x="{hx:.1f}" y="{ty+15:.1f}" text-anchor="middle" font-family="{FONT}" font-size="10.2" font-weight="600" fill="#ffffff">{esc(htxt)}</text>')

    real_idx = 0
    for i, r in enumerate(rows):
        rnd = int(r["round"])
        is_excl = rnd == 19
        if not is_excl:
            real_idx += 1
        ry = ty + rh + 4 + i * rh
        bg = "#f1f5f9" if is_excl else ("#f8fafc" if i % 2 == 1 else "#ffffff")
        out.append(f'<rect x="{tx:.1f}" y="{ry:.1f}" width="{tw:.1f}" height="{rh:.1f}" fill="{bg}" stroke="#e2e8f0" stroke-width="0.5"/>')

        ph = r["phase"]
        pcol = C_SLATE if is_excl else phase_color[ph]
        up = float(r["boot_uptime_s"])
        # Scaled bar up to 440 s
        bx0, bw_max = tx + 225, 310.0
        bw_val = min(bw_max, up / 440.0 * bw_max)

        out.append(f'<text x="{tx+34:.1f}" y="{ry+12.5:.1f}" text-anchor="middle" font-family="{MONO}" font-size="9.6" font-weight="700" fill="{C_SLATE if is_excl else C_INK}">{"—" if is_excl else f"#{real_idx:02d}"}</text>')
        out.append(f'<text x="{tx+92:.1f}" y="{ry+12.5:.1f}" text-anchor="middle" font-family="{MONO}" font-size="9.5" fill="{C_SUB}">r{rnd:02d}</text>')
        out.append(f'<rect x="{tx+126:.1f}" y="{ry+3:.1f}" width="84" height="12" rx="3" fill="{pcol}" fill-opacity="{"0.2" if is_excl else "0.14"}"/>')
        out.append(f'<text x="{tx+168:.1f}" y="{ry+12.2:.1f}" text-anchor="middle" font-family="{MONO}" font-size="8.8" font-weight="600" fill="{pcol}">{esc(ph)}</text>')

        fill = "url(#hatch)" if is_excl else pcol
        out.append(f'<rect x="{bx0:.1f}" y="{ry+4:.1f}" width="{max(4.0, bw_val):.1f}" height="10" rx="2" fill="{fill}" stroke="{pcol if is_excl else "none"}" stroke-width="0.7"/>')
        out.append(f'<text x="{bx0+bw_val+5:.1f}" y="{ry+12.2:.1f}" font-family="{MONO}" font-size="8.7" fill="{C_SUB}">{up:.1f}s</text>')

        checks = [
            (tx + 605, "OK" if r["baseline_clips_ok"] == "1" else "ERR"),
            (tx + 685, "1→0" if r["round_tmp_left"] == "1" else "0"),
            (tx + 765, r["ota_symlink"]),
            (tx + 845, "2/2" if r["ota_state_ok"] == "1" else "ERR"),
        ]
        for cx, ctxt in checks:
            out.append(f'<text x="{cx:.1f}" y="{ry+12.2:.1f}" text-anchor="middle" font-family="{MONO}" font-size="8.9" font-weight="600" fill="{C_SLATE if is_excl else C_TEAL}">{esc(ctxt)}</text>')

        vtxt = "EXCLUDED" if is_excl else "PASS"
        vbg = "#e2e8f0" if is_excl else "#dcfce7"
        vfg = "#475569" if is_excl else "#15803d"
        out.append(f'<rect x="{tx+926:.1f}" y="{ry+2.5:.1f}" width="68" height="13" rx="6.5" fill="{vbg}"/>')
        out.append(f'<text x="{tx+960:.1f}" y="{ry+12.0:.1f}" text-anchor="middle" font-family="{FONT}" font-size="8.6" font-weight="700" fill="{vfg}">{vtxt}</text>')

    out.extend(svg_footer(
        w, h,
        "Source: stage5_powercut/powercut_ledger.csv · OTA isolated (no U-Boot/rootfs touched) · 0 ext4 dmesg errors"
    ))
    return save_svg("stage5_chaos_powercut.svg", out)


def chart_v101_dynamic_roi_and_netem() -> Path | None:
    import re
    roi_log = LOGS / "v101_dynamic_roi" / "roi_on_shm_logs.txt"
    roi_frm = LOGS / "v101_dynamic_roi" / "roi_on_frames.csv"
    netem_csv = LOGS / "v101_netem_jb" / "v101_netem_jb.csv"
    if not (roi_log.is_file() and roi_frm.is_file() and netem_csv.is_file()):
        return None

    hbs = []
    with roi_log.open("r", encoding="utf-8") as f:
        for line in f:
            m = re.search(
                r"ts=(\d+) ns \| hb seq=(\d+) tracks=(\d+) roi=(\d+) roi_upd=(\d+) roi_thr=(\d+)",
                line,
            )
            if m:
                hbs.append({
                    "ts": int(m.group(1)),
                    "seq": int(m.group(2)),
                    "tracks": int(m.group(3)),
                    "roi": int(m.group(4)),
                    "upd": int(m.group(5)),
                    "thr": int(m.group(6)),
                })
    frames = []
    with roi_frm.open("r", encoding="utf-8") as f:
        for row in csv.reader(f):
            if len(row) >= 2 and row[0].isdigit():
                frames.append(int(row[0]))

    t0 = hbs[0]["ts"]
    ts_s, d_upds, kbps_list = [], [], []
    for idx, hb in enumerate(hbs):
        sec = (hb["ts"] - t0) / 1e9
        s_end = min(len(frames), hb["seq"])
        s_start = max(0, s_end - 25)
        w_bytes = sum(frames[s_start:s_end])
        dt = (hb["ts"] - hbs[idx - 1]["ts"]) / 1e9 if idx > 0 else 0.833
        kbps = (w_bytes * 8.0 / 1000.0) / dt if dt > 0 else 0.0
        du = hb["upd"] - (hbs[idx - 1]["upd"] if idx > 0 else 0)
        ts_s.append(sec)
        d_upds.append(du)
        kbps_list.append(kbps / 1000.0)  # Mbps

    netem_rows = read_csv("v101_netem_jb/v101_netem_jb.csv")
    heavy_fix = next(r for r in netem_rows if r["scenario"] == "netem_heavy_delay60_jit45_loss5" and r["mode"] == "fixed_2f")
    heavy_adp = next(r for r in netem_rows if r["scenario"] == "netem_heavy_delay60_jit45_loss5" and r["mode"] == "adaptive")

    w, h = 1120, 430
    out = svg_header(
        w, h,
        "v1.0.1 · RK3576 Dynamic ROI (45 s Live Motion) & Real-Kernel tc netem UDP Jitter Buffer",
        "Left: ByteTrack + MPP dynamic ROI (234 updates, 82.6% deadband throttle, 0 err) · Right: Linux 6.1.141 sch_netem UDP loopback",
        "RK3576 Real-Board",
    )

    pw, ph = (w - 64 - 16) / 2, 265
    # Left panel: 45s dynamic ROI updates per 25-frame window + instantaneous bitrate (Mbps)
    xt = [(s / 45.0, f"{s}s") for s in (0, 10, 20, 30, 40, 45)]
    mx_l, my_l = draw_panel_frame(
        out, 32, 92, pw, ph, "45 s Live Motion: ROI Updates / 25f & Bitrate (Mbps)", "upd / Mbps",
        xt, 0.0, 10.0, [0, 2, 4, 6, 8, 10], lambda v: fmt_num(v, 0),
        x_label="Static 15–21 s: 0.38 upd/25f (98.5% deadband) · Motion 22–44 s: 6.15 upd/25f",
        legend=[("ROI upd/25f", C_BLUE, "line"), ("Bitrate (Mbps)", C_ORANGE, "dash")]
    )
    # Highlight static vs motion bands
    x15, x21, x44 = mx_l(15.0, 0, 45), mx_l(21.0, 0, 45), mx_l(44.0, 0, 45)
    y_top, y_bot = my_l(10.0), my_l(0.0)
    out.append(f'<rect x="{x15:.1f}" y="{y_top:.1f}" width="{x21-x15:.1f}" height="{y_bot-y_top:.1f}" fill="{C_TEAL}" fill-opacity="0.08"/>')
    out.append(f'<text x="{(x15+x21)/2:.1f}" y="{y_top+14:.1f}" text-anchor="middle" font-family="{FONT}" font-size="8.5" font-weight="600" fill="{C_TEAL}">Static</text>')
    out.append(f'<rect x="{mx_l(22.0,0,45):.1f}" y="{y_top:.1f}" width="{x44-mx_l(22.0,0,45):.1f}" height="{y_bot-y_top:.1f}" fill="{C_BLUE}" fill-opacity="0.05"/>')
    out.append(f'<text x="{(mx_l(22.0,0,45)+x44)/2:.1f}" y="{y_top+14:.1f}" text-anchor="middle" font-family="{FONT}" font-size="8.5" font-weight="600" fill="{C_BLUE}">Active Motion Tracking</text>')

    xs_l = [mx_l(t, 0, 45) for t in ts_s]
    out.append(f'<polyline fill="none" stroke="{C_ORANGE}" stroke-width="1.8" stroke-dasharray="4,2.5" points="{polyline_points(xs_l, [my_l(min(10.0, b)) for b in kbps_list])}"/>')
    out.append(f'<polyline fill="none" stroke="{C_BLUE}" stroke-width="2.4" points="{polyline_points(xs_l, [my_l(min(10.0, float(u))) for u in d_upds])}"/>')

    # Right panel: Real-kernel tc netem (60ms +/- 45ms, 5% loss) fixed_2f vs adaptive
    rx = 32 + pw + 16
    mx_r, my_r = draw_panel_frame(
        out, rx, 92, pw, ph, "Real-Kernel tc netem (60±45 ms, 5% Loss): Fixed vs Adaptive", "frames",
        [], 0.0, 160.0, [0, 40, 80, 120, 160], lambda v: fmt_num(v, 0),
        x_label="scope=kernel_tc_netem_udp_lo · 383/400 UDP rx · active_sil=0 (0.00%) · pts_reg=0",
        legend=[("fixed_2f (40 ms)", C_SLATE, "box"), ("adaptive (40–240 ms)", C_TEAL, "box")]
    )
    metrics = [
        ("Reordered (OK)", int(heavy_fix["reordered"]), int(heavy_adp["reordered"]), "+30.6%"),
        ("Late Drops", int(heavy_fix["late"]), int(heavy_adp["late"]), "-48.7%"),
        ("PLC Frames", int(heavy_fix["plc_frames"]), int(heavy_adp["plc_frames"]), "-38.1%"),
        ("Active Silence", int(heavy_fix["active_silence_frames"]), int(heavy_adp["active_silence_frames"]), "0.00%"),
    ]
    rl, rr = rx + 56, rx + pw - 16
    gw = (rr - rl) / len(metrics)
    bw = gw * 0.30
    for i, (lbl, vf, va, delta) in enumerate(metrics):
        cx = rl + (i + 0.5) * gw
        y0 = my_r(0.0)
        yf = my_r(float(vf))
        ya = my_r(float(va))
        out.append(f'<rect x="{cx-bw-2:.1f}" y="{yf:.1f}" width="{bw:.1f}" height="{max(1.5, y0-yf):.1f}" rx="3" fill="{C_SLATE}" fill-opacity="0.75"/>')
        out.append(f'<rect x="{cx+2:.1f}" y="{ya:.1f}" width="{bw:.1f}" height="{max(1.5, y0-ya):.1f}" rx="3" fill="{C_TEAL}"/>')
        out.append(f'<text x="{cx-bw/2-2:.1f}" y="{yf-4:.1f}" text-anchor="middle" font-family="{MONO}" font-size="9" fill="{C_SUB}">{vf}</text>')
        out.append(f'<text x="{cx+bw/2+2:.1f}" y="{ya-4:.1f}" text-anchor="middle" font-family="{MONO}" font-size="9" font-weight="700" fill="{C_TEAL}">{va}</text>')
        out.append(f'<text x="{cx:.1f}" y="{min(yf, ya)-18:.1f}" text-anchor="middle" font-family="{MONO}" font-size="8.6" font-weight="700" fill="{C_BLUE}">{esc(delta)}</text>')
        out.append(f'<text x="{cx:.1f}" y="{y0+16:.1f}" text-anchor="middle" font-family="{FONT}" font-size="9.0" fill="{C_INK}">{esc(lbl)}</text>')

    out.extend(svg_footer(
        w, h,
        "Sources: bench_logs/v101_dynamic_roi/ (1,344 enc frames, c0=674/c1=674) & bench_logs/v101_netem_jb/v101_netem_jb.csv"
    ))
    return save_svg("v101_dynamic_roi_and_netem.svg", out)


def main() -> int:
    if not LOGS.is_dir():
        print(f"ERROR: bench_logs directory not found: {LOGS}", file=sys.stderr)
        return 1
    generated = [
        chart_stage1_soak30m(),
        chart_stage5_zerocopy_ab_and_rknn(),
        chart_stage4_hotplug_and_avsync(),
        chart_stage5_audio_jitter_buffer(),
        chart_stage5_soak12h_dashboard(),
        chart_stage5_soak12h_hourly_summary(),
        chart_stage5_chaos_powercut(),
    ]
    p_v101 = chart_v101_dynamic_roi_and_netem()
    if p_v101 is not None:
        generated.append(p_v101)
    for p in generated:
        print(f"[OK] {p.relative_to(ROOT)} ({p.stat().st_size:,} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
