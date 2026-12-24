#!/usr/bin/env bash
set -euo pipefail

# Reproducible Step 4.3 audio UDP Jitter Buffer link/buffer simulation benchmark.
# Usage: ./bench/run_audio_jb_bench.sh [build_dir] [csv_out] [frames] [seed]
BUILD_DIR="${1:-build}"
CSV_OUT="${2:-bench_logs/stage4_3_acceptance/audio_jb_sim.csv}"
FRAMES="${3:-600}"
SEED="${4:-20261224}"

mkdir -p "$(dirname "${CSV_OUT}")"
"${BUILD_DIR}/bench_audio_jb" --csv "${CSV_OUT}" --frames "${FRAMES}" --seed "${SEED}"
