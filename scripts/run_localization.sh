#!/usr/bin/env bash
# Runs cloud_loc from the project root and keeps a timestamped log.
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p results/local
stamp="$(date +%Y%m%d-%H%M%S)"
./build/cloud_loc --config config/default.cfg \
  --log "results/local/run-$stamp.csv" --screenshot "results/local/run-$stamp.png" "$@" |
  tee -i "results/local/run-$stamp.txt"  # -i: Ctrl+C lets the client clean up
