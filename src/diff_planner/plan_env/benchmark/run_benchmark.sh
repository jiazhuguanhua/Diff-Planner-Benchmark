#!/usr/bin/env bash
set -euo pipefail

workspace="${1:-/tmp/diffplanner_octree_benchmark_20260812}"
bag="${2:-/home/leaf/intern/rs_data/rs_data_2.bag}"
repeats="${3:-5}"
results="${workspace}/benchmark/results/full"
binary="${workspace}/devel/lib/plan_env/map_backend_benchmark"

mkdir -p "${results}"

for ((run = 1; run <= repeats; ++run)); do
  if ((run % 2 == 1)); then
    backends=(grid octree)
  else
    backends=(octree grid)
  fi
  for backend in "${backends[@]}"; do
    taskset -c 2 "${binary}" \
      --backend "${backend}" \
      --bag "${bag}" \
      --out "${results}/${backend}_run${run}" \
      --frames 120 \
      --max-points 4000 \
      --queries 1000
  done
done
