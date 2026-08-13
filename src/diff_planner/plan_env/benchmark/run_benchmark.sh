#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
workspace="${1:-$(cd "${script_dir}/../../../.." && pwd)}"
bag="${2:-}"
repeats="${3:-5}"
results="${workspace}/benchmark/results/full"
binary="${workspace}/devel/lib/plan_env/map_backend_benchmark"

if [[ -z "${bag}" || ! -f "${bag}" ]]; then
  echo "usage: $0 [workspace] /path/to/registered_cloud.bag [repeats]" >&2
  exit 2
fi
if [[ ! -x "${binary}" ]]; then
  echo "benchmark binary not found: ${binary}" >&2
  echo "build it with: catkin_make -DCMAKE_BUILD_TYPE=Release --pkg plan_env" >&2
  exit 2
fi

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
