# Diff-Planner GridMap / pure Octree benchmark

This directory contains the generated benchmark report and compact aggregate
outputs. Raw per-frame and per-query CSV files are written under `results/` and
are intentionally ignored because a five-run benchmark produces about 70 MiB.

## Reproduce

Build the ROS package in Release mode:

```bash
catkin_make -DCMAKE_BUILD_TYPE=Release --pkg plan_env
```

Run five alternating, CPU-pinned repetitions against the registered-cloud bag:

```bash
src/diff_planner/plan_env/benchmark/run_benchmark.sh \
  /path/to/Diff-Planner \
  /path/to/rs_data_2.bag \
  5
```

Generate the aggregate CSVs, PNG figures, and canonical report manifest:

```bash
python3 src/diff_planner/plan_env/benchmark/analyze_benchmark.py
```

The self-contained HTML report is packaged from `report/artifact.json` with the
Data Analytics portable report builder. The benchmark parameters are fixed in
the runner: 120 frames, 4,000 uniformly sampled points per frame, 1,000 raw and
1,000 inflated queries per frame, and CPU core 2.

## Runtime selection

The launch files default to the original backend. Select the experimental tree
with:

```xml
<param name="grid_map/backend" value="octree" />
```

`octree` stores persistent occupancy in `octomap::OcTree` and performs raw and
inflated collision checks directly against the tree. Dense arrays remain only
for transient ray endpoint/traversal de-duplication; there is no dense persistent
occupancy or inflated occupancy cache in this backend.

