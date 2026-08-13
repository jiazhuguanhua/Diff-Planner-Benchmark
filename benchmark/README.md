# GridMap / pure Octree benchmark

This benchmark evaluates the original rolling `GridMap` against the optional
pure `octomap::OcTree` backend in `plan_env`. Raw benchmark CSVs are written to
`benchmark/results/` and intentionally ignored; the repository keeps only this
summary and the final figures.

## AgriLiRa4D 100 m experiment

Dataset: `AgriLiRa4D/hill/NJHillB01.bag`, first 300 `/rslidar_points` frames
(about 29.9 seconds), paired with the latest preceding
`/aircraft_pose_enu`. LiDAR points are transformed to ENU using the dataset
LiDAR-to-body rotation and aircraft pose.

- local map: 100 x 100 x 20 m
- resolution: 0.2 m
- ray range: 2--50 m
- point cap: 8,000 uniformly sampled points per frame
- queries: 1,000 raw and 1,000 inflated occupancy checks per frame
- repeats: five alternating backend runs pinned to CPU core 2
- statistic: median per run, followed by the median of five run medians

| Metric | GridMap | Pure Octree | Octree / GridMap |
|---|---:|---:|---:|
| Map update | 64.292 ms/frame | 351.844 ms/frame | 5.47x |
| Raw occupancy query | 0.1305 us/query | 0.2870 us/query | 2.20x |
| Inflated occupancy query | 0.0659 us/query | 7.1018 us/query | 107.77x |
| Backend-owned map storage | 507.71 MiB | 66.85 MiB | 0.132x |
| Peak process RSS | 572.79 MiB | 189.55 MiB | 0.331x |

Query compatibility was checked using 1.5 million paired queries per type:
raw occupancy agreed on 99.99933%, and inflated occupancy on 99.96767%.

Final figures are under [`benchmark/figures`](figures):

- `agrilira_100m_overview.png`: single-experiment performance summary
- `agrilira_100m_repeat_stability.png`: five-run stability
- `two_experiments_comparison.png`: comparison with the earlier 11 x 11 x 4 m run
- `agrilira_100m_query_compatibility.png`: occupancy-result agreement

## Reproduce

Build in Release mode:

```bash
catkin_make -DCMAKE_BUILD_TYPE=Release --pkg plan_env
```

Run the original registered-cloud profile:

```bash
src/diff_planner/plan_env/benchmark/run_benchmark.sh \
  /path/to/Diff-Planner /path/to/registered_cloud.bag 5
```

Run the AgriLiRa4D 100 m profile:

```bash
src/diff_planner/plan_env/benchmark/run_agrilira_100m_benchmark.sh \
  /path/to/Diff-Planner /path/to/AgriLiRa4D/hill/NJHillB01.bag 5
```

The Octree runtime backend remains opt-in:

```xml
<param name="grid_map/backend" value="octree" />
```

## Scope

This is a map-kernel benchmark, not a complete planner or flight-success test.
The AgriLiRa4D profile uses one whole-frame pose per cloud and does not perform
per-point motion compensation. The two benchmark campaigns changed dataset,
map volume, frame count, point cap, and ray range together, so cross-campaign
differences cannot be attributed to map size alone.
