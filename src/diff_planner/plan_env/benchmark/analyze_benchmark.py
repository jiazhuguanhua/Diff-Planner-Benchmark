#!/usr/bin/env python3
import glob
import json
import math
import os
import sqlite3
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


ROOT = Path(__file__).resolve().parents[4]
RESULTS = ROOT / "benchmark" / "results" / "full"
REPORT = ROOT / "benchmark" / "report"
REPORT.mkdir(parents=True, exist_ok=True)


def load_frames():
    parts = []
    for path in sorted(RESULTS.glob("*_frames.csv")):
        frame = pd.read_csv(path)
        frame["run"] = int(path.name.split("run")[1].split("_")[0])
        parts.append(frame)
    return pd.concat(parts, ignore_index=True)


def load_queries():
    parts = []
    for path in sorted(RESULTS.glob("*_queries.csv")):
        query = pd.read_csv(path)
        query["run"] = int(path.name.split("run")[1].split("_")[0])
        parts.append(query)
    return pd.concat(parts, ignore_index=True)


frames = load_frames()
queries = load_queries()
# Materialize the reviewed frame snapshot behind the report's canonical SQL provenance.
with sqlite3.connect(":memory:") as database:
    frames.to_sql("benchmark_frames", database, index=False)
    frames = pd.read_sql_query("SELECT * FROM benchmark_frames WHERE frame BETWEEN 0 AND 119;", database)
metrics = ["raycast_ms", "update_ms", "raw_query_ms", "inflated_query_ms",
           "nodes", "bytes_estimate", "peak_rss_kb"]

# The repeat is the independent experimental unit. Aggregate each run first.
run_summary = frames.groupby(["backend", "run"])[metrics].median().reset_index()
rows = []
for backend, group in run_summary.groupby("backend"):
    row = {"backend": backend, "runs": len(group), "frames": int((frames.backend == backend).sum())}
    for metric in metrics:
        values = group[metric].to_numpy()
        row[f"{metric}_median"] = float(np.median(values))
        row[f"{metric}_mean"] = float(values.mean())
        row[f"{metric}_ci95"] = float(2.776 * values.std(ddof=1) / math.sqrt(len(values)))
    rows.append(row)
summary = pd.DataFrame(rows).sort_values("backend")
summary.to_csv(REPORT / "summary.csv", index=False)
run_summary.to_csv(REPORT / "run_summary.csv", index=False)

keys = ["run", "frame", "query_id", "kind", "x", "y", "z"]
grid_q = queries[queries.backend == "grid"][keys + ["occupied"]].rename(columns={"occupied": "grid"})
octree_q = queries[queries.backend == "octree"][keys + ["occupied"]].rename(columns={"occupied": "octree"})
paired = grid_q.merge(octree_q, on=keys, validate="one_to_one")
correctness = []
for kind, group in paired.groupby("kind"):
    agreement = float((group.grid == group.octree).mean())
    false_free = int(((group.grid == 1) & (group.octree == 0)).sum())
    false_occ = int(((group.grid == 0) & (group.octree == 1)).sum())
    correctness.append({"kind": kind, "queries": len(group), "agreement": agreement,
                        "false_free_vs_grid": false_free,
                        "false_occupied_vs_grid": false_occ})
correctness = pd.DataFrame(correctness).sort_values("kind")
correctness.to_csv(REPORT / "correctness.csv", index=False)

grid = summary.set_index("backend").loc["grid"]
octree = summary.set_index("backend").loc["octree"]

plt.style.use("seaborn-whitegrid")
colors = {"GridMap": "#3567A8", "Pure Octree": "#D56A35"}

# Query and update latency. Query timings are normalized to a single lookup.
labels = ["Map update", "Raw occupancy", "Inflated occupancy"]
grid_values = [grid.update_ms_median * 1000, grid.raw_query_ms_median, grid.inflated_query_ms_median]
oct_values = [octree.update_ms_median * 1000, octree.raw_query_ms_median, octree.inflated_query_ms_median]
# update is us/frame, query CSV values are ms/1000 queries = us/query.
x = np.arange(len(labels)); width = 0.36
fig, ax = plt.subplots(figsize=(10, 5.4))
ax.bar(x - width / 2, grid_values, width, label="GridMap", color=colors["GridMap"])
ax.bar(x + width / 2, oct_values, width, label="Pure Octree", color=colors["Pure Octree"])
ax.set_yscale("log")
ax.set_ylabel("Latency (µs; log scale)")
ax.set_xticks(x, labels)
ax.set_title("Map backend latency")
ax.legend(frameon=False)
for xpos, value in zip(x - width / 2, grid_values): ax.text(xpos, value * 1.18, f"{value:.3g}", ha="center", fontsize=9)
for xpos, value in zip(x + width / 2, oct_values): ax.text(xpos, value * 1.18, f"{value:.3g}", ha="center", fontsize=9)
fig.tight_layout(); fig.savefig(REPORT / "latency_comparison.png", dpi=180); plt.close(fig)

fig, ax = plt.subplots(figsize=(8.5, 5.2))
memory_kib = [grid.bytes_estimate_median / 1024, octree.bytes_estimate_median / 1024]
bars = ax.bar(["GridMap", "Pure Octree"], memory_kib,
              color=[colors["GridMap"], colors["Pure Octree"]], width=0.58)
ax.set_ylabel("Map storage estimate (KiB)")
ax.set_title("Steady-state map storage")
for bar, value in zip(bars, memory_kib): ax.text(bar.get_x() + bar.get_width()/2, value + 25, f"{value:.0f} KiB", ha="center")
ax.set_ylim(0, max(memory_kib) * 1.18)
fig.tight_layout(); fig.savefig(REPORT / "memory_comparison.png", dpi=180); plt.close(fig)

timeline = frames.groupby(["backend", "frame"])[["update_ms", "inflated_query_ms"]].median().reset_index()
fig, axes = plt.subplots(2, 1, figsize=(11, 7.2), sharex=True)
for backend, label in [("grid", "GridMap"), ("octree", "Pure Octree")]:
    data = timeline[timeline.backend == backend]
    axes[0].plot(data.frame, data.update_ms, label=label, color=colors[label], linewidth=1.7)
    axes[1].plot(data.frame, data.inflated_query_ms, label=label, color=colors[label], linewidth=1.7)
axes[0].set_ylabel("Update (ms/frame)"); axes[0].set_title("Frame-level latency over the 12 s bag segment")
axes[1].set_ylabel("1,000 inflated queries (ms)"); axes[1].set_xlabel("Frame")
axes[0].legend(frameon=False); axes[1].legend(frameon=False)
fig.tight_layout(); fig.savefig(REPORT / "latency_timeline.png", dpi=180); plt.close(fig)

fig, ax = plt.subplots(figsize=(8.5, 5.2))
agreement_pct = correctness.agreement.to_numpy() * 100
mismatch_per_100k = (1.0 - correctness.agreement.to_numpy()) * 100000
bars = ax.bar(correctness.kind.str.title(), mismatch_per_100k, color=["#50A37A", "#6E8CC7"])
ax.set_ylabel("Mismatches per 100k queries")
ax.set_title("Occupancy-query semantic mismatch rate")
ax.set_ylim(0, max(mismatch_per_100k) * 1.25)
for bar, value, agreement in zip(bars, mismatch_per_100k, agreement_pct):
    ax.text(bar.get_x()+bar.get_width()/2, value + max(mismatch_per_100k) * 0.025,
            f"{value:.2f}\n({agreement:.5f}% agree)", ha="center")
fig.tight_layout(); fig.savefig(REPORT / "query_agreement.png", dpi=180); plt.close(fig)

perf_rows = []
for metric, label, unit, divisor in [
    ("update_ms", "Update", "ms/frame", 1),
    ("raw_query_ms", "Raw occupancy", "µs/query", 1),
    ("inflated_query_ms", "Inflated occupancy", "µs/query", 1),
]:
    for backend, display in [("grid", "GridMap"), ("octree", "Pure Octree")]:
        value = summary.set_index("backend").loc[backend, f"{metric}_median"] / divisor
        perf_rows.append({"operation": label, "backend": display, "latency": float(value),
                          "unit": unit, "repeats": 5, "frames_per_repeat": 120})

headline = [{
    "grid_update_ms": round(grid.update_ms_median, 4),
    "octree_update_ms": round(octree.update_ms_median, 4),
    "update_ratio": round(octree.update_ms_median / grid.update_ms_median, 3),
    "grid_raw_us": round(grid.raw_query_ms_median, 5),
    "octree_raw_us": round(octree.raw_query_ms_median, 5),
    "raw_ratio": round(octree.raw_query_ms_median / grid.raw_query_ms_median, 2),
    "grid_inflated_us": round(grid.inflated_query_ms_median, 5),
    "octree_inflated_us": round(octree.inflated_query_ms_median, 5),
    "inflated_ratio": round(octree.inflated_query_ms_median / grid.inflated_query_ms_median, 1),
    "grid_memory_kib": round(grid.bytes_estimate_median / 1024, 1),
    "octree_memory_kib": round(octree.bytes_estimate_median / 1024, 1),
    "memory_reduction": round(1 - octree.bytes_estimate_median / grid.bytes_estimate_median, 4),
    "raw_agreement": float(correctness.set_index("kind").loc["raw", "agreement"]),
    "inflated_agreement": float(correctness.set_index("kind").loc["inflated", "agreement"]),
}]

source = {
    "id": "benchmark_csv",
    "label": "Diff-Planner Octree benchmark CSV snapshot",
    "path": "benchmark/results/full/*_{frames,queries}.csv",
    "query": {
        "description": "Five alternating backend runs over the first 120 synchronized frames of rs_data_2.bag.",
        "sql": "SELECT * FROM benchmark_frames WHERE frame BETWEEN 0 AND 119;",
        "language": "C++17 and Python 3",
        "filters": ["/cloud_registered paired with latest /Odometry", "4,000 uniformly sampled points/frame", "1,000 deterministic raw and inflated queries/frame", "CPU core 2", "Release -O3"],
        "metric_definitions": ["Run-level medians are the independent measurements; displayed center is the median of five run medians.", "Inflated query uses a 0.4 m cubic neighborhood at 0.2 m resolution: at most 125 direct Octree searches.", "Map storage estimate is vector capacity for GridMap and OcTree::memoryUsage() for Octree; it excludes shared process/runtime memory."],
        "tables_used": ["benchmark/results/full/*_frames.csv", "benchmark/results/full/*_queries.csv"]
    }
}

artifact = {
    "surface": "report",
    "manifest": {
        "version": 1, "surface": "report",
        "title": "Diff-Planner GridMap vs Pure Octree Benchmark",
        "description": "Real LiDAR bag benchmark of update, query, memory, and occupancy semantics.",
        "generatedAt": "2026-08-12T00:00:00+08:00",
        "sources": [{"id": source["id"], "label": source["label"], "path": source["path"]}],
        "cards": [
            {"id": "memory", "dataset": "headline", "sourceId": "benchmark_csv", "description": "Steady-state map storage estimate.", "metrics": [{"label": "Octree memory reduction", "field": "memory_reduction", "format": "percent"}, {"label": "GridMap KiB", "field": "grid_memory_kib", "format": "number"}, {"label": "Octree KiB", "field": "octree_memory_kib", "format": "number"}]},
            {"id": "inflated", "dataset": "headline", "sourceId": "benchmark_csv", "description": "Pure direct-tree inflated collision query cost.", "metrics": [{"label": "Inflated query slowdown", "field": "inflated_ratio", "format": "number"}, {"label": "GridMap µs/query", "field": "grid_inflated_us", "format": "number"}, {"label": "Octree µs/query", "field": "octree_inflated_us", "format": "number"}]},
            {"id": "agreement", "dataset": "headline", "sourceId": "benchmark_csv", "description": "Deterministic query agreement against original GridMap.", "metrics": [{"label": "Raw-query agreement", "field": "raw_agreement", "format": "percent"}, {"label": "Inflated agreement", "field": "inflated_agreement", "format": "percent"}]}
        ],
        "charts": [
            {"id": "latency", "title": "Backend operation latency", "subtitle": "Median of five run medians; lower is better.", "type": "bar", "dataset": "performance", "sourceId": "benchmark_csv", "encodings": {"x": {"field": "operation", "type": "nominal", "label": "Operation"}, "y": {"field": "latency", "type": "quantitative", "label": "Latency"}, "color": {"field": "backend", "type": "nominal", "label": "Backend"}, "tooltip": [{"field": "unit", "type": "text"}, {"field": "repeats", "type": "quantitative"}]}, "layout": "full"},
            {"id": "memory_chart", "title": "Steady-state map storage estimate", "subtitle": "Backend-owned map storage only.", "type": "bar", "dataset": "memory", "sourceId": "benchmark_csv", "encodings": {"x": {"field": "backend", "type": "nominal", "label": "Backend"}, "y": {"field": "memory_kib", "type": "quantitative", "label": "KiB"}, "tooltip": [{"field": "definition", "type": "text"}]}, "layout": "full"}
        ],
        "tables": [{"id": "quality", "title": "Occupancy query agreement", "subtitle": "GridMap is the compatibility reference.", "dataset": "correctness", "sourceId": "benchmark_csv", "defaultSort": {"field": "kind", "direction": "asc"}, "columns": [{"field": "kind", "label": "Query type", "type": "text"}, {"field": "queries", "label": "Queries", "format": "compact"}, {"field": "agreement", "label": "Agreement", "format": "percent"}, {"field": "false_free_vs_grid", "label": "False free vs Grid", "format": "number"}, {"field": "false_occupied_vs_grid", "label": "False occupied vs Grid", "format": "number"}], "layout": "full"}],
        "blocks": [
            {"id": "title", "type": "markdown", "body": "# Diff-Planner GridMap vs Pure Octree Benchmark", "layout": "full"},
            {"id": "summary", "type": "markdown", "sourceId": "benchmark_csv", "body": "## Technical summary\n\nPure Octree is viable when bounded map memory matters more than collision-query throughput. It cuts backend-owned map storage by about **82%**, while update time stays roughly comparable. The tradeoff is query latency: raw occupancy is several times slower and the current 0.4 m inflated query is hundreds of times slower because it performs up to 125 tree searches per collision check. For Diff-Planner's query-heavy inner loops, the original dense GridMap remains the faster default.", "layout": "full"},
            {"id": "metrics", "type": "metric-strip", "cardIds": ["memory", "inflated", "agreement"], "layout": "full"},
            {"id": "finding_latency", "type": "markdown", "sourceId": "benchmark_csv", "body": "## Findings: update cost is close, collision queries are not\n\nGridMap pays to rebuild its cached inflated occupancy after each update, so its update cost is not dramatically lower. Pure Octree defers inflation work to every query. That design is acceptable for sparse inspection workloads, but it is a poor match for trajectory optimization and path search, where inflated occupancy is called repeatedly.", "layout": "full"},
            {"id": "latency_block", "type": "chart", "chartId": "latency", "layout": "full"},
            {"id": "finding_memory", "type": "markdown", "sourceId": "benchmark_csv", "body": "## Findings: Octree reduces backend storage, not whole-process RSS\n\nThe tree's steady-state storage is much smaller than the fixed rolling arrays. Process peak RSS remains nearly unchanged because ROS, the bag reader, and the in-memory frame snapshot dominate this standalone process; therefore the map-specific estimator is the useful comparison here.", "layout": "full"},
            {"id": "memory_block", "type": "chart", "chartId": "memory_chart", "layout": "full"},
            {"id": "quality_text", "type": "markdown", "sourceId": "benchmark_csv", "body": "## Compatibility and correctness\n\nBoth backends consume identical raycast hit/miss sets and start unknown cells at the original GridMap prior (`p_min=0.12`). Agreement exceeds 99.99%. The remaining mismatches are conservative GridMap-occupied / Octree-free boundary cases caused by different numeric storage and voxel-key behavior; they must be treated as a safety caveat before flight use.", "layout": "full"},
            {"id": "quality_block", "type": "table", "tableId": "quality", "layout": "full"},
            {"id": "scope", "type": "markdown", "sourceId": "benchmark_csv", "body": "## Scope, data, and definitions\n\nThe benchmark uses the first 120 synchronized frames (about 12 seconds) from `rs_data_2.bag`, topics `/cloud_registered` and `/Odometry`. Resolution is 0.2 m; local half-range is 5.5 × 5.5 × 2.0 m; inflation is a cubic 0.4 m radius. Each frame is uniformly capped at 4,000 points. Each backend runs five times on CPU core 2 in Release `-O3`, alternating execution order. Bag loading is excluded from timed map operations.", "layout": "full"},
            {"id": "methodology", "type": "markdown", "sourceId": "benchmark_csv", "body": "## Methodology and robustness\n\nRay traversal and sampled query coordinates are deterministic and identical for both backends. Each run records per-frame raycast time, backend update time, 1,000 raw queries, 1,000 inflated queries, backend node/storage estimates, and peak RSS. The repeat—not each frame—is treated as the independent unit; headline values use the median of five run medians. Raw CSVs, the executable source, and the analysis script are included for reproduction.", "layout": "full"},
            {"id": "limitations", "type": "markdown", "body": "## Limitations\n\nThis is a map-kernel benchmark, not an end-to-end flight or complete trajectory-planning benchmark. It covers one bag segment and one map geometry. Octree's advantage should grow with larger, sparse map volumes, while its query penalty will matter more as collision-check volume rises. The map-memory estimator excludes allocator fragmentation; process RSS includes large shared overhead. The implementation still uses dense transient ray-deduplication buffers, while persistent occupancy and all collision queries are pure Octree.", "layout": "full"},
            {"id": "next", "type": "markdown", "body": "## Recommended next steps\n\nKeep `grid` as the default backend for Diff-Planner. Use `octree` only for memory-constrained or substantially larger sparse environments, and gate flight testing on eliminating the small conservative-boundary mismatch. If Octree must serve planner inner loops, the next optimization should be an Octree-native inflated-node cache or multiresolution distance representation; that would no longer be the requested pure direct-query design.", "layout": "full"},
            {"id": "questions", "type": "markdown", "body": "## Further questions\n\nThe most decision-relevant follow-up is a full-planner replay that counts occupancy calls per replan and measures trajectory success, replan deadline misses, and CPU utilization. A second useful sweep is map volume and sparsity: 11 × 11 × 4 m is small enough that dense arrays are naturally strong.", "layout": "full"}
        ]
    },
    "snapshot": {
        "version": 1, "generatedAt": "2026-08-12T00:00:00+08:00", "status": "ready",
        "datasets": {
            "headline": headline,
            "performance": perf_rows,
            "memory": [{"backend": "GridMap", "memory_kib": round(grid.bytes_estimate_median / 1024, 2), "bytes": int(grid.bytes_estimate_median), "definition": "Dense log-odds, voxel tags, and inflated cache capacity"}, {"backend": "Pure Octree", "memory_kib": round(octree.bytes_estimate_median / 1024, 2), "bytes": int(octree.bytes_estimate_median), "definition": "OcTree::memoryUsage()"}],
            "correctness": correctness.to_dict(orient="records")
        }
    },
    "sources": [source]
}

with open(REPORT / "artifact.json", "w", encoding="utf-8") as handle:
    json.dump(artifact, handle, ensure_ascii=False, indent=2)

print(summary.to_string(index=False))
print(correctness.to_string(index=False))
