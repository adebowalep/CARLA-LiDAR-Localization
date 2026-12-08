#!/usr/bin/env python3
"""Plots benchmark output (drives.csv, trace_*.csv) or a cloud_loc run log.

usage: plot_results.py benchmark <results_dir> <output_dir>
       plot_results.py run <localization_log.csv> <output_dir>
"""
import csv
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

METHODS = ("icp", "ndt", "hybrid")
# Colour-blind-safe, distinct line styles so overlapping curves stay readable.
STYLE = {"icp": ("#0072B2", "-"), "ndt": ("#D55E00", "--"), "hybrid": ("#009E73", ":")}


def read(path):
    with open(path, newline="") as handle:
        return list(csv.DictReader(handle))


def save(figure, output, name):
    figure.tight_layout()
    figure.savefig(os.path.join(output, name), dpi=130)
    plt.close(figure)


def line_plot(series, x, y, xlabel, ylabel, title, output, name, limit=None):
    figure, axes = plt.subplots(figsize=(8, 4))
    for label, rows in series.items():
        colour, style = STYLE.get(label, ("#0072B2", "-"))
        axes.plot([float(r[x]) for r in rows], [float(r[y]) for r in rows],
                  color=colour, linestyle=style, label=label, linewidth=1.4)
    if limit is not None:
        axes.axhline(limit, color="black", linewidth=0.8)
        axes.annotate("1.2 m limit", (0.01, limit), xycoords=("axes fraction", "data"),
                      va="bottom", fontsize=8)
    axes.set(xlabel=xlabel, ylabel=ylabel, title=title)
    axes.set_ylim(bottom=0)
    axes.grid(alpha=0.3)
    axes.legend()
    save(figure, output, name)


def benchmark(results, output):
    note = " (synthetic replay, not CARLA)"
    traces = {m: read(os.path.join(results, f"trace_{m}.csv")) for m in METHODS}
    line_plot(traces, "time_s", "error_m", "time (s)", "planar pose error (m)",
              "Error over time, 8 m/s" + note, output, "error_over_time.png")
    line_plot(traces, "distance_m", "error_m", "distance from start (m)",
              "planar pose error (m)", "Error over distance, 8 m/s" + note, output,
              "error_over_distance.png")
    line_plot(traces, "time_s", "latency_ms", "time (s)", "registration latency (ms)",
              "Latency per scan, 8 m/s" + note, output, "latency_over_time.png")

    voxel = [r for r in read(os.path.join(results, "drives.csv")) if r["experiment"] == "voxel"]
    figure, axes = plt.subplots(1, 2, figsize=(10, 4))
    for method in METHODS:
        rows = [r for r in voxel if r["method"] == method]
        colour, style = STYLE[method]
        size = [float(r["setting"]) for r in rows]
        for axis, key in zip(axes, ("mean_latency_ms", "mean_error_m")):
            axis.plot(size, [float(r[key]) for r in rows], color=colour, linestyle=style,
                      marker="o", label=method)
    axes[0].set(xlabel="voxel leaf (m)", ylabel="mean latency (ms)", title="Runtime")
    axes[1].set(xlabel="voxel leaf (m)", ylabel="mean error (m)", title="Accuracy")
    for axis in axes:
        axis.set_yscale("log")
        axis.grid(alpha=0.3, which="both")
        axis.legend()
    figure.suptitle("Effect of scan voxel size" + note)
    save(figure, output, "voxel_size.png")


def run(path, output):
    rows = read(path)
    if not rows:
        sys.exit("log is empty")
    series = {"run": rows}
    line_plot(series, "time_s", "error_m", "sim time (s)", "pose error (m)",
              "Pose error over time", output, "run_error_over_time.png", limit=1.2)
    line_plot(series, "distance_m", "error_m", "distance from start (m)", "pose error (m)",
              "Pose error over distance", output, "run_error_over_distance.png", limit=1.2)
    line_plot(series, "time_s", "latency_ms", "sim time (s)", "latency (ms)",
              "Registration latency", output, "run_latency.png")
    errors = [float(r["error_m"]) for r in rows]
    latency = sorted(float(r["latency_ms"]) for r in rows)
    accepted = sum(r["status"] != "predicted" for r in rows)
    print(f"scans {len(rows)}  accepted {accepted / len(rows):.1%}")
    print(f"error mean {sum(errors) / len(errors):.3f} m  max {max(errors):.3f} m")
    print(f"latency mean {sum(latency) / len(latency):.1f} ms  "
          f"p95 {latency[int(0.95 * (len(latency) - 1))]:.1f} ms")
    print(f"final distance {float(rows[-1]['distance_m']):.1f} m")


if __name__ == "__main__":
    if len(sys.argv) != 4 or sys.argv[1] not in ("benchmark", "run"):
        sys.exit(__doc__)
    os.makedirs(sys.argv[3], exist_ok=True)
    {"benchmark": benchmark, "run": run}[sys.argv[1]](sys.argv[2], sys.argv[3])
