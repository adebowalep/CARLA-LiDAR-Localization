#!/usr/bin/env python3
"""Plots benchmark output or cloud_loc run logs, and recomputes run metrics.

usage: plot_results.py benchmark <results_dir> <output_dir>
       plot_results.py run <localization_log.csv> <output_dir>
       plot_results.py summary <log.csv> [<log.csv> ...]   (no matplotlib needed)
       plot_results.py compare <out.png> <label>=<log.csv> [...]

Definitions used by "summary", one log row per processed scan:
  error      planar distance between estimate and ground truth
  distance   straight-line distance of the true position from the start
  within     farthest distance reached before the error first exceeded 1.2 m
  accepted   rows whose status is not "predicted", out of processed scans
             (dropped scans are never processed and are not in the denominator)
  latency    Localizer::update only: filtering, registration, gates, recovery
"""
import csv
import os
import sys


METHODS = ("icp", "ndt", "hybrid")
# Colour-blind-safe, distinct line styles so overlapping curves stay readable.
STYLE = {"icp": ("#0072B2", "-"), "ndt": ("#D55E00", "--"), "hybrid": ("#009E73", ":")}


def read(path):
    with open(path, newline="") as handle:
        return list(csv.DictReader(handle))


def pyplot():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    return plt


def save(figure, output, name):
    figure.tight_layout()
    figure.savefig(os.path.join(output, name), dpi=130)
    pyplot().close(figure)


def line_plot(series, x, y, xlabel, ylabel, title, output, name, limit=None):
    figure, axes = pyplot().subplots(figsize=(8, 4))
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
    figure, axes = pyplot().subplots(1, 2, figsize=(10, 4))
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
    report(metrics(rows))


def metrics(rows, limit=1.2):
    errors = [float(r["error_m"]) for r in rows]
    latency = sorted(float(r["latency_ms"]) for r in rows)
    within = 0.0
    for row in rows:
        if float(row["error_m"]) > limit:
            break
        within = max(within, float(row["distance_m"]))
    return {
        "scans": len(rows),
        "accepted": sum(r["status"] != "predicted" for r in rows),
        "dropped": int(rows[-1]["dropped_scans"]),
        "mean_error": sum(errors) / len(errors),
        "max_error": max(errors),
        "distance": max(float(r["distance_m"]) for r in rows),
        "within": within,
        "mean_latency": sum(latency) / len(latency),
        "p95_latency": latency[int(0.95 * (len(latency) - 1))],
    }


def report(m):
    print(f"scans {m['scans']}  accepted {m['accepted']} ({m['accepted'] / m['scans']:.1%})"
          f"  dropped {m['dropped']}")
    print(f"error mean {m['mean_error']:.3f} m  max {m['max_error']:.3f} m")
    print(f"distance {m['distance']:.1f} m  within 1.2 m up to {m['within']:.1f} m")
    print(f"latency mean {m['mean_latency']:.1f} ms  p95 {m['p95_latency']:.1f} ms")


def summary(paths):
    for path in paths:
        rows = read(path)
        print(f"== {path}")
        if rows:
            report(metrics(rows))
        else:
            print("log is empty")


def compare(output, runs):
    """Error and inlier ratio against distance for several run logs."""
    plt = pyplot()
    figure, axes = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    for item in runs:
        label, path = item.rsplit("=", 1)  # labels may contain "="
        rows = read(path)
        distance = [float(r["distance_m"]) for r in rows]
        for axis, key in zip(axes, ("error_m", "inlier_ratio")):
            axis.plot(distance, [float(r[key]) for r in rows], label=label, linewidth=1)
    axes[0].axhline(1.2, color="grey", linestyle="--", linewidth=1)
    axes[0].set_ylabel("planar error (m)")
    axes[1].axhline(0.6, color="grey", linestyle="--", linewidth=1)
    axes[1].set_ylabel("inlier ratio")
    axes[1].set_xlabel("distance from start (m)")
    axes[1].set_xlim(140, 192)
    axes[0].legend()
    for axis in axes:
        axis.grid(alpha=0.3)
    figure.tight_layout()
    figure.savefig(output, dpi=120)
    plt.close(figure)


if __name__ == "__main__":
    if len(sys.argv) >= 3 and sys.argv[1] == "summary":
        summary(sys.argv[2:])
    elif len(sys.argv) >= 4 and sys.argv[1] == "compare":
        compare(sys.argv[2], sys.argv[3:])
    elif len(sys.argv) == 4 and sys.argv[1] in ("benchmark", "run"):
        os.makedirs(sys.argv[3], exist_ok=True)
        {"benchmark": benchmark, "run": run}[sys.argv[1]](sys.argv[2], sys.argv[3])
    else:
        sys.exit(__doc__)
