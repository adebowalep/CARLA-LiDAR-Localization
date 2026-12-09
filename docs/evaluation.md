# Evaluation

## What was and was not measured

**CARLA 0.9.9.4 (course VM, NDT, default settings, medium speed):** 170.3 m,
mean error 0.128 m, maximum 0.437 m, 2058 scans all accepted, 20 dropped,
latency mean 48.2 ms and p95 60.3 ms. The rubric passed. This is a single drive
that stopped at the result ([log, screenshot and plots](../results/carla/README.md)).
Further live drives, including the loss of tracking near 185 m and an ICP drive,
are in [results/carla](../results/carla/README.md).

## Definitions

| Term | Meaning |
|---|---|
| Error | Horizontal (x, y) distance between estimated and true position; height and orientation are not scored |
| Distance | Straight-line distance of the true position from the start, not path length |
| Accepted | Processed scans whose update passed the quality gates. Dropped scans are not in the denominator. Accepted does not prove accurate |
| Dropped | Completed scans overwritten before the main loop took them |
| Latency | One `Localizer::update` call: filtering, registration, gates and any recovery. Not sensor or display delay |
| Within limits | Reached 170 m with error never above 1.2 m |

In the client, truth is sampled when a scan is taken from the buffer, not at the
scan's own timestamp.

Everything else below is offline:

* **Synthetic replay.** A scripted, gently weaving 180 m path. Scans are sampled
  from one random half of `map.pcd` and registered against the other half
  (`tools/replay_lidar.h`). No motion distortion, moving objects or unmapped
  surfaces. Live errors were larger than in replay.
* **One recorded CARLA scan** from the course's alignment exercise.
* **Machine:** Intel Core i5-1038NG7 (2.0 GHz), Ubuntu 20.04 / PCL 1.10 in a
  Docker x86-64 container limited to 2.5 GB RAM, Release build. Latency is wall
  clock on a laptop that was not otherwise isolated; compare methods, do not
  treat the milliseconds as predictions for the course VM.
* **Settings:** `config/default.cfg` unless a row says otherwise.

A replay drive stops early once error exceeds 20 m.

## Summary

8 m/s, one scan per 0.1 s, five noise seeds (5 drives and 1190 scans per method).
The error and latency columns cover those 5 drives. The "28 / 30" column covers
every drive of that method in the benchmark (speed, scan gap, voxel size,
ablation and seed experiments), so it has a different denominator.

| Method | Mean error (m) | Max error (m) | Mean latency (ms) | p95 latency, range over seeds (ms) | Accepted | Max distance verified in replay (m) | All replay drives within limits | Passes rubric in CARLA |
|---|---|---|---|---|---|---|---|---|
| ICP | 0.126 | 0.249 | 349 | 598–734 | 100 % of 1190 | 179.7 | 28 / 30 | Yes (one drive) |
| NDT | 0.047 | 0.209 | 118 | 135–174 | 100 % of 1190 | 179.7 | 28 / 30 | Yes |
| Hybrid | 0.129 | 0.247 | 488 | 674–836 | 100 % of 1190 | 179.7 | 28 / 30 | Not measured |

The replay path ends at 180 m, so the verified distance is capped by the test.

![Error over distance](../assets/plots/error_over_distance.png)
![Error over time](../assets/plots/error_over_time.png)
![Latency per scan](../assets/plots/latency_over_time.png)

## Speed

Scan period 0.1 s.

| Method | Speed (m/s) | Scans | Mean error (m) | Max error (m) | Mean latency (ms) | p95 latency (ms) | Accepted | Distance within limit (m) | Within limits |
|---|---|---|---|---|---|---|---|---|---|
| ICP | 4 | 456 | 0.125 | 0.206 | 295 | 594 | 100 % | 179.7 | yes |
| ICP | 8 | 238 | 0.122 | 0.207 | 319 | 603 | 100 % | 179.7 | yes |
| ICP | 16 | 139 | 0.121 | 0.191 | 364 | 711 | 100 % | 179.7 | yes |
| NDT | 4 | 456 | 0.050 | 0.195 | 96 | 117 | 100 % | 179.7 | yes |
| NDT | 8 | 238 | 0.047 | 0.196 | 98 | 125 | 100 % | 179.7 | yes |
| NDT | 16 | 139 | 0.060 | 0.232 | 92 | 114 | 100 % | 179.7 | yes |
| Hybrid | 4 | 456 | 0.131 | 0.255 | 526 | 792 | 100 % | 179.7 | yes |
| Hybrid | 8 | 238 | 0.127 | 0.236 | 466 | 730 | 100 % | 179.7 | yes |
| Hybrid | 16 | 139 | 0.122 | 0.199 | 440 | 830 | 100 % | 179.7 | yes |

## Slow processing

8 m/s. "Latency-coupled" delivers the next scan only after the previous update
has finished (at least 1/60 s), which is closest to how the live loop behaves.

| Method | Scan spacing | Scans | Mean error (m) | Max error (m) | Mean latency (ms) | p95 latency (ms) | Accepted | Distance within limit (m) | Within limits |
|---|---|---|---|---|---|---|---|---|---|
| ICP | 0.25 s | 95 | 0.132 | 0.222 | 458 | 789 | 100 % | 179.3 | yes |
| ICP | 0.50 s | 47 | 0.115 | 0.186 | 520 | 713 | 100 % | 177.3 | yes |
| ICP | latency-coupled | 17 | 4.009 | 23.380 | 545 | 846 | 94 % | 26.7 | **no** |
| NDT | 0.25 s | 95 | 0.079 | 0.232 | 122 | 154 | 100 % | 179.3 | yes |
| NDT | 0.50 s | 47 | 0.198 | 0.411 | 126 | 224 | 100 % | 177.3 | yes |
| NDT | latency-coupled | 232 | 0.049 | 0.210 | 103 | 157 | 100 % | 179.9 | yes |
| Hybrid | 0.25 s | 95 | 0.130 | 0.211 | 527 | 771 | 100 % | 179.3 | yes |
| Hybrid | 0.50 s | 47 | 0.128 | 0.211 | 555 | 810 | 100 % | 177.3 | yes |
| Hybrid | latency-coupled | 18 | 6.079 | 77.287 | 894 | 7624 | 89 % | 27.1 | **no** |

On this machine only NDT stayed within limits when scan spacing followed its own
latency. ICP and hybrid were lost after about 27 m: their p95 latency exceeds the
0.5 s extrapolation cap (`motion.max_extrapolation`). That cap as the cause is an
inference; it was not isolated in a separate experiment.

## Voxel size

8 m/s, scan period 0.1 s.

| Method | Leaf (m) | Points after filtering | Mean error (m) | Max error (m) | Mean latency (ms) | p95 latency (ms) | Accepted | Distance within limit (m) | Within limits |
|---|---|---|---|---|---|---|---|---|---|
| ICP | 0.25 | 9788 | 0.168 | 0.215 | 443 | 845 | 100 % | 179.7 | yes |
| ICP | 0.50 | 6518 | 0.122 | 0.207 | 354 | 673 | 100 % | 179.7 | yes |
| ICP | 1.00 | 2891 | 0.059 | 0.157 | 190 | 315 | 100 % | 179.7 | yes |
| ICP | 1.50 | 1225 | 0.065 | 0.214 | 73 | 124 | 100 % | 179.7 | yes |
| ICP | 2.00 | 1011 | 0.067 | 0.158 | 64 | 102 | 100 % | 179.7 | yes |
| NDT | 0.25 | 9788 | 0.053 | 0.206 | 166 | 209 | 100 % | 179.7 | yes |
| NDT | 0.50 | 6518 | 0.047 | 0.196 | 112 | 133 | 100 % | 179.7 | yes |
| NDT | 1.00 | 2891 | 0.050 | 0.204 | 47 | 58 | 100 % | 179.7 | yes |
| NDT | 1.50 | 1225 | 0.043 | 0.178 | 23 | 34 | 100 % | 179.7 | yes |
| NDT | 2.00 | 1011 | 0.073 | 0.414 | 19 | 29 | 100 % | 179.7 | yes |
| Hybrid | 0.25 | 9788 | 0.172 | 0.240 | 690 | 1059 | 100 % | 179.7 | yes |
| Hybrid | 0.50 | 6518 | 0.127 | 0.236 | 501 | 784 | 100 % | 179.7 | yes |
| Hybrid | 1.00 | 2891 | 0.055 | 0.162 | 214 | 362 | 100 % | 179.7 | yes |
| Hybrid | 1.50 | 1225 | 0.058 | 0.194 | 76 | 131 | 100 % | 179.7 | yes |
| Hybrid | 2.00 | 1011 | 0.068 | 0.167 | 72 | 118 | 100 % | 179.7 | yes |

![Effect of voxel size](../assets/plots/voxel_size.png)

The default stays at 0.5 m. Leaves of 1.0–1.5 m were faster here and often more
accurate, but replay scans are cleaner than live ones; try
`filter.voxel_size=1.0` in CARLA before changing the default.

## Ablations

8 m/s, scan periods 0.1 s and 0.25 s.

| Method | Variant | Period (s) | Scans | Mean error (m) | Max error (m) | Mean latency (ms) | p95 latency (ms) | Accepted | Distance within limit (m) | Within limits |
|---|---|---|---|---|---|---|---|---|---|---|
| ICP | baseline | 0.10 | 238 | 0.122 | 0.207 | 328 | 637 | 100 % | 179.7 | yes |
| ICP | baseline | 0.25 | 95 | 0.132 | 0.222 | 440 | 695 | 100 % | 179.3 | yes |
| ICP | no_prediction | 0.10 | 238 | 0.282 | 0.606 | 635 | 804 | 100 % | 179.7 | yes |
| ICP | no_prediction | 0.25 | 21 | 7.225 | 21.007 | 573 | 768 | 81 % | 6.0 | **no** |
| ICP | local_map_45m | 0.10 | 238 | 0.122 | 0.207 | 323 | 627 | 100 % | 179.7 | yes |
| ICP | local_map_45m | 0.25 | 95 | 0.132 | 0.222 | 427 | 649 | 100 % | 179.3 | yes |
| ICP | map_voxel_0.5 | 0.10 | 238 | 0.122 | 0.420 | 494 | 739 | 100 % | 179.7 | yes |
| ICP | map_voxel_0.5 | 0.25 | 95 | 0.132 | 0.295 | 382 | 605 | 100 % | 179.3 | yes |
| ICP | ground_removed | 0.10 | 238 | 0.042 | 0.131 | 115 | 228 | 100 % | 179.7 | yes |
| ICP | ground_removed | 0.25 | 95 | 0.037 | 0.096 | 136 | 248 | 100 % | 179.3 | yes |
| ICP | outlier_removal | 0.10 | 238 | 0.136 | 0.253 | 319 | 590 | 100 % | 179.7 | yes |
| ICP | outlier_removal | 0.25 | 95 | 0.137 | 0.256 | 417 | 706 | 100 % | 179.3 | yes |
| ICP | max_range_20m | 0.10 | 238 | 0.060 | 0.209 | 226 | 375 | 100 % | 179.7 | yes |
| ICP | max_range_20m | 0.25 | 95 | 0.057 | 0.173 | 241 | 345 | 100 % | 179.3 | yes |
| NDT | baseline | 0.10 | 238 | 0.047 | 0.196 | 101 | 118 | 100 % | 179.7 | yes |
| NDT | baseline | 0.25 | 95 | 0.079 | 0.232 | 108 | 147 | 100 % | 179.3 | yes |
| NDT | no_prediction | 0.10 | 93 | 3.129 | 20.616 | 226 | 393 | 100 % | 43.7 | **no** |
| NDT | no_prediction | 0.25 | 19 | 6.537 | 20.763 | 182 | 488 | 89 % | 6.0 | **no** |
| NDT | local_map_45m | 0.10 | 238 | 0.047 | 0.196 | 117 | 154 | 100 % | 179.7 | yes |
| NDT | local_map_45m | 0.25 | 95 | 0.079 | 0.232 | 127 | 161 | 100 % | 179.3 | yes |
| NDT | map_voxel_0.5 | 0.10 | 238 | 0.055 | 0.207 | 103 | 124 | 100 % | 179.7 | yes |
| NDT | map_voxel_0.5 | 0.25 | 95 | 0.113 | 0.300 | 117 | 166 | 100 % | 179.3 | yes |
| NDT | ground_removed | 0.10 | 238 | 0.043 | 0.164 | 40 | 54 | 100 % | 179.7 | yes |
| NDT | ground_removed | 0.25 | 95 | 0.050 | 0.151 | 40 | 56 | 100 % | 179.3 | yes |
| NDT | outlier_removal | 0.10 | 238 | 0.053 | 0.221 | 123 | 148 | 100 % | 179.7 | yes |
| NDT | outlier_removal | 0.25 | 95 | 0.086 | 0.250 | 129 | 160 | 100 % | 179.3 | yes |
| NDT | max_range_20m | 0.10 | 238 | 0.093 | 0.356 | 66 | 79 | 100 % | 179.7 | yes |
| NDT | max_range_20m | 0.25 | 95 | 0.136 | 0.542 | 68 | 92 | 100 % | 179.3 | yes |
| Hybrid | baseline | 0.10 | 238 | 0.127 | 0.236 | 516 | 807 | 100 % | 179.7 | yes |
| Hybrid | baseline | 0.25 | 95 | 0.130 | 0.211 | 569 | 860 | 100 % | 179.3 | yes |
| Hybrid | no_prediction | 0.10 | 238 | 0.203 | 0.524 | 851 | 1118 | 100 % | 179.7 | yes |
| Hybrid | no_prediction | 0.25 | 19 | 6.202 | 20.559 | 675 | 1150 | 74 % | 6.0 | **no** |
| Hybrid | local_map_45m | 0.10 | 238 | 0.127 | 0.236 | 504 | 770 | 100 % | 179.7 | yes |
| Hybrid | local_map_45m | 0.25 | 95 | 0.130 | 0.211 | 529 | 829 | 100 % | 179.3 | yes |
| Hybrid | map_voxel_0.5 | 0.10 | 238 | 0.119 | 0.387 | 573 | 822 | 100 % | 179.7 | yes |
| Hybrid | map_voxel_0.5 | 0.25 | 95 | 0.128 | 0.289 | 568 | 968 | 100 % | 179.3 | yes |
| Hybrid | ground_removed | 0.10 | 238 | 0.039 | 0.102 | 203 | 347 | 100 % | 179.7 | yes |
| Hybrid | ground_removed | 0.25 | 95 | 0.037 | 0.085 | 188 | 359 | 100 % | 179.3 | yes |
| Hybrid | outlier_removal | 0.10 | 238 | 0.147 | 0.279 | 466 | 699 | 100 % | 179.7 | yes |
| Hybrid | outlier_removal | 0.25 | 95 | 0.152 | 0.258 | 514 | 737 | 100 % | 179.3 | yes |
| Hybrid | max_range_20m | 0.10 | 238 | 0.068 | 0.174 | 331 | 493 | 100 % | 179.7 | yes |
| Hybrid | max_range_20m | 0.25 | 95 | 0.077 | 0.196 | 344 | 512 | 100 % | 179.3 | yes |

* **Motion prediction matters most.** Without it NDT was lost at both periods and
  ICP and hybrid were lost at 0.25 s.
* A 45 m local map left errors unchanged and gave no consistent speed-up.
* Ground removal lowered error and latency for every method **in replay**. It is
  left off because a flat synthetic ground may flatter it and removing ground
  weakens height, roll and pitch constraints. It is the first thing to test live.
* Outlier removal did not help.

## Recorded CARLA scan

One scan, initial guess (2.0, 0, 0). "Error" is the planar distance to the
reference pose published with the course exercise.

| Method | Error (m) | Inlier ratio | Inlier RMSE (m) |
|---|---|---|---|
| ICP | 0.021 | 0.957 | 0.163 |
| NDT | 0.214 | 0.952 | 0.172 |
| Hybrid | 0.120 | 0.957 | 0.168 |

On this single real-sensor scan ICP was closest and NDT furthest, the reverse of
the replay ranking. One scan cannot settle accuracy.

## Sensitivity to the initial guess

Same recorded scan, 8 headings per cell, no gates or recovery. Success means a
final error below 0.3 m.

| Offset (m) | Yaw offset (°) | ICP | NDT | Hybrid |
|---|---|---|---|---|
| 0 | 0 | 8/8 | 8/8 | 8/8 |
| 0 | 10 | 4/8 | 8/8 | 4/8 |
| 0 | 20 | 0/8 | 8/8 | 0/8 |
| 0.5 | 0 | 6/8 | 8/8 | 8/8 |
| 0.5 | 10 | 5/8 | 2/8 | 5/8 |
| 0.5 | 20 | 1/8 | 0/8 | 2/8 |
| 1 | 0 | 5/8 | 8/8 | 8/8 |
| 1 | 10 | 3/8 | 5/8 | 7/8 |
| 1 | 20 | 0/8 | 0/8 | 2/8 |
| 1.5 | 0 | 4/8 | 7/8 | 7/8 |
| 1.5 | 10 | 2/8 | 6/8 | 6/8 |
| 1.5 | 20 | 1/8 | 0/8 | 1/8 |
| 2 | 0 | 3/8 | 6/8 | 6/8 |
| 2 | 10 | 0/8 | 4/8 | 5/8 |
| 2 | 20 | 1/8 | 0/8 | 0/8 |
| 3 | 0 | 1/8 | 4/8 | 4/8 |
| 3 | 10 | 2/8 | 4/8 | 6/8 |
| 3 | 20 | 1/8 | 0/8 | 0/8 |
| 4 | 0 | 1/8 | 3/8 | 3/8 |
| 4 | 10 | 1/8 | 2/8 | 3/8 |
| 4 | 20 | 0/8 | 0/8 | 0/8 |
| **all** |  | **49/168** | **83/168** | **85/168** |

All methods are fragile to large yaw errors, which is why the prediction and
gates sit in front of them.

## Choice of default

NDT. Across replay it had the lowest mean error at the default voxel size, about
a third of ICP's mean latency, and it was the only method that stayed within
limits with latency-coupled timing. Against it: it was less accurate on the one
recorded scan, and it depended completely on motion prediction. If NDT drifts in
CARLA, run with `--set method=icp` and compare logs.

## Reproduce

Inside the container or on Ubuntu 20.04, after building:

```bash
build/loc_benchmark maps/map.pcd tests/data/carla_scan.pcd results/replay config/default.cfg
```

```bash
python3 scripts/plot_results.py benchmark results/replay assets/plots
```

Raw data: [`results/replay/`](../results/replay). For a CARLA run:

```bash
python3 scripts/plot_results.py run results/local/localization_log.csv results/local/plots
```
