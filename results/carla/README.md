# CARLA 0.9.9.4 run data

Recorded on the course lab VM on 8–9 December 2026 (file names and times use the
VM's clock): Ubuntu 20.04, Intel Xeon Platinum 8259CL (4 vCPUs), Tesla T4
([machine.txt](machine.txt)). Client API 0.9.9.4; the simulator reports version
`baf43b07`.

All drives are the same straight road from spawn point 1 without steering, at
medium speed (three Up taps) unless stated. NDT with `config/default.cfg` unless
stated. Each row of a `log.csv` is one processed scan.

| Folder | VM run | Code | What it is |
|---|---|---|---|
| [passing-run](passing-run) | 20261209-001153 | `d09d0a3` | **The graded drive**, stopped at the result |
| [first-pass-then-lost](first-pass-then-lost) | 20261209-000729 | `d09d0a3` | Passed, left running, lost past 185.9 m |
| [beyond-170m/default](beyond-170m/default) | 20261209-005158 | `d09d0a3` | Repeat of the above, same settings |
| [beyond-170m/inlier-ratio-0.4](beyond-170m/inlier-ratio-0.4) | 20261209-005442 | `d09d0a3` | `--set gate.min_inlier_ratio=0.4` |
| [beyond-170m/voxel-1.0](beyond-170m/voxel-1.0) | 20261209-010126 | `d09d0a3` | `--set filter.voxel_size=1.0` |
| [partial-throttle](partial-throttle) | 20261209-004824 | `d09d0a3` | Abandoned: throttle taps did not register, the car moved 5 m |
| [icp-course-build.csv](icp-course-build.csv) | later | before `a6f0516` | ICP (the built-in default at that time), `cmake . && make`, `./cloud_loc --exit-on-result` ([terminal](icp-course-build-terminal.jpg)) |
| [post-hardening-terminal.jpg](post-hardening-terminal.jpg) | later | `05f15a1` | Verification drive after the input-validation and cleanup changes. Screen image only; its CSV was not retrieved |
| [diagnostics](diagnostics) | earlier | various | Before the LiDAR axis fix, the 16-orientation test, a start before the simulator was ready |

## Recompute the numbers

Standard-library Python is enough:

```bash
python3 scripts/plot_results.py summary results/carla/*/log.csv results/carla/beyond-170m/*/log.csv results/carla/icp-course-build.csv
```

| Run | Scans | Accepted | Mean / max error (m) | Within 1.2 m up to | Latency mean / p95 (ms) | Dropped |
|---|---|---|---|---|---|---|
| passing-run | 2058 | 2058 | 0.128 / 0.437 | 170.3 m (end) | 48.2 / 60.3 | 20 |
| first-pass-then-lost | 2237 | 2213 | 0.172 / 5.629 | 185.9 m | 49.8 / 58.5 | 150 |
| beyond-170m/default | 2017 | 1961 | 0.266 / 5.479 | 185.9 m | 56.9 / 61.4 | 324 |
| beyond-170m/inlier-ratio-0.4 | 6255 | 6255 | 0.225 / 0.505 | 190.7 m (end) | 32.2 / 55.8 | 25 |
| beyond-170m/voxel-1.0 | 2520 | 2301 | 0.625 / 5.910 | 185.6 m | 35.2 / 186.8 | 557 |
| partial-throttle | 3052 | 3052 | 0.072 / 0.112 | 5.2 m (end) | 44.6 / 49.2 | 5 |
| icp-course-build | 1279 | 1279 | 0.078 / 0.423 | 170.1 m (end) | 76.7 / 219.5 | 614 |

"Dropped" is the console's count at exit. The CSV column is the count at the last
logged scan and can be slightly lower (17 for the passing run).

Mean error and latency cover the whole log, including time spent standing still
after the drive, so do not compare them between runs of different lengths. Up to
170 m the mean errors of the three beyond-170m runs are 0.128, 0.125 and 0.144 m.
Definitions: [evaluation](../../docs/evaluation.md#definitions).

## Why tracking is lost near 185 m

![Error and inlier ratio against distance for three settings](beyond-170m/comparison.png)

```bash
python3 scripts/plot_results.py compare results/carla/beyond-170m/comparison.png "default (gate 0.6, voxel 0.5)=results/carla/beyond-170m/default/log.csv" "gate.min_inlier_ratio=0.4=results/carla/beyond-170m/inlier-ratio-0.4/log.csv" "filter.voxel_size=1.0=results/carla/beyond-170m/voxel-1.0/log.csv"
```

* The point-cloud map thins out and ends: it stops at x = 205 m, and with a 30 m
  LiDAR range a growing share of each scan has no map to match.
* The inlier ratio falls steadily while error (about 0.3 m) and inlier RMSE
  (about 0.26 m) stay flat.
* The first rejection comes as the ratio crosses the 0.6 gate, at 183.5–184.2 m,
  with the pose still accurate. After that the pose is only predicted and drifts.
* With the gate at 0.4 nothing was rejected and the error stayed below 0.51 m.
  A coarser voxel did not help.

So the loss is the gate rejecting accurate alignments where the map runs out.
This rests on one drive per setting. The default stays 0.6: a lower gate would
also admit weak alignments elsewhere, which has not been tested live. In every
long run the car came to rest 190.7 m from the start (why was not inspected), so
nothing farther has been measured.
