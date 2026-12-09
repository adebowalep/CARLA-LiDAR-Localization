# CARLA LiDAR Localization

**C++ scan-to-map localization in the CARLA simulator, using NDT, ICP or both.**

[![CI](https://github.com/adebowalep/CARLA-LiDAR-Localization/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/adebowalep/CARLA-LiDAR-Localization/actions/workflows/ci.yml)
[![C++14](https://img.shields.io/badge/C%2B%2B-14-00599C?style=flat)](CMakeLists.txt)
[![PCL 1.10](https://img.shields.io/badge/PCL-1.10-2C5F2D?style=flat)](docs/setup.md)
[![Eigen 3](https://img.shields.io/badge/Eigen-3-5C4B8A?style=flat)](docs/architecture.md)
[![CARLA 0.9.9.4](https://img.shields.io/badge/CARLA-0.9.9.4-444444?style=flat)](results/carla/README.md)
[![CMake](https://img.shields.io/badge/build-CMake-064F8C?style=flat)](CMakeLists.txt)
[![Docker](https://img.shields.io/badge/tests-Docker-2496ED?style=flat)](docker)

A vehicle in CARLA estimates its own pose by registering each LiDAR scan to a
point-cloud map. The true pose sets the starting origin and measures the error;
it never corrects the estimate. The project covers the whole loop: threaded
sensor input, filtering, motion prediction, registration, rejection of bad
updates, logging and offline testing.

[![Watch the CARLA drive: aligned scan in red, both vehicle boxes, distance and error](assets/carla_demo_thumbnail.jpg)](https://github.com/adebowalep/CARLA-LiDAR-Localization/releases/download/demo-2026-12-09/carla-ndt-drive.mp4)

*[Watch the drive](https://github.com/adebowalep/CARLA-LiDAR-Localization/releases/download/demo-2026-12-09/carla-ndt-drive.mp4) (MP4, 70 s, 21 MB). A separate run from the table below:
170.2 m, maximum error 0.590 m, code `05f15a1`
([its log](results/carla/demo-run/log.csv)).*

## Measured results

**What has been validated**

| Evidence | Covers |
|---|---|
| Live CARLA | Short drives on one straight road, without steering |
| NDT | Several documented live drives |
| ICP | One documented live drive |
| Hybrid | Offline replay only |
| Synthetic replay, imitation-CARLA harness | Offline checks, not live simulator validation |
| CI | Portable build and tests; not live CARLA performance |

**Live CARLA 0.9.9.4**, NDT, default settings, one straight road without
steering, medium speed. The graded drive, stopped at the 170 m target:

![CARLA viewer after the graded drive: aligned scan in red over the blue map](results/carla/passing-run/viewer.png)


| Distance | Mean / max pose error | Scans processed | Accepted | Mean / p95 update latency |
|---|---|---|---|---|
| 170.3 m | 0.128 / 0.437 m | 2058 (20 dropped) | 2058 | 48.2 / 60.3 ms |

Error is the horizontal distance from ground truth; "accepted" means the update
passed the quality gates, not that it was proven accurate
([definitions](docs/evaluation.md#definitions),
[logs and plots](results/carla/README.md), Tesla T4 lab VM).

**Known failure.** Driven farther, the default settings lose tracking at about
185.9 m (seen in two drives): the inlier-ratio gate rejects updates and the pose
drifts on prediction alone. The experiments indicate that reduced map coverage
causes otherwise accurate registrations to fall below that threshold. With the
gate at 0.4, one drive stayed within 0.51 m to 190.7 m. This is a supported
explanation from a few drives, not an established result
([evidence](results/carla/README.md#why-tracking-is-lost-near-185-m)).

**Offline replay** compares the methods on synthetic scans sampled from the map,
on a laptop CPU in Docker. It is not CARLA.

| Method | Mean / max error (m) | Mean latency (ms) | Driven live in CARLA |
|---|---|---|---|
| **NDT** (default) | 0.047 / 0.209 | 118 | yes, several drives |
| ICP | 0.126 / 0.249 | 349 | one drive, passed (max 0.423 m) |
| Hybrid (NDT then ICP) | 0.129 / 0.247 | 488 | no |

Errors and latency: 8 m/s, 10 Hz, five noise seeds. Across the whole benchmark
(speeds, scan gaps, voxel sizes, ablations) 28 of 30 drives per method stayed
within 1.2 m for 170 m ([all tables, including failures](docs/evaluation.md)).

## What was built

Udacity's starter supplied the simulator set-up, viewer, map and three blank
steps. Added here:

* NDT, ICP and hybrid scan matching using PCL's registration algorithms
* constant-velocity prediction, quality gates with logged rejection reasons, and
  a local recovery search
* a mutex-protected, newest-scan-only hand-off replacing an unsynchronised one
* a diagnostic that found CARLA's LiDAR axes differ from the map's
* per-scan logging, tests, an offline benchmark and a replay harness

Details and provenance: [NOTICE.md](NOTICE.md). This is localization against a
given map, not SLAM.

## How it works

```mermaid
flowchart LR
  S[LiDAR callback] --> B[Scan buffer] --> F[Range crop and voxel filter]
  F --> R[NDT / ICP / hybrid]
  M[(Point-cloud map)] --> R
  P[Motion prediction] -->|initial guess| R
  R --> G{Quality gates}
  G -->|accepted| E[Pose estimate]
  G -->|rejected| X[Use prediction, then recovery search]
  E --> P
  T[Ground truth] -.->|scoring only| L[Viewer and CSV log]
  E --> L
```

More: [architecture](docs/architecture.md), [algorithms](docs/algorithms.md).

## Quick start

Build and test without CARLA (needs Docker):

```bash
JOBS=1 scripts/docker-build-and-test.sh
```

Recompute the live-run figures from the committed logs (Python only):

```bash
python3 scripts/plot_results.py summary results/carla/passing-run/log.csv
```

Run the simulator client on a CARLA 0.9.9.4 machine with a source build in
`/opt/carla-source`; start the simulator first
([full steps](docs/setup.md#c-simulator-client-course-vm-carla-0994)):

```bash
bash scripts/make-libcarla-install.sh
```

```bash
cmake -S . -B build -DLOC_BUILD_TESTS=OFF
```

```bash
cmake --build build --target cloud_loc -- -j2
```

```bash
bash scripts/run_localization.sh
```

Settings are in [`config/default.cfg`](config/default.cfg); override one with
`--set key=value`, for example `--set method=icp`.

## Engineering decisions

| Decision | Reason |
|---|---|
| NDT by default | Lowest replay error and latency; the only method that kept up when scan timing followed its own latency |
| Own acceptance gates | PCL reports convergence even at the iteration limit |
| Process only the newest scan | A backlog would register stale data; drops are counted instead |
| No LiDAR mount offset | The supplied map was built without it; applying it would bias the pose |
| Keep the 0.6 inlier gate | Lowering it avoided the loss near the map's end in one drive, but is untested elsewhere |

## Testing and reproducibility

* Unit, synthetic-registration, failure-case and integration tests run in
  [GitHub Actions](.github/workflows/ci.yml), with format and static-analysis
  checks.
* The replay harness runs the real application and viewer against an imitation
  CARLA API. CI does **not** build against LibCarla or run the simulator.
* Live runs are checked in with their settings and code version, and the
  [benchmark](docs/evaluation.md#reproduce) regenerates from source.

![Replay harness viewer, not CARLA](assets/replay_harness_viewer.png)

*Replay harness, not CARLA.*

## Limitations and future work

One short straight road in a static map; no steering, traffic or motion
compensation; recovery searches only a few metres. Next: a gate that accounts
for missing map coverage, motion compensation, odometry or IMU fusion, and
global relocalisation. See [limitations](docs/limitations.md) and the
[acceptance report](docs/acceptance_report.md).

## Layout

| Path | Contents |
|---|---|
| `src/`, `include/` | client application and localization library |
| `tests/` | tests, recorded scan, imitation CARLA API |
| `tools/`, `scripts/` | benchmark, replay LiDAR, build, run and plot scripts |
| `config/`, `maps/` | settings and point-cloud map |
| `docs/`, `results/`, `assets/` | documentation, run data, figures |

## Attribution

Extends Udacity's `nd0013_cd2693_Exercise_Starter_Code`; the map, recorded scan,
viewer helpers and two scripts come from it. The rpclib headers are MIT
licensed. The supplied archive has no licence file, so this repository declares
none: check the upstream terms before redistributing. See [NOTICE.md](NOTICE.md).
