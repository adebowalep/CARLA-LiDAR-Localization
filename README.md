# CARLA LiDAR scan-matching localization

Estimates the pose of a vehicle in CARLA by registering each LiDAR scan to a
point-cloud map (`maps/map.pcd`) with NDT, ICP, or NDT followed by ICP.
Extended from Udacity's scan-matching starter code (see [NOTICE.md](NOTICE.md)).

## Status

| Item | Status |
|---|---|
| Library, tools, tests, replay harness build (Ubuntu 20.04, PCL 1.10) | verified in a container |
| 56 unit, synthetic-registration, failure and integration tests | passed in that container |
| Offline replay benchmark | measured, see [evaluation](docs/evaluation.md) |
| `cloud_loc` built against LibCarla (course VM) | verified |
| 170 m drive at medium speed with pose error ≤ 1.2 m in CARLA | **passed**: 170.3 m, max error 0.437 m |

![CARLA drive passing, with the aligned scan in red over the map](results/carla/passing-run/viewer.png)

## Features

* NDT, ICP and hybrid registration, selectable at run time
* Range cropping and voxel-grid filtering; optional ground and outlier removal
* Constant-velocity motion prediction from sensor timestamps
* Quality gates on every update, with rejection reasons, and a local recovery search
* Thread-safe, newest-scan-only hand-off from the LiDAR callback
* Ground truth used only to set the starting origin and to measure error
* Per-scan CSV log, pass/fail summary, viewer screenshot and plotting script
* Offline benchmark and a replay harness that run without CARLA

## How it works

```mermaid
flowchart LR
  S[LiDAR scans] --> F[Filter] --> R[NDT / ICP / hybrid]
  M[(Point-cloud map)] --> R
  P[Motion prediction] --> R
  R --> G{Quality gates} -->|accepted| E[Pose estimate]
  G -->|rejected| P
  E --> P
```

Details: [architecture](docs/architecture.md), [algorithms](docs/algorithms.md).

## Requirements

* **Simulator client:** the course workspace (Ubuntu 20.04, CARLA 0.9.9.4 source
  build in `/opt/carla-source`, PCL, Eigen, CMake, a GPU-backed display).
* **Tests and benchmark only:** Docker, or Ubuntu 20.04 with `libpcl-dev` and
  `libgtest-dev`. See [setup](docs/setup.md).

## Run it in the workspace lab (CARLA 0.9.9.4)

All commands are run from this project directory.

1. Create the CARLA client libraries:

```bash
bash scripts/make-libcarla-install.sh
```

2. Configure:

```bash
cmake -S . -B build -DLOC_BUILD_TESTS=OFF
```

3. Build (about several minutes; PCL templates are slow to compile):

```bash
cmake --build build --target cloud_loc -- -j2
```

4. In a **second terminal**, start the simulator:

```bash
bash scripts/run_carla.sh
```

   If that fails, use the course's launcher: `su - student`, then
   `/home/workspace/run-carla.sh`.

5. Back in the first terminal:

```bash
bash scripts/run_localization.sh
```

Click the viewer, tap **Up** three times, steer with **Left/Right**, press **a**
for a top-down view, and drive until the distance reads at least 170 m. The log
and a screenshot are saved under `results/local/`. A line starting `PASSED` or
`FAILED` is printed.

To plot a saved run (needs Python with matplotlib), pass its log file:

```bash
python3 scripts/plot_results.py run results/local/run-TIMESTAMP.csv results/local/plots
```

### If the error grows

Try, one at a time:

```bash
bash scripts/run_localization.sh --set method=icp
```

```bash
bash scripts/run_localization.sh --set filter.voxel_size=1.0
```

```bash
bash scripts/run_localization.sh --set scan.min_points=3000
```

Keep the `results/local/` log from each attempt: it records the error, status,
rejection reason and latency of every scan.

## Configuration

All settings are listed in [`config/default.cfg`](config/default.cfg). The same
values are built in, so `./cloud_loc` needs no arguments; load a changed file with
`--config`, or override one value with `--set key=value`.

The main program is `src/main.cpp`, which replaces the starter's `c3-main.cpp`.

| Key | Default | Meaning |
|---|---|---|
| `method` | `ndt` | `icp`, `ndt` or `hybrid` |
| `sensor.yaw_deg`, `sensor.flip_z` | 90, true | CARLA LiDAR axes to vehicle axes |
| `scan.min_points` | 5000 | raw points collected per scan |
| `filter.voxel_size` | 0.5 | scan voxel leaf (m) |
| `filter.remove_ground` | false | drop ground points |
| `gate.min_inlier_ratio` | 0.6 | reject weak alignments |
| `gate.max_translation_correction` | 1.5 | reject jumps from the prediction (m) |
| `motion.enabled` | true | constant-velocity prediction |

## Tests and benchmark without CARLA

Build and test in a container:

```bash
JOBS=1 scripts/docker-build-and-test.sh
```

Reproducing the benchmark is described in [evaluation](docs/evaluation.md#reproduce).

## Results

### CARLA 0.9.9.4, course VM (NDT, default settings)

Medium speed (three Up taps), one drive that stopped itself at the result:

| Distance | Mean error | Max error | Scans | Accepted | Mean / p95 latency |
|---|---|---|---|---|---|
| 170.3 m | 0.128 m | 0.437 m | 2058 | 100 % | 48.2 / 60.3 ms |

![Terminal output of that drive](assets/carla_clean_run_terminal.jpg)

Per-scan logs and plots: [results/carla](results/carla/README.md).

An earlier drive also passed (maximum error 0.55 m at 170 m). Left running, it stayed within 1.2 m up to 185.9 m, then updates began to
be rejected and the error reached 5.6 m; see [limitations](docs/limitations.md).

### Offline replay

**Offline replay on synthetic scans, not CARLA.** 8 m/s, 10 Hz scans, five noise
seeds, laptop CPU inside Docker.

| Method | Mean error (m) | Max error (m) | Mean latency (ms) | Replay drives within limits | Passes rubric in CARLA |
|---|---|---|---|---|---|
| ICP | 0.126 | 0.249 | 349 | 28 / 30 | Yes (one drive, no minimum range) |
| **NDT** (default) | 0.047 | 0.209 | 118 | 28 / 30 | Yes |
| Hybrid | 0.129 | 0.247 | 488 | 28 / 30 | Not measured |

![Error over distance in replay](assets/plots/error_over_distance.png)

The full tables, including the cases that failed, are in
[evaluation](docs/evaluation.md).

![Replay harness viewer, not CARLA](assets/replay_harness_viewer.png)

*The application's viewer driven by the replay harness. This is not a CARLA
screenshot.*

## Challenges

* **Scan hand-off.** The starter shared clouds between threads without a lock and
  could lose or split sweeps.
* **Sensor axes.** Live CARLA points arrive a quarter turn from the map with z
  inverted; every update was rejected until `cloud_loc --diagnose` found this.
* **Frames.** The supplied map was built without the LiDAR mount offset, so
  applying that offset would bias every pose.
* **Trusting registration.** PCL's convergence flag is true even at the iteration
  limit, so independent inlier and motion gates are needed.
* **Latency.** Slow registration widens the gap between scans; in replay this
  broke ICP and hybrid when scan timing followed their own latency.
* **Recovery.** An early version could accept a weaker alignment 1.1 m off; it now
  picks the best-supported candidate before applying the gate.

## Limitations and future work

See [limitations](docs/limitations.md) and the
[acceptance report](docs/acceptance_report.md). The next steps, in order: find out why updates
failed past 186 m; tune voxel size and ground removal on live scans; compensate motion within a
sweep; fuse odometry or IMU; add global relocalisation.

## Layout

| Path | Contents |
|---|---|
| `src/`, `include/` | client application and localization library |
| `tests/` | tests, recorded scan, imitation CARLA API |
| `tools/`, `scripts/` | benchmark, replay LiDAR, build/run/plot scripts |
| `config/`, `maps/` | settings and point-cloud map |
| `docs/`, `results/`, `assets/` | documentation, benchmark data, figures |

## Attribution

Starter code, map and recorded scan come from Udacity's
`nd0013_cd2693_Exercise_Starter_Code`; rpclib headers are MIT licensed. The
supplied archive has no licence file, so check the upstream terms before
publishing. Details in [NOTICE.md](NOTICE.md).

The lab does not keep files between sessions. Download `results/` (or push your
work to your own repository) before the session ends.
