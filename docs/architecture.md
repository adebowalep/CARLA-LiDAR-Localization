# Architecture

## 1. The starter program

The supplied `c3-main.cpp` is a single translation unit plus `helper.{h,cpp}`.

| Question | Starter behaviour |
|---|---|
| CARLA connection | `cc::Client("localhost", 2000)`, 2 s timeout |
| Vehicle | Blueprint `vehicle[12]` at recommended spawn point 1 |
| LiDAR | `sensor.lidar.ray_cast`: 32 channels, +15°/−25°, 30 m, 60 Hz, 500 k points/s, mounted at (−0.5, 0, 1.8) m |
| Scan delivery | `Listen` callback appends returns farther than √8 m until more than 5000 points are collected |
| Map | `map.pcd`, 143 949 points, x ∈ [−29, 205] m, loaded once and drawn in blue |
| Initial pose | Estimate starts at the origin; `poseRef` is the true spawn transform |
| Visualiser | `PCLVisualizer`: blue map, red scan, red box (truth), green box (estimate) |
| Controls | Arrow keys adjust throttle and steering; `a` recentres the camera |
| Missing | Three TODOs: voxel filter, ICP/NDT pose estimate, transformed-scan rendering |

`CMakeLists.txt` links a prebuilt LibCarla from `libcarla-install/`, which
`make-libcarla-install.sh` creates as symlinks into `/opt/carla-source`. That
directory is not in the archive, so the client only builds on a machine that has
the CARLA source build (the course VM).

## 2. Problems found around the TODOs

1. **Data race.** The callback thread wrote `pclCloud`, `scanCloud` and the plain
   `bool new_scan` while the main thread read and cleared them.
2. **Lost or mixed points.** `new_scan` was re-armed before processing and
   `pclCloud` cleared after it, so the clear could discard or split a sweep.
3. **Added latency.** While waiting, the loop slept 100 ms per poll.
4. **Truth box erased.** `removeAllShapes()` ran after the red box was drawn.
5. **No cleanup.** The spawned vehicle and sensor stayed in the world on exit.
6. **Dropped key presses.** Only the last queued tap was applied.

## 3. Current design

```mermaid
flowchart LR
  L[CARLA LiDAR callback] -->|partial sweeps| B[ScanBuffer<br/>mutex, newest only]
  B --> P[Preprocessing<br/>finite, range, voxel]
  M[(map.pcd)] --> R
  P --> R[ScanMatcher<br/>ICP / NDT / hybrid]
  V[MotionPredictor] -->|initial guess| R
  R --> G{Quality gates}
  G -->|accepted| V
  G -->|rejected 3+ times| X[Recovery search]
  X --> G
  G --> E[Estimate + status]
  E --> W[PCL viewer]
  E --> T[RubricTracker + CSV log]
  GT[Vehicle ground truth] -.->|evaluation only| T
```

| Component | Files |
|---|---|
| SE(3) helpers | `transforms.{h,cpp}` |
| Preprocessing | `preprocessing.{h,cpp}` |
| Prediction | `motion_predictor.{h,cpp}` |
| Registration | `registration.{h,cpp}` |
| State, gates, recovery | `localizer.{h,cpp}` |
| Thread-safe scan hand-off | `scan_buffer.{h,cpp}` |
| Accuracy bookkeeping | `evaluation.{h,cpp}` |
| Settings | `config.{h,cpp}`, `config/default.cfg` |
| Simulator client | `src/main.cpp` |

The library depends only on PCL and Eigen, so it is tested without CARLA.

## 4. Coordinate frames

`T_a_b` maps coordinates in frame `b` to frame `a`. Rotations are
`Rz(yaw) · Ry(pitch) · Rx(roll)`, matching `transform3D` in `helper.cpp`.

* **Map frame:** CARLA world axes shifted to the spawn position.
* **Registration:** source = filtered scan (sensor frame), target = map. The
  result `T_map_scan` is the estimated pose; the aligned cloud is
  `T_map_scan · scan`.
* **No LiDAR mount offset is applied.** The course mapping code
  (`Exercise-Mapping`) built maps as `T(vehicle pose) · sensor point`, ignoring
  the (−0.5, 0, 1.8) mount. Registering a raw scan against such a map therefore
  yields the *vehicle* pose. Evidence: the recorded scan from the Lesson 6
  alignment exercise registers to its published vehicle pose without any offset
  (test `AlignsRecordedCarlaScanToProjectMap`). Applying the extrinsic would add
  a 0.5 m bias. If the map is ever rebuilt with the extrinsic, both sides must
  change together.
* **LiDAR axes:** CARLA 0.9.9.4 does not report points on the vehicle's axes. The
  client rotates them 90° about z and negates z (`sensor.yaw_deg`,
  `sensor.flip_z`). Measured on a live stationary scan with
  `cloud_loc --diagnose`: 98 % of points matched the map this way, against 8 %
  unconverted and 49 % for the next-best of the 16 combinations. The recorded
  course scan in `tests/data` is already on the map's axes.
* **Handedness:** CARLA's frame is left-handed. Map, converted scans and truth
  use the same axes.

## 5. Ground-truth boundary

`vehicle->GetTransform()` is called in `main.cpp` in two places: once for
`reference` (the map origin) and once per scan for `truth`. `truth` flows to the
red box, the on-screen numbers, `RubricTracker` and the CSV log. The only
absolute pose the `Localizer` receives is `initialize(identity, t0)`. The LiDAR
measurement's sensor transform, which would also leak truth, is never read.

## 6. Timing

* The callback only filters by range and appends under a mutex. It always drops
  returns closer than √8 ≈ 2.83 m (the vehicle itself), as the starter did, so a
  smaller `filter.min_range` has no effect in the client.
* A completed scan overwrites any unconsumed one, so there is no backlog; the
  overwrite count is logged as `dropped_scans`.
* Prediction uses the sensor's simulation timestamps, so a slow frame widens the
  interval instead of corrupting the velocity.
* Sweeps accumulated while moving are not motion-compensated.
* `error_m` compares the estimate with truth sampled when the scan is taken from
  the buffer, so it includes the age of the scan but not registration time.
