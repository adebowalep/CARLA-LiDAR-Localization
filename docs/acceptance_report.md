# Final acceptance report

**Overall: not accepted yet.** The CARLA requirements are unverified because the
client has not been built against LibCarla or driven in the simulator.

## A. Implementation summary

The starter's three missing pieces (scan filtering, pose estimation by scan
matching, rendering the transformed scan) are implemented as a PCL/Eigen library
with NDT, ICP and hybrid registration, motion prediction, quality gates,
recovery, a thread-safe scan hand-off, logging, tests, a benchmark and a replay
harness. NDT is the default.

## B. Files

| Files | Change |
|---|---|
| `src/main.cpp` | starter `c3-main.cpp`, substantially extended |
| `CMakeLists.txt`, `README.md` | rewritten for this project |
| `src/localization/`, `src/preprocessing/`, `include/` | new |
| `tests/`, `tools/`, `scripts/` (other than the two below), `config/`, `docker/`, `docs/`, `results/`, `assets/`, `.github/` | new |
| `src/helper.{h,cpp}`, `maps/map.pcd`, `scripts/make-libcarla-install.sh`, `scripts/run_carla.sh` | starter, unchanged |
| `tests/data/carla_scan.pcd`, `third_party/rpclib/` | copied from the supplied archive |

Provenance: [NOTICE.md](../NOTICE.md).

## C. Algorithm comparison

Offline replay, not CARLA: 8 m/s, 10 Hz, five seeds, 1190 scans per method.

| | ICP | NDT | Hybrid |
|---|---|---|---|
| Mean error (m) | 0.126 | 0.047 | 0.129 |
| Max error (m) | 0.249 | 0.209 | 0.247 |
| Mean latency (ms) | 349 | 118 | 488 |
| p95 latency, range over seeds (ms) | 598–734 | 135–174 | 674–836 |
| All replay drives within limits | 28 / 30 | 28 / 30 | 28 / 30 |
| Max distance verified in replay (m) | 179.7 | 179.7 | 179.7 |
| Latency-coupled replay drive | lost at 26.7 m | within limits | lost at 27.1 m |
| One recorded CARLA scan, error (m) | 0.021 | 0.214 | 0.120 |
| Passes rubric in CARLA | Not measured | Not measured | Not measured |

Conditions and full tables: [evaluation.md](evaluation.md).

## D. Verification matrix

| Requirement | Status | Evidence |
|---|---|---|
| Library, tools, tests, harness compile | PASS | Ubuntu 20.04 / PCL 1.10 container, 0 warnings |
| `cloud_loc` compiles against LibCarla | UNVERIFIED | no LibCarla on the development machine |
| Voxel filtering | PASS | `Preprocessing.*` tests; voxel sweep in replay |
| ICP | PASS (offline) | registration tests; recorded scan 0.021 m |
| NDT | PASS (offline) | registration tests; recorded scan 0.214 m, within the 0.3 m test tolerance |
| Correct scan transformation | PASS (offline), live view UNVERIFIED | transform and registration tests; `src/main.cpp` transforms the filtered scan by the estimate |
| Ground truth only for initialization | PASS | code inspection: the localizer receives only `initialize(identity, t0)`; truth otherwise feeds display, scoring and the log |
| Medium-speed localization (3 Up taps) | UNVERIFIED | needs CARLA |
| Drive of at least 170 m | UNVERIFIED | replay and harness only |
| Pose error never above 1.2 m | UNVERIFIED | replay and harness only |
| Professional documentation | PASS | README and `docs/` |
| Tests | PASS | 54 of 54 in the container |
| Formatting and static analysis | PASS | clang-format 10 and cppcheck, exit code 0 |
| GitHub Actions workflow | UNVERIFIED | never run |

## E. Measured performance

* Replay benchmark: section C and [evaluation.md](evaluation.md).
* Replay harness (real application and viewer, imitation CARLA API), NDT:
  170.119 m, maximum error 0.065 m, mean 0.030 m, 226 scans, 0 dropped. The
  harness advances in lock step, so it does not test latency.
* CARLA: not measured.

## F. Remaining limitations

See [limitations.md](limitations.md). The largest risks for the live run are
LibCarla build errors, registration latency on the course VM, and live scans
being harder than replay scans (motion distortion, unmapped surfaces).

## G. Reproduction

Tests:

```bash
JOBS=1 scripts/docker-build-and-test.sh
```

Benchmark and plots: [evaluation.md](evaluation.md#reproduce). Simulator run:
[README](../README.md#run-it-in-the-workspace-lab-carla-0994).

## H. Next improvements, ranked

1. Build and drive in the course workspace; keep the log and screenshot.
2. Compare NDT and ICP there, then voxel 1.0 m and ground removal.
3. Compensate vehicle motion within accumulated sweeps.
4. Make prediction robust to update times above 0.5 s.
5. Fuse odometry or IMU.
6. Add global relocalisation after loss.
7. Run the CI workflow and test the full `libpcl-dev` configure path.
