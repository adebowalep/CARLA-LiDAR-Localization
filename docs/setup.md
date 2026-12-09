# Setup

## A. Portable build and tests (any machine with Docker)

```bash
JOBS=1 scripts/docker-build-and-test.sh
```

Builds an Ubuntu 20.04 / PCL 1.10 image (about 1.4 GB), compiles the library,
tools, tests and replay harness, and runs the tests. Raise `JOBS` only with
plenty of free RAM: each compiler process can use over 1 GB.

## B. Native build on Ubuntu 20.04

```bash
sudo apt-get install g++ cmake make libpcl-dev libgtest-dev
```

```bash
cmake -S . -B build
```

```bash
cmake --build build -- -j2
```

```bash
cd build && ctest --output-on-failure
```

## C. Simulator client (course VM: CARLA 0.9.9.4)

Copy this directory to the VM (for example `/home/workspace/CARLA-LiDAR-Localization`).

1. Create the CARLA client libraries (symlinks into `/opt/carla-source`), from
   the project root:

```bash
bash scripts/make-libcarla-install.sh
```

2. Configure and build. CMake adds the `cloud_loc` target when
   `libcarla-install/` exists:

```bash
cmake -S . -B build
```

```bash
cmake --build build --target cloud_loc -- -j2
```

3. In a second terminal start the simulator (the course workspace may require the
   `student` user and `/home/workspace/run-carla.sh` instead):

```bash
bash scripts/run_carla.sh
```

4. Run from the project root:

```bash
scripts/run_localization.sh
```

   An in-source `cmake . && make` also works.

If the client crashes at start-up, run it again (noted in the starter README). The
client waits up to 10 s for the simulator, and removes its vehicle and sensor
when it exits, including on Ctrl+C or `kill`. A spawn failure usually means a
client was force-killed (`kill -9`) or crashed and left its vehicle behind;
restart CARLA.

The workspace lab does not keep files between sessions: download `results/` or
push your work before the session ends.

## Driving

Click the viewer, then tap **Up** three times (medium speed), steer with **Left**
and **Right**, stop with **Down**, press **a** for the top-down view. Drive until
the distance reads at least 170 m. The log and a screenshot are saved under
`results/local/`, and a line starting `PASSED` or `FAILED` is printed.

If the error grows, change one setting at a time (`--set method=icp`,
`--set filter.voxel_size=1.0`, `--set scan.min_points=3000`) and keep each log.

## Options

```
cloud_loc [--config FILE] [--set key=value]... [--log FILE]
          [--screenshot FILE] [--label TEXT] [--exit-on-result]
          [--host NAME] [--port N] [--diagnose]
```

`--host` and `--port` default to `localhost` and 2000. `--diagnose` tests the
LiDAR axis conventions on one stationary scan and exits. The spawn point and
vehicle are fixed, because the map origin is that spawn point.

For example `--set method=ndt` or `--set filter.voxel_size=1.0`. All keys are in
`config/default.cfg`.

## D. Replay harness (not CARLA)

Runs the real application and viewer against the imitation API in
`tests/carla_stub`:

```bash
LOC_STUB_WORLD=maps/map.pcd xvfb-run -a build/cloud_loc_harness --exit-on-result
```

Configure with `-DLOC_REPLAY_HARNESS=ON` to build it. With
`-DLOC_REQUIRE_TESTS=ON` (used in CI) configuration fails if GoogleTest is
missing instead of silently building no tests.
