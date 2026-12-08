# Limitations

## Not verified

* `cloud_loc` has **not** been built against LibCarla or run against CARLA. The
  development machine is an Intel Mac without an NVIDIA GPU and has no LibCarla.
  The 170 m drive, the 1.2 m bound at medium speed and live rendering are open.
* `src/main.cpp` was compiled only against the imitation API in
  `tests/carla_stub`. `GetTimestamp()`, `Sensor::Stop()` and `Actor::Destroy()`
  were checked against the CARLA 0.9.9.4 headers by reading them.
* All drive benchmarks use synthetic scans sampled from the map. They omit motion
  distortion, moving objects, unmapped surfaces, real sensor noise and CARLA's
  timing. Expect live errors to be larger.
* The one real-sensor check is a single recorded scan taken near the start.
* The GitHub Actions workflow has not been run.
* The standard `find_package(PCL)` path with a full `libpcl-dev` install was not
  exercised here; the local container uses a trimmed PCL description.

## Method

* Along a straight, uniform corridor the position along the road is weakly
  constrained. The gates (inlier ratio, RMSE) can accept an alignment that has
  slipped along such geometry.
* The degeneracy test only catches near-planar or near-linear scans.
* No motion compensation of accumulated sweeps.
* Prediction assumes constant velocity; hard braking or collisions break it.
* Recovery searches only a few metres; there is no global relocalisation.
* The map is static and assumed correct.
* NDT, the default, depends on motion prediction: without it replay drives were
  lost.
* If updates take longer than `motion.max_extrapolation` (0.5 s), prediction
  falls behind. ICP and hybrid were lost this way in latency-coupled replay.
* Latency depends on the machine; the figures here are from a laptop CPU inside a
  Docker VM.
