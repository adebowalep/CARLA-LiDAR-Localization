# Limitations

## Live CARLA results

* NDT with default settings was driven twice in CARLA 0.9.9.4, both passes, on
  the same straight road without steering. ICP and hybrid were not driven there.
* In the first drive the car was left running after the pass. Error stayed within
  1.2 m up to 185.9 m, then updates were rejected ("too few map correspondences")
  and the error reached 5.6 m. The cause was not investigated; the map ending or
  a collision are untested guesses.
* The client warns that the simulator's version string (`baf43b07`) differs from
  its API version (0.9.9.4). It did not stop the run.

## Not verified

* All drive benchmarks use synthetic scans sampled from the map. They omit motion
  distortion, moving objects, unmapped surfaces, real sensor noise and CARLA's
  timing.
* The raw log of the passing drive is on the course VM; the repository holds
  screenshots of the viewer and terminal.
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
