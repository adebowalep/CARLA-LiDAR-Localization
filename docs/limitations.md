# Limitations

## Live CARLA results

* Every live drive used the same straight road without steering. NDT passed in
  each full-length drive; ICP was driven once and passed with more dropped scans
  (614 against 20); hybrid was not driven.
* With default settings tracking is lost near 185.9 m. Observed: the
  inlier-ratio gate rejects updates and the pose then drifts on prediction.
  Inferred: reduced map coverage there pushes accurate registrations below the
  threshold. A 0.4 gate avoided rejection in one drive; it is not the default
  ([evidence](../results/carla/README.md#why-tracking-is-lost-near-185-m)).
* Nothing beyond 190.7 m has been measured: the car came to rest there in each
  long run, and why was not inspected.
* The client warns that the simulator's version string (`baf43b07`) differs from
  its API version (0.9.9.4). It did not stop the run.

## Not verified

* All drive benchmarks use synthetic scans sampled from the map. They omit motion
  distortion, moving objects, unmapped surfaces, real sensor noise and CARLA's
  timing.
* The local Docker image uses a trimmed PCL description. The standard
  `find_package(PCL)` path with full `libpcl-dev` is exercised by CI and by the
  lab VM, not locally.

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
