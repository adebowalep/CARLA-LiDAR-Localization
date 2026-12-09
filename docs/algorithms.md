# Algorithms

The default is NDT: in replay it took about a third of ICP's time per scan with
lower error, although ICP was closer on the one recorded CARLA scan (see
[evaluation.md](evaluation.md)). Both passed a drive in CARLA ([run data](../results/carla/README.md)); ICP
dropped far more scans.

## Preprocessing

1. Drop non-finite points and points outside `filter.min_range` / `max_range`.
2. Voxel-grid downsampling (`filter.voxel_size`, default 0.5 m): one centroid per
   occupied cell, which evens out the dense rings near the sensor.
3. Optional ground removal and statistical outlier removal, **off by default**.
   Their measured effect is in [evaluation.md](evaluation.md).

## ICP

Point-to-point ICP (`pcl::IterativeClosestPoint`): pair each source point with
its nearest map point within `icp.max_correspondence_distance`, solve the rigid
transform by SVD, repeat. The map k-d tree is built once and reused.

PCL's `hasConverged()` is weak: it is true when the iteration limit is reached.
It is only one of the acceptance tests below.

## NDT

`pcl::NormalDistributionsTransform` summarises the map as one Gaussian per cell
of size `ndt.resolution` and moves the scan to maximise likelihood using Newton
steps limited by `ndt.step_size`. The cell statistics are built once. PCL's
convergence flag is even less informative here.

## Hybrid

NDT from the predicted pose, then ICP from the NDT result.

## Motion prediction

The relative motion between the last two accepted poses, expressed in the body
frame, is scaled by the elapsed-time ratio and applied to the last pose.
Extrapolation is capped at `motion.max_extrapolation` seconds.

## Input checks

The localizer refuses to start with out-of-range settings (for example a
negative `motion.max_extrapolation`, or `gate.min_inlier_ratio` above 1). A scan
with a non-finite timestamp is rejected ("invalid timestamp") without touching
the motion state; a scan older than the last accepted one is rejected as stale.

## Acceptance gates

Every method is judged by the same independent measurements:

| Gate | Default | Purpose |
|---|---|---|
| Filtered points ≥ `gate.min_points` | 100 | reject empty or sparse scans |
| Smallest principal spread ≥ `gate.min_spread` | 0.05 m | reject purely planar or linear scans |
| PCL convergence flag, finite rigid matrix | | numerical safety |
| Inlier ratio (map point within 0.5 m) | ≥ 0.6 | enough of the scan is explained |
| Inlier RMSE | ≤ 0.35 m | alignment is tight |
| Translation from prediction | ≤ 1.5 m | no teleporting |
| Rotation from prediction | ≤ 0.35 rad | no flipping |

A rejected update is logged with its reason. The output pose is then the
prediction, marked `predicted`, and is not fed back as a measurement.

## Recovery

After `recovery.after` consecutive rejections, alignment is retried from the last
accepted pose and from guesses −2, −1, +1, +2 m along the heading. The
best-supported candidate is selected **first** and then tested against a motion
gate widened by 0.5× per rejection (maximum 3×). If the best candidate is outside
the gate, nothing is accepted. A recovered pose resets the velocity estimate.

Recovery is local. After a large error the system stays `predicted`; there is no
global relocalisation.

## Rejected alternatives

Range cropping, ground removal, outlier removal, map downsampling and local-map
cropping are implemented as options and left off; see the ablation table.
