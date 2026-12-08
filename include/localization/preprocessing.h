// Per-scan filtering applied before registration.
#pragma once

#include <cstddef>

#include "localization/types.h"

namespace loc {

struct PreprocessConfig {
  double voxel_size = 0.5;  // metres; 0 disables downsampling
  double min_range = 0.0;   // metres from the sensor
  double max_range = 0.0;   // 0 disables the upper bound
  // Optional filters, off by default.
  bool remove_ground = false;
  double ground_z_max = -1.5;  // sensor frame: points at or below this are dropped
  bool outlier_removal = false;
  int outlier_neighbors = 10;
  double outlier_stddev = 1.0;
};

// How the LiDAR's axes relate to the vehicle's: flips are applied first, then a
// rotation about z.
struct SensorFrame {
  double yaw_deg = 0.0;
  bool flip_y = false;
  bool flip_z = false;
};

Cloud toVehicleAxes(const Cloud& scan, const SensorFrame& frame);

// Drops non-finite and out-of-range points, then applies the enabled filters.
// Never returns null.
Cloud::Ptr preprocessScan(const Cloud& scan, const PreprocessConfig& config);

// Voxel-grid downsampling. A leaf size of 0 returns a copy.
Cloud::Ptr voxelDownsample(const Cloud::ConstPtr& cloud, double leaf_size);

// Smallest standard deviation of the cloud along any principal axis. Values near
// zero mean the points are essentially a plane or a line, which cannot constrain
// all pose directions. Returns 0 for fewer than three points.
double minimumSpread(const Cloud& cloud);

}  // namespace loc
