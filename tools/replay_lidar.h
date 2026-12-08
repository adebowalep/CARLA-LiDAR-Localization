// Synthetic LiDAR for offline experiments: samples a point map from a given pose
// with a range/field-of-view limit, coarse occlusion, noise and dropout.
//
// This is NOT CARLA. Scans are derived from map geometry, so results are
// optimistic compared with a live sensor: there is no motion distortion, there
// are no moving objects, and unmapped surfaces do not exist.
#pragma once

#include <random>

#include "localization/types.h"

namespace loc {
namespace replay {

struct LidarModel {
  double min_range = 2.83;
  double max_range = 30.0;
  double lower_fov_deg = -25.0;
  double upper_fov_deg = 15.0;
  double azimuth_bin_deg = 0.4;
  double elevation_bin_deg = 0.5;
  double noise_stddev = 0.02;  // metres, per axis
  double dropout = 0.1;
};

class ReplayLidar {
 public:
  ReplayLidar(const Cloud::ConstPtr& world, const LidarModel& model, unsigned seed);

  // Returns a sensor-frame scan taken from T_map_sensor.
  Cloud::Ptr scan(const Eigen::Matrix4d& pose);

 private:
  Cloud::ConstPtr world_;
  LidarModel model_;
  std::mt19937 random_;
};

// Splits a cloud into two disjoint random halves, so scans can be generated
// from points that the matcher's map never contains.
void splitCloud(const Cloud& cloud, unsigned seed, Cloud* first, Cloud* second);

}  // namespace replay
}  // namespace loc
