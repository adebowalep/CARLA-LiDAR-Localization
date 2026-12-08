// Shared synthetic scene: ground, two non-parallel walls and a few boxes, so
// every pose direction is constrained.
#pragma once

#include <pcl/common/transforms.h>

#include <random>

#include "localization/transforms.h"
#include "localization/types.h"

namespace loc {
namespace test {

inline void addPatch(Cloud* cloud, std::mt19937* random, const Eigen::Vector3f& origin,
                     const Eigen::Vector3f& u, const Eigen::Vector3f& v, int count) {
  std::uniform_real_distribution<float> unit(0.0f, 1.0f);
  for (int i = 0; i < count; ++i) {
    const Eigen::Vector3f p = origin + unit(*random) * u + unit(*random) * v;
    cloud->push_back(PointType(p.x(), p.y(), p.z()));
  }
}

inline Cloud::Ptr makeScene(unsigned seed = 3) {
  std::mt19937 random(seed);
  Cloud::Ptr c(new Cloud);
  addPatch(c.get(), &random, {-15, -10, -2}, {30, 0, 0}, {0, 20, 0}, 3000);  // ground
  addPatch(c.get(), &random, {-15, 10, -2}, {30, 0, 0}, {0, 0, 5}, 1500);    // long wall
  addPatch(c.get(), &random, {15, -10, -2}, {0, 20, 0}, {0, 0, 5}, 1000);    // end wall
  addPatch(c.get(), &random, {-8, -5, -2}, {2, 0, 0}, {0, 0, 3}, 300);
  addPatch(c.get(), &random, {-6, -5, -2}, {0, 2, 0}, {0, 0, 3}, 300);
  addPatch(c.get(), &random, {5, 2, -2}, {1, 1, 0}, {0, 0, 4}, 300);
  addPatch(c.get(), &random, {-2, -8, -2}, {3, -1, 0}, {0, 0, 2}, 300);
  return c;
}

// The scene as seen from a sensor at T_map_sensor.
inline Cloud::Ptr observe(const Cloud& map, const Eigen::Matrix4d& pose) {
  Cloud::Ptr scan(new Cloud);
  pcl::transformPointCloud(map, *scan, inverseRigid(pose).cast<float>());
  return scan;
}

inline Eigen::Matrix4d planar(double x, double y, double yaw) {
  Pose6 pose;
  pose.x = x;
  pose.y = y;
  pose.yaw = yaw;
  return toMatrix(pose);
}

}  // namespace test
}  // namespace loc
