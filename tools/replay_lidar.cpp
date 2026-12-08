#include "replay_lidar.h"

#include <Eigen/Core>
#include <cmath>
#include <vector>

#include "localization/transforms.h"

namespace loc {
namespace replay {
namespace {
constexpr double kDegrees = 180.0 / M_PI;
}

ReplayLidar::ReplayLidar(const Cloud::ConstPtr& world, const LidarModel& model, unsigned seed)
    : world_(world), model_(model), random_(seed) {}

Cloud::Ptr ReplayLidar::scan(const Eigen::Matrix4d& pose) {
  const Eigen::Matrix4f to_sensor = inverseRigid(pose).cast<float>();
  const int columns = static_cast<int>(std::ceil(360.0 / model_.azimuth_bin_deg)) + 1;
  const int rows = static_cast<int>(std::ceil((model_.upper_fov_deg - model_.lower_fov_deg) /
                                              model_.elevation_bin_deg)) +
                   1;
  // Nearest return per angular bin, which approximates occlusion.
  std::vector<float> nearest(static_cast<std::size_t>(columns) * rows, -1.0f);
  std::vector<Eigen::Vector3f> hit(nearest.size());

  const Eigen::Vector3f position = pose.block<3, 1>(0, 3).cast<float>();
  const float reach = static_cast<float>(model_.max_range);
  for (const PointType& point : *world_) {
    if (std::abs(point.x - position.x()) > reach || std::abs(point.y - position.y()) > reach)
      continue;
    const Eigen::Vector3f local =
        to_sensor.block<3, 3>(0, 0) * point.getVector3fMap() + to_sensor.block<3, 1>(0, 3);
    const float range = local.norm();
    if (range < model_.min_range || range > model_.max_range) continue;
    const double elevation = std::asin(local.z() / range) * kDegrees;
    if (elevation < model_.lower_fov_deg || elevation > model_.upper_fov_deg) continue;
    const double azimuth = std::atan2(local.y(), local.x()) * kDegrees + 180.0;
    const std::size_t bin =
        static_cast<std::size_t>((elevation - model_.lower_fov_deg) / model_.elevation_bin_deg) *
            columns +
        static_cast<std::size_t>(azimuth / model_.azimuth_bin_deg);
    if (nearest[bin] < 0 || range < nearest[bin]) {
      nearest[bin] = range;
      hit[bin] = local;
    }
  }

  std::normal_distribution<float> noise(0.0f, static_cast<float>(model_.noise_stddev));
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  Cloud::Ptr output(new Cloud);
  for (std::size_t i = 0; i < nearest.size(); ++i) {
    if (nearest[i] < 0 || uniform(random_) < model_.dropout) continue;
    output->push_back(PointType(hit[i].x() + noise(random_), hit[i].y() + noise(random_),
                                hit[i].z() + noise(random_)));
  }
  return output;
}

void splitCloud(const Cloud& cloud, unsigned seed, Cloud* first, Cloud* second) {
  std::mt19937 random(seed);
  std::bernoulli_distribution coin(0.5);
  first->clear();
  second->clear();
  for (const PointType& point : cloud) (coin(random) ? first : second)->push_back(point);
}

}  // namespace replay
}  // namespace loc
