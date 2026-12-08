#include "localization/registration.h"

#include <pcl/common/transforms.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "localization/transforms.h"

namespace loc {
namespace {

// Exposes the iteration count, which PCL keeps protected for ICP.
int icpIterations(pcl::IterativeClosestPoint<PointType, PointType>& icp) {
  struct Access : pcl::IterativeClosestPoint<PointType, PointType> {
    using pcl::IterativeClosestPoint<PointType, PointType>::nr_iterations_;
  };
  return icp.*(&Access::nr_iterations_);
}

}  // namespace

const char* toString(Method method) {
  switch (method) {
    case Method::kIcp:
      return "icp";
    case Method::kNdt:
      return "ndt";
    case Method::kHybrid:
      return "hybrid";
  }
  return "unknown";
}

bool parseMethod(const std::string& text, Method* method) {
  if (text == "icp") {
    *method = Method::kIcp;
  } else if (text == "ndt") {
    *method = Method::kNdt;
  } else if (text == "hybrid") {
    *method = Method::kHybrid;
  } else {
    return false;
  }
  return true;
}

std::string validate(const RegistrationConfig& c) {
  if (c.icp.max_iterations <= 0) return "icp.max_iterations must be positive";
  if (!(c.icp.max_correspondence_distance > 0))
    return "icp.max_correspondence_distance must be positive";
  if (!(c.icp.transformation_epsilon >= 0)) return "icp.transformation_epsilon must be >= 0";
  if (!(c.icp.fitness_epsilon >= 0)) return "icp.fitness_epsilon must be >= 0";
  if (c.ndt.max_iterations <= 0) return "ndt.max_iterations must be positive";
  if (!(c.ndt.resolution > 0)) return "ndt.resolution must be positive";
  if (!(c.ndt.step_size > 0)) return "ndt.step_size must be positive";
  if (!(c.ndt.transformation_epsilon > 0)) return "ndt.transformation_epsilon must be positive";
  if (!(c.inlier_distance > 0)) return "inlier_distance must be positive";
  if (!(c.local_map_radius >= 0)) return "local_map_radius must be >= 0";
  if (c.local_map_radius > 0 &&
      !(c.local_map_refresh > 0 && c.local_map_refresh < c.local_map_radius))
    return "local_map_refresh must be in (0, local_map_radius)";
  return "";
}

ScanMatcher::ScanMatcher(const RegistrationConfig& config, const Cloud::ConstPtr& map)
    : config_(config), map_(map), tree_(new pcl::search::KdTree<PointType>) {
  const std::string problem = validate(config);
  if (!problem.empty()) throw std::invalid_argument(problem);
  if (!map || map->empty()) throw std::invalid_argument("map cloud is empty");

  icp_.setMaximumIterations(config_.icp.max_iterations);
  icp_.setMaxCorrespondenceDistance(config_.icp.max_correspondence_distance);
  icp_.setTransformationEpsilon(config_.icp.transformation_epsilon);
  icp_.setEuclideanFitnessEpsilon(config_.icp.fitness_epsilon);

  // NDT parameters must be in place before the target is set, because setting
  // the target builds the voxel statistics.
  ndt_.setResolution(static_cast<float>(config_.ndt.resolution));
  ndt_.setStepSize(config_.ndt.step_size);
  ndt_.setTransformationEpsilon(config_.ndt.transformation_epsilon);
  ndt_.setMaximumIterations(config_.ndt.max_iterations);

  if (config_.local_map_radius <= 0) setTarget(map_);
}

// Builds the search structures once per target, not once per scan.
void ScanMatcher::setTarget(const Cloud::ConstPtr& target) {
  target_ = target;
  tree_->setInputCloud(target_);
  if (config_.method != Method::kNdt) {
    icp_.setInputTarget(target_);
    icp_.setSearchMethodTarget(tree_, true);  // reuse the tree built above
  }
  if (config_.method != Method::kIcp) ndt_.setInputTarget(target_);
  has_target_ = true;
}

void ScanMatcher::updateTarget(const Eigen::Matrix4d& guess) {
  if (config_.local_map_radius <= 0) return;
  const Eigen::Vector2d position(guess(0, 3), guess(1, 3));
  if (has_target_ && (position - target_centre_).norm() < config_.local_map_refresh) return;

  Cloud::Ptr crop(new Cloud);
  for (const PointType& point : *map_) {
    if (std::abs(point.x - position.x()) <= config_.local_map_radius &&
        std::abs(point.y - position.y()) <= config_.local_map_radius) {
      crop->push_back(point);
    }
  }
  target_centre_ = position;
  // Off the map: fall back to the whole map so registration can still report.
  setTarget(crop->size() >= 100 ? Cloud::ConstPtr(crop) : map_);
}

RegistrationResult ScanMatcher::runIcp(const Cloud::ConstPtr& scan, const Eigen::Matrix4d& guess) {
  Cloud aligned;
  icp_.setInputSource(scan);
  icp_.align(aligned, guess.cast<float>());
  RegistrationResult result;
  result.converged = icp_.hasConverged();
  result.transform = icp_.getFinalTransformation().cast<double>();
  result.iterations = icpIterations(icp_);
  return result;
}

RegistrationResult ScanMatcher::runNdt(const Cloud::ConstPtr& scan, const Eigen::Matrix4d& guess) {
  Cloud aligned;
  ndt_.setInputSource(scan);
  ndt_.align(aligned, guess.cast<float>());
  RegistrationResult result;
  result.converged = ndt_.hasConverged();
  result.transform = ndt_.getFinalTransformation().cast<double>();
  result.iterations = ndt_.getFinalNumIteration();
  return result;
}

RegistrationResult ScanMatcher::align(const Cloud::ConstPtr& scan, const Eigen::Matrix4d& guess) {
  RegistrationResult result;
  result.transform = guess;
  if (!scan || scan->size() < 3 || !isRigidTransform(guess)) return result;
  updateTarget(guess);

  switch (config_.method) {
    case Method::kIcp:
      result = runIcp(scan, guess);
      break;
    case Method::kNdt:
      result = runNdt(scan, guess);
      break;
    case Method::kHybrid: {
      const RegistrationResult coarse = runNdt(scan, guess);
      const bool usable = coarse.transform.allFinite();
      result = runIcp(scan, usable ? coarse.transform : guess);
      result.iterations += coarse.iterations;
      break;
    }
  }

  if (!result.transform.allFinite()) {
    result.converged = false;
    return result;
  }
  // PCL works in single precision; remove the resulting skew.
  result.transform = orthonormalized(result.transform);
  scoreAlignment(*scan, &result);
  return result;
}

void ScanMatcher::scoreAlignment(const Cloud& scan, RegistrationResult* result) const {
  Cloud aligned;
  pcl::transformPointCloud(scan, aligned, result->transform.cast<float>());
  const double limit_sq = config_.inlier_distance * config_.inlier_distance;
  std::vector<int> index(1);
  std::vector<float> distance_sq(1);
  std::size_t inliers = 0;
  double sum_sq = 0.0;
  for (const PointType& point : aligned) {
    if (tree_->nearestKSearch(point, 1, index, distance_sq) == 1 && distance_sq[0] <= limit_sq) {
      ++inliers;
      sum_sq += distance_sq[0];
    }
  }
  result->inlier_ratio = static_cast<double>(inliers) / aligned.size();
  result->inlier_rmse = inliers ? std::sqrt(sum_sq / inliers) : 0.0;
}

}  // namespace loc
