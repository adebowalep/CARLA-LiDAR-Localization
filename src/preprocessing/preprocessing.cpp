#include "localization/preprocessing.h"

#include <pcl/common/centroid.h>
#include <pcl/common/point_tests.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>

namespace loc {

Cloud::Ptr voxelDownsample(const Cloud::ConstPtr& cloud, double leaf_size) {
  Cloud::Ptr output(new Cloud);
  if (leaf_size <= 0.0 || cloud->empty()) {
    *output = *cloud;
    return output;
  }
  const float leaf = static_cast<float>(leaf_size);
  pcl::VoxelGrid<PointType> grid;
  grid.setLeafSize(leaf, leaf, leaf);
  grid.setInputCloud(cloud);
  grid.filter(*output);
  return output;
}

Cloud toVehicleAxes(const Cloud& scan, const SensorFrame& frame) {
  const double yaw = frame.yaw_deg * M_PI / 180.0;
  const float c = static_cast<float>(std::cos(yaw));
  const float s = static_cast<float>(std::sin(yaw));
  Cloud output;
  output.reserve(scan.size());
  for (const PointType& point : scan) {
    const float y = frame.flip_y ? -point.y : point.y;
    const float z = frame.flip_z ? -point.z : point.z;
    output.push_back(PointType(c * point.x - s * y, s * point.x + c * y, z));
  }
  return output;
}

Cloud::Ptr preprocessScan(const Cloud& scan, const PreprocessConfig& config) {
  Cloud::Ptr valid(new Cloud);
  valid->reserve(scan.size());
  const double min_sq = config.min_range * config.min_range;
  const double max_sq = config.max_range * config.max_range;
  for (const PointType& point : scan) {
    if (!pcl::isFinite(point)) continue;
    const double range_sq = point.getVector3fMap().squaredNorm();
    if (range_sq < min_sq) continue;
    if (config.max_range > 0.0 && range_sq > max_sq) continue;
    if (config.remove_ground && point.z <= config.ground_z_max) continue;
    valid->push_back(point);
  }

  Cloud::Ptr filtered = voxelDownsample(valid, config.voxel_size);

  if (config.outlier_removal &&
      filtered->size() > static_cast<std::size_t>(config.outlier_neighbors)) {
    pcl::StatisticalOutlierRemoval<PointType> removal;
    removal.setInputCloud(filtered);
    removal.setMeanK(config.outlier_neighbors);
    removal.setStddevMulThresh(config.outlier_stddev);
    Cloud::Ptr inliers(new Cloud);
    removal.filter(*inliers);
    filtered = inliers;
  }
  return filtered;
}

double minimumSpread(const Cloud& cloud) {
  if (cloud.size() < 3) return 0.0;
  Eigen::Matrix3d covariance;
  Eigen::Vector4d centroid;
  pcl::computeMeanAndCovarianceMatrix(cloud, covariance, centroid);
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance, Eigen::EigenvaluesOnly);
  return std::sqrt(std::max(0.0, solver.eigenvalues()(0)));
}

}  // namespace loc
