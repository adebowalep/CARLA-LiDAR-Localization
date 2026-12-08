// Scan-to-map registration with ICP, NDT, or NDT followed by ICP.
#pragma once

#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>
#include <pcl/search/kdtree.h>

#include <string>

#include "localization/types.h"

namespace loc {

enum class Method { kIcp, kNdt, kHybrid };

const char* toString(Method method);
// Accepts "icp", "ndt" or "hybrid"; returns false otherwise.
bool parseMethod(const std::string& text, Method* method);

struct IcpConfig {
  int max_iterations = 30;
  double max_correspondence_distance = 2.0;
  double transformation_epsilon = 1e-6;
  double fitness_epsilon = 1e-5;
};

struct NdtConfig {
  double resolution = 2.0;
  double step_size = 0.2;
  double transformation_epsilon = 0.01;
  int max_iterations = 30;
};

struct RegistrationConfig {
  Method method = Method::kIcp;
  IcpConfig icp;
  NdtConfig ndt;
  // Map points farther than this from a transformed scan point do not count as
  // support for the alignment.
  double inlier_distance = 0.5;
  // Radius of the square map crop around the guess; 0 uses the whole map.
  double local_map_radius = 0.0;
  // The crop is rebuilt once the guess moves this far from its centre.
  double local_map_refresh = 5.0;
};

// Returns an empty string when valid, otherwise a description of the problem.
std::string validate(const RegistrationConfig& config);

struct RegistrationResult {
  bool converged = false;  // as reported by PCL; not sufficient on its own
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();  // T_map_scan
  double inlier_ratio = 0.0;  // fraction of scan points supported by the map
  double inlier_rmse = 0.0;   // metres, over supported points
  int iterations = 0;
};

class ScanMatcher {
 public:
  // Throws std::invalid_argument for a bad config or an empty map. The map is
  // shared, not copied, and must not change afterwards.
  ScanMatcher(const RegistrationConfig& config, const Cloud::ConstPtr& map);

  // Aligns a sensor-frame scan to the map starting from guess (T_map_scan).
  RegistrationResult align(const Cloud::ConstPtr& scan, const Eigen::Matrix4d& guess);

  std::size_t targetSize() const { return target_->size(); }

 private:
  void updateTarget(const Eigen::Matrix4d& guess);
  void setTarget(const Cloud::ConstPtr& target);
  RegistrationResult runIcp(const Cloud::ConstPtr& scan, const Eigen::Matrix4d& guess);
  RegistrationResult runNdt(const Cloud::ConstPtr& scan, const Eigen::Matrix4d& guess);
  void scoreAlignment(const Cloud& scan, RegistrationResult* result) const;

  RegistrationConfig config_;
  Cloud::ConstPtr map_;
  Cloud::ConstPtr target_;
  Eigen::Vector2d target_centre_ = Eigen::Vector2d::Zero();
  bool has_target_ = false;
  pcl::IterativeClosestPoint<PointType, PointType> icp_;
  pcl::NormalDistributionsTransform<PointType, PointType> ndt_;
  pcl::search::KdTree<PointType>::Ptr tree_;
};

}  // namespace loc
