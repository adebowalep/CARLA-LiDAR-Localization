// Stateful map localizer: preprocessing, prediction, registration, validation
// and recovery. It never receives ground truth; initialize() is the only way to
// give it an absolute pose.
#pragma once

#include <string>

#include "localization/motion_predictor.h"
#include "localization/preprocessing.h"
#include "localization/registration.h"

namespace loc {

struct GateConfig {
  int min_points = 100;      // after filtering
  double min_spread = 0.05;  // metres; rejects planar or linear scans
  double min_inlier_ratio = 0.6;
  double max_inlier_rmse = 0.35;            // metres
  double max_translation_correction = 1.5;  // metres away from the prediction
  double max_rotation_correction = 0.35;    // radians away from the prediction
};

struct LocalizerConfig {
  PreprocessConfig preprocess;
  RegistrationConfig registration;
  GateConfig gates;
  double map_voxel_size = 0.0;  // optional one-off map downsampling
  bool motion_prediction = true;
  double max_extrapolation = 0.5;  // seconds
  int recovery_after = 3;          // consecutive rejections before searching
};

enum class Status {
  kCorrected,  // registration accepted
  kRecovered,  // accepted from the widened recovery search
  kPredicted   // rejected: the pose is prediction only
};

const char* toString(Status status);

struct Estimate {
  Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();  // T_map_scan
  Status status = Status::kPredicted;
  std::string reason;  // why the update was rejected; empty when accepted
  RegistrationResult registration;
  Cloud::Ptr filtered;  // preprocessed scan in the sensor frame
  double latency_ms = 0.0;
  int consecutive_rejections = 0;
};

class Localizer {
 public:
  // Throws std::invalid_argument for a bad config or an empty map.
  Localizer(const LocalizerConfig& config, const Cloud::ConstPtr& map);

  void initialize(const Eigen::Matrix4d& pose, double timestamp);

  // timestamp is the scan time in seconds. Throws std::logic_error before
  // initialize().
  Estimate update(const Cloud& scan, double timestamp);

  const Cloud::ConstPtr& map() const { return map_; }

 private:
  // Returns an empty string when the result can be trusted.
  std::string check(const RegistrationResult& result, const Eigen::Matrix4d& prediction,
                    double gate_scale) const;
  bool recover(const Cloud::ConstPtr& scan, const Eigen::Matrix4d& prediction,
               RegistrationResult* best);

  LocalizerConfig config_;
  Cloud::ConstPtr map_;
  ScanMatcher matcher_;
  MotionPredictor predictor_;
  bool initialized_ = false;
  int rejections_ = 0;
};

}  // namespace loc
