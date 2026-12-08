// Constant-velocity pose prediction from past localization estimates only.
#pragma once

#include <Eigen/Core>

namespace loc {

class MotionPredictor {
 public:
  // When disabled, predict() returns the last pose unchanged.
  // max_extrapolation bounds how far ahead (seconds) the velocity is applied.
  explicit MotionPredictor(bool enabled = true, double max_extrapolation = 0.5);

  // Sets the pose and clears the velocity.
  void reset(const Eigen::Matrix4d& pose, double timestamp);

  // Adds a measurement-corrected pose and refreshes the body-frame velocity.
  void correct(const Eigen::Matrix4d& pose, double timestamp);

  Eigen::Matrix4d predict(double timestamp) const;

  const Eigen::Matrix4d& lastPose() const { return pose_; }
  double lastTimestamp() const { return timestamp_; }

 private:
  bool enabled_;
  double max_extrapolation_;
  Eigen::Matrix4d pose_;
  Eigen::Matrix4d motion_;  // relative motion over motion_dt_, in the body frame
  double timestamp_ = 0.0;
  double motion_dt_ = 0.0;
};

}  // namespace loc
