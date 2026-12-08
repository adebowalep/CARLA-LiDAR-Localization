#include "localization/motion_predictor.h"

#include <algorithm>

#include "localization/transforms.h"

namespace loc {
namespace {
// Intervals shorter than this give unusably noisy velocity estimates.
constexpr double kMinInterval = 1e-3;
}  // namespace

MotionPredictor::MotionPredictor(bool enabled, double max_extrapolation)
    : enabled_(enabled),
      max_extrapolation_(max_extrapolation),
      pose_(Eigen::Matrix4d::Identity()),
      motion_(Eigen::Matrix4d::Identity()) {}

void MotionPredictor::reset(const Eigen::Matrix4d& pose, double timestamp) {
  pose_ = pose;
  timestamp_ = timestamp;
  motion_.setIdentity();
  motion_dt_ = 0.0;
}

void MotionPredictor::correct(const Eigen::Matrix4d& pose, double timestamp) {
  const double dt = timestamp - timestamp_;
  if (dt > kMinInterval) {
    motion_ = inverseRigid(pose_) * pose;
    motion_dt_ = dt;
  }
  pose_ = pose;
  timestamp_ = timestamp;
}

Eigen::Matrix4d MotionPredictor::predict(double timestamp) const {
  if (!enabled_ || motion_dt_ <= 0.0) return pose_;
  const double ahead = std::min(std::max(timestamp - timestamp_, 0.0), max_extrapolation_);
  return orthonormalized(pose_ * scaleMotion(motion_, ahead / motion_dt_));
}

}  // namespace loc
