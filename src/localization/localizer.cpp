#include "localization/localizer.h"

#include <algorithm>
#include <chrono>
#include <stdexcept>

#include "localization/transforms.h"

namespace loc {
namespace {

Cloud::ConstPtr prepareMap(const Cloud::ConstPtr& map, double voxel_size) {
  if (!map || map->empty()) throw std::invalid_argument("map cloud is empty");
  if (voxel_size <= 0) return map;
  return voxelDownsample(map, voxel_size);
}

// The acceptance gates widen while updates keep failing, up to this factor.
constexpr double kMaxGateScale = 3.0;

}  // namespace

const char* toString(Status status) {
  switch (status) {
    case Status::kCorrected:
      return "corrected";
    case Status::kRecovered:
      return "recovered";
    case Status::kPredicted:
      return "predicted";
  }
  return "unknown";
}

Localizer::Localizer(const LocalizerConfig& config, const Cloud::ConstPtr& map)
    : config_(config),
      map_(prepareMap(map, config.map_voxel_size)),
      matcher_(config.registration, map_),
      predictor_(config.motion_prediction, config.max_extrapolation) {}

void Localizer::initialize(const Eigen::Matrix4d& pose, double timestamp) {
  if (!isRigidTransform(pose)) throw std::invalid_argument("initial pose is not rigid");
  predictor_.reset(pose, timestamp);
  initialized_ = true;
  rejections_ = 0;
}

std::string Localizer::check(const RegistrationResult& result, const Eigen::Matrix4d& prediction,
                             double gate_scale) const {
  const GateConfig& gates = config_.gates;
  if (!result.converged) return "registration did not converge";
  if (!isRigidTransform(result.transform)) return "invalid transform";
  if (result.inlier_ratio < gates.min_inlier_ratio) return "too few map correspondences";
  if (result.inlier_rmse > gates.max_inlier_rmse) return "poor fitness";
  const Eigen::Matrix4d correction = inverseRigid(prediction) * result.transform;
  if (translationNorm(correction) > gates.max_translation_correction * gate_scale)
    return "implausible translation jump";
  if (rotationAngle(correction) > gates.max_rotation_correction * gate_scale)
    return "implausible rotation jump";
  return "";
}

// Retries from guesses spread along the direction of travel, where prediction
// errors are largest. The best-supported alignment is chosen first and only then
// checked: if it lies outside the widened motion gate, nothing is accepted,
// because settling for a weaker alignment inside the gate locks in an error.
bool Localizer::recover(const Cloud::ConstPtr& scan, const Eigen::Matrix4d& prediction,
                        RegistrationResult* best) {
  const double gate_scale = std::min(1.0 + 0.5 * rejections_, kMaxGateScale);
  const double offsets[] = {-2.0, -1.0, 1.0, 2.0};

  bool found = false;
  const auto consider = [&](const Eigen::Matrix4d& guess) {
    const RegistrationResult candidate = matcher_.align(scan, guess);
    if (candidate.converged && isRigidTransform(candidate.transform) &&
        (!found || candidate.inlier_ratio > best->inlier_ratio)) {
      *best = candidate;
      found = true;
    }
  };

  consider(predictor_.lastPose());
  for (const double offset : offsets) {
    Pose6 shift;
    shift.x = offset;
    consider(prediction * toMatrix(shift));
  }
  return found && check(*best, prediction, gate_scale).empty();
}

Estimate Localizer::update(const Cloud& scan, double timestamp) {
  if (!initialized_) throw std::logic_error("Localizer::initialize was not called");
  const auto start = std::chrono::steady_clock::now();

  Estimate estimate;
  estimate.filtered = preprocessScan(scan, config_.preprocess);
  const Eigen::Matrix4d prediction = predictor_.predict(timestamp);
  estimate.registration.transform = prediction;

  bool accepted = false;
  if (static_cast<int>(estimate.filtered->size()) < config_.gates.min_points) {
    estimate.reason = "scan too sparse";
  } else if (minimumSpread(*estimate.filtered) < config_.gates.min_spread) {
    estimate.reason = "degenerate scan geometry";
  } else if (timestamp < predictor_.lastTimestamp()) {
    estimate.reason = "stale scan";
  } else {
    estimate.registration = matcher_.align(estimate.filtered, prediction);
    estimate.reason = check(estimate.registration, prediction, 1.0);
    accepted = estimate.reason.empty();
    if (accepted) {
      estimate.status = Status::kCorrected;
    } else if (config_.recovery_after > 0 && rejections_ + 1 >= config_.recovery_after) {
      RegistrationResult recovered;
      accepted = recover(estimate.filtered, prediction, &recovered);
      if (accepted) {
        estimate.registration = recovered;
        estimate.status = Status::kRecovered;
        estimate.reason.clear();
      }
    }
  }

  if (accepted) {
    estimate.pose = estimate.registration.transform;
    if (estimate.status == Status::kRecovered) {
      // The jump from the stale pose is not a velocity measurement.
      predictor_.reset(estimate.pose, timestamp);
    } else {
      predictor_.correct(estimate.pose, timestamp);
    }
    rejections_ = 0;
  } else {
    // Report the prediction but do not feed it back as a measurement.
    estimate.pose = prediction;
    ++rejections_;
  }
  estimate.consecutive_rejections = rejections_;
  estimate.latency_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  return estimate;
}

}  // namespace loc
