// Accuracy bookkeeping. This is the only consumer of ground truth and it has no
// path back into the Localizer.
#pragma once

namespace loc {

struct RubricLimits {
  double max_error = 1.2;            // metres, planar
  double required_distance = 170.0;  // metres from the start position
};

class RubricTracker {
 public:
  explicit RubricTracker(const RubricLimits& limits = RubricLimits()) : limits_(limits) {}

  // Positions are relative to the start pose.
  void add(double true_x, double true_y, double estimated_x, double estimated_y);

  double error() const { return error_; }
  double maxError() const { return max_error_; }
  double meanError() const { return samples_ ? error_sum_ / samples_ : 0.0; }
  // Straight-line distance from the start, matching the simulator's definition.
  double distance() const { return distance_; }
  // Farthest distance reached while the error limit had never been exceeded.
  double verifiedDistance() const { return verified_distance_; }
  int samples() const { return samples_; }
  bool failed() const { return max_error_ > limits_.max_error; }
  bool passed() const { return !failed() && verified_distance_ >= limits_.required_distance; }

 private:
  RubricLimits limits_;
  double error_ = 0.0;
  double max_error_ = 0.0;
  double error_sum_ = 0.0;
  double distance_ = 0.0;
  double verified_distance_ = 0.0;
  int samples_ = 0;
};

}  // namespace loc
