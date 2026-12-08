#include "localization/evaluation.h"

#include <algorithm>
#include <cmath>

namespace loc {

void RubricTracker::add(double true_x, double true_y, double estimated_x, double estimated_y) {
  error_ = std::hypot(true_x - estimated_x, true_y - estimated_y);
  // A non-finite estimate must count as a failure, not be silently ignored.
  if (!std::isfinite(error_)) error_ = HUGE_VAL;
  max_error_ = std::max(max_error_, error_);
  error_sum_ += error_;
  distance_ = std::hypot(true_x, true_y);
  if (!failed()) verified_distance_ = std::max(verified_distance_, distance_);
  ++samples_;
}

}  // namespace loc
