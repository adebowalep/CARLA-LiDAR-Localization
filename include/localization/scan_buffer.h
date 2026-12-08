// Thread-safe hand-off between the LiDAR callback and the localization loop.
//
// The callback appends partial sweeps until min_points is reached, which
// completes a scan. Only the newest completed scan is kept, so a slow consumer
// drops stale scans instead of building a backlog.
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <mutex>

#include "localization/types.h"

namespace loc {

struct Scan {
  Cloud::Ptr cloud;
  double timestamp = 0.0;  // time of the newest partial sweep, seconds
};

class ScanBuffer {
 public:
  explicit ScanBuffer(std::size_t min_points);

  void add(const Cloud& partial, double timestamp);

  // Waits up to timeout for a scan not yet taken.
  bool take(Scan* scan, std::chrono::milliseconds timeout);

  // Completed scans that were overwritten before being taken.
  std::size_t dropped() const;

 private:
  const std::size_t min_points_;
  mutable std::mutex mutex_;
  std::condition_variable ready_;
  Cloud pending_;
  Scan latest_;
  bool fresh_ = false;
  std::size_t dropped_ = 0;
};

}  // namespace loc
