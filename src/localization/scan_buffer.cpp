#include "localization/scan_buffer.h"

namespace loc {

ScanBuffer::ScanBuffer(std::size_t min_points) : min_points_(min_points) {}

void ScanBuffer::add(const Cloud& partial, double timestamp) {
  std::lock_guard<std::mutex> lock(mutex_);
  pending_ += partial;
  if (pending_.empty() || pending_.size() < min_points_) return;
  if (fresh_) ++dropped_;
  latest_.cloud.reset(new Cloud);
  latest_.cloud->swap(pending_);
  latest_.timestamp = timestamp;
  fresh_ = true;
  ready_.notify_one();
}

bool ScanBuffer::take(Scan* scan, std::chrono::milliseconds timeout) {
  std::unique_lock<std::mutex> lock(mutex_);
  if (!ready_.wait_for(lock, timeout, [this] { return fresh_; })) return false;
  *scan = latest_;
  fresh_ = false;
  return true;
}

std::size_t ScanBuffer::dropped() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return dropped_;
}

}  // namespace loc
