// Scan buffer, rubric bookkeeping and configuration parsing.
#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>
#include <thread>

#include "fixtures.h"
#include "localization/config.h"
#include "localization/evaluation.h"
#include "localization/scan_buffer.h"

namespace {

loc::Cloud points(int count) {
  loc::Cloud cloud;
  for (int i = 0; i < count; ++i) cloud.push_back(loc::PointType(i, 0, 0));
  return cloud;
}

TEST(ScanBuffer, AccumulatesPartialSweeps) {
  loc::ScanBuffer buffer(10);
  loc::Scan scan;
  buffer.add(points(6), 1.0);
  EXPECT_FALSE(buffer.take(&scan, std::chrono::milliseconds(0)));
  buffer.add(points(6), 2.0);
  ASSERT_TRUE(buffer.take(&scan, std::chrono::milliseconds(0)));
  EXPECT_EQ(scan.cloud->size(), 12u);
  EXPECT_EQ(scan.timestamp, 2.0);
  EXPECT_FALSE(buffer.take(&scan, std::chrono::milliseconds(0)));
}

TEST(ScanBuffer, KeepsOnlyTheNewestScan) {
  loc::ScanBuffer buffer(1);
  buffer.add(points(2), 1.0);
  buffer.add(points(3), 2.0);
  loc::Scan scan;
  ASSERT_TRUE(buffer.take(&scan, std::chrono::milliseconds(0)));
  EXPECT_EQ(scan.cloud->size(), 3u);
  EXPECT_EQ(buffer.dropped(), 1u);
}

TEST(ScanBuffer, HandsOffBetweenThreads) {
  loc::ScanBuffer buffer(100);
  std::thread producer([&buffer] {
    for (int i = 1; i <= 2000; ++i) buffer.add(points(10), i);
  });
  double last = 0.0;
  loc::Scan scan;
  while (last < 2000.0 && buffer.take(&scan, std::chrono::milliseconds(500))) {
    EXPECT_GT(scan.timestamp, last);
    EXPECT_EQ(scan.cloud->size(), 100u);
    last = scan.timestamp;
  }
  producer.join();
  EXPECT_EQ(last, 2000.0);
}

TEST(RubricTracker, PassesOnlyWithDistanceAndAccuracy) {
  loc::RubricTracker tracker;
  tracker.add(100, 0, 100.5, 0);
  EXPECT_FALSE(tracker.passed());
  tracker.add(171, 0, 171, 1.0);
  EXPECT_TRUE(tracker.passed());
  EXPECT_DOUBLE_EQ(tracker.maxError(), 1.0);
  EXPECT_DOUBLE_EQ(tracker.distance(), 171.0);
}

TEST(RubricTracker, FailureIsPermanent) {
  loc::RubricTracker tracker;
  tracker.add(10, 0, 10, 0);
  tracker.add(20, 0, 20, 1.3);
  tracker.add(180, 0, 180, 0);
  EXPECT_TRUE(tracker.failed());
  EXPECT_FALSE(tracker.passed());
  EXPECT_DOUBLE_EQ(tracker.verifiedDistance(), 10.0);
}

TEST(RubricTracker, NonFiniteEstimateFails) {
  loc::RubricTracker tracker;
  tracker.add(1, 0, std::numeric_limits<double>::quiet_NaN(), 0);
  EXPECT_TRUE(tracker.failed());
}

TEST(Config, DefaultFileLoadsAndMatchesDocumentedDefaults) {
  loc::AppConfig config;
  loc::loadConfig(LOC_CONFIG_PATH, &config);
  EXPECT_EQ(config.localizer.registration.method, loc::Method::kNdt);
  EXPECT_DOUBLE_EQ(config.localizer.preprocess.voxel_size, 0.5);
  EXPECT_EQ(loc::validate(config.localizer.registration), "");
}

// ./cloud_loc is run without --config, so the built-in defaults must match the file.
TEST(Config, BuiltInDefaultsMatchDefaultFile) {
  const loc::AppConfig built_in;
  loc::AppConfig file;
  loc::loadConfig(LOC_CONFIG_PATH, &file);

#define EXPECT_SAME(field) EXPECT_EQ(built_in.field, file.field)
  EXPECT_SAME(scan_min_points);
  EXPECT_SAME(map_path);
  EXPECT_SAME(sensor.yaw_deg);
  EXPECT_SAME(sensor.flip_y);
  EXPECT_SAME(sensor.flip_z);
  EXPECT_SAME(localizer.registration.method);
  EXPECT_SAME(localizer.registration.inlier_distance);
  EXPECT_SAME(localizer.registration.local_map_radius);
  EXPECT_SAME(localizer.registration.local_map_refresh);
  EXPECT_SAME(localizer.registration.icp.max_iterations);
  EXPECT_SAME(localizer.registration.icp.max_correspondence_distance);
  EXPECT_SAME(localizer.registration.icp.transformation_epsilon);
  EXPECT_SAME(localizer.registration.icp.fitness_epsilon);
  EXPECT_SAME(localizer.registration.ndt.resolution);
  EXPECT_SAME(localizer.registration.ndt.step_size);
  EXPECT_SAME(localizer.registration.ndt.transformation_epsilon);
  EXPECT_SAME(localizer.registration.ndt.max_iterations);
  EXPECT_SAME(localizer.preprocess.voxel_size);
  EXPECT_SAME(localizer.preprocess.min_range);
  EXPECT_SAME(localizer.preprocess.max_range);
  EXPECT_SAME(localizer.preprocess.remove_ground);
  EXPECT_SAME(localizer.preprocess.outlier_removal);
  EXPECT_SAME(localizer.gates.min_points);
  EXPECT_SAME(localizer.gates.min_spread);
  EXPECT_SAME(localizer.gates.min_inlier_ratio);
  EXPECT_SAME(localizer.gates.max_inlier_rmse);
  EXPECT_SAME(localizer.gates.max_translation_correction);
  EXPECT_SAME(localizer.gates.max_rotation_correction);
  EXPECT_SAME(localizer.map_voxel_size);
  EXPECT_SAME(localizer.motion_prediction);
  EXPECT_SAME(localizer.max_extrapolation);
  EXPECT_SAME(localizer.recovery_after);
#undef EXPECT_SAME
}

TEST(Config, RejectsUnknownKeysAndBadValues) {
  loc::AppConfig config;
  EXPECT_THROW(loc::applySetting("nope", "1", &config), std::invalid_argument);
  EXPECT_THROW(loc::applySetting("filter.voxel_size", "abc", &config), std::invalid_argument);
  EXPECT_THROW(loc::applySetting("filter.voxel_size", "1.0x", &config), std::invalid_argument);
  EXPECT_THROW(loc::applySetting("filter.voxel_size", "nan", &config), std::invalid_argument);
  EXPECT_THROW(loc::applySetting("motion.enabled", "yes", &config), std::invalid_argument);
  EXPECT_THROW(loc::loadConfig("/nonexistent.cfg", &config), std::runtime_error);
}

}  // namespace
