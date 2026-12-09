#include <gtest/gtest.h>
#include <pcl/io/pcd_io.h>

#include <limits>
#include <stdexcept>

#include "fixtures.h"
#include "localization/localizer.h"
#include "replay_lidar.h"

namespace {

using loc::Cloud;
using loc::Method;
using loc::Status;
using loc::test::observe;
using loc::test::planar;

TEST(Localizer, RequiresInitialization) {
  loc::Localizer localizer(loc::LocalizerConfig(), loc::test::makeScene());
  EXPECT_THROW(localizer.update(Cloud(), 0.0), std::logic_error);
  Eigen::Matrix4d bad = Eigen::Matrix4d::Identity();
  bad(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(localizer.initialize(bad, 0.0), std::invalid_argument);
}

TEST(Localizer, RejectsNonFiniteTimestampsWithoutPoisoningPrediction) {
  const Cloud::Ptr map = loc::test::makeScene();
  loc::Localizer localizer(loc::LocalizerConfig(), map);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(localizer.initialize(planar(0, 0, 0), nan), std::invalid_argument);
  localizer.initialize(planar(0, 0, 0), 0.0);

  loc::Estimate e = localizer.update(*observe(*map, planar(0.2, 0, 0)), nan);
  EXPECT_EQ(e.status, Status::kPredicted);
  EXPECT_EQ(e.reason, "invalid timestamp");
  EXPECT_TRUE(e.pose.allFinite());

  e = localizer.update(*observe(*map, planar(0.2, 0, 0)), 0.1);
  EXPECT_EQ(e.status, Status::kCorrected) << e.reason;
  EXPECT_TRUE(e.pose.allFinite());
}

TEST(Localizer, RejectsOutOfRangeSettings) {
  const Cloud::Ptr map = loc::test::makeScene();
  const auto expectRejected = [&](void (*change)(loc::LocalizerConfig*)) {
    loc::LocalizerConfig config;
    change(&config);
    EXPECT_THROW(loc::Localizer(config, map), std::invalid_argument);
  };
  // A negative limit made the predictor extrapolate backwards.
  expectRejected([](loc::LocalizerConfig* c) { c->max_extrapolation = -0.5; });
  expectRejected([](loc::LocalizerConfig* c) { c->preprocess.voxel_size = -1; });
  expectRejected(
      [](loc::LocalizerConfig* c) { c->preprocess.max_range = 1, c->preprocess.min_range = 2; });
  expectRejected([](loc::LocalizerConfig* c) { c->gates.min_inlier_ratio = 1.5; });
  expectRejected([](loc::LocalizerConfig* c) { c->gates.max_translation_correction = 0; });
}

TEST(Localizer, TracksAMovingSensor) {
  const Cloud::Ptr map = loc::test::makeScene();
  loc::Localizer localizer(loc::LocalizerConfig(), map);
  localizer.initialize(planar(0, 0, 0), 0.0);
  for (int i = 1; i <= 15; ++i) {
    const Eigen::Matrix4d truth = planar(0.4 * i, 0.05 * i, 0.01 * i);
    const loc::Estimate e = localizer.update(*observe(*map, truth), 0.1 * i);
    ASSERT_EQ(e.status, Status::kCorrected) << e.reason;
    EXPECT_LT(loc::translationNorm(loc::inverseRigid(truth) * e.pose), 0.15) << "step " << i;
  }
}

TEST(Localizer, RejectsBadScansWithoutCorruptingThePose) {
  const Cloud::Ptr map = loc::test::makeScene();
  loc::LocalizerConfig config;
  config.recovery_after = 0;
  loc::Localizer localizer(config, map);
  localizer.initialize(planar(0, 0, 0), 0.0);

  loc::Estimate e = localizer.update(Cloud(), 0.1);
  EXPECT_EQ(e.status, Status::kPredicted);
  EXPECT_EQ(e.reason, "scan too sparse");

  Cloud nans;
  for (int i = 0; i < 500; ++i)
    nans.push_back(loc::PointType(std::numeric_limits<float>::quiet_NaN(), 0, 0));
  EXPECT_EQ(localizer.update(nans, 0.2).reason, "scan too sparse");

  std::mt19937 random(5);
  Cloud plane;
  loc::test::addPatch(&plane, &random, {-10, -10, -2}, {20, 0, 0}, {0, 20, 0}, 3000);
  EXPECT_EQ(localizer.update(plane, 0.3).reason, "degenerate scan geometry");

  Cloud unrelated;  // points nowhere near the map
  loc::test::addPatch(&unrelated, &random, {200, 200, 50}, {10, 0, 0}, {0, 10, 10}, 3000);
  e = localizer.update(unrelated, 0.4);
  EXPECT_EQ(e.status, Status::kPredicted);
  EXPECT_FALSE(e.reason.empty());
  EXPECT_TRUE(e.pose.isIdentity(1e-9));
  EXPECT_EQ(e.consecutive_rejections, 4);

  e = localizer.update(*observe(*map, planar(0.2, 0, 0)), 0.5);
  EXPECT_EQ(e.status, Status::kCorrected) << e.reason;
  EXPECT_EQ(e.consecutive_rejections, 0);
}

TEST(Localizer, RejectsImplausibleJumps) {
  const Cloud::Ptr map = loc::test::makeScene();
  loc::LocalizerConfig config;
  config.recovery_after = 0;
  config.gates.max_translation_correction = 0.3;
  loc::Localizer localizer(config, map);
  localizer.initialize(planar(0, 0, 0), 0.0);
  const loc::Estimate e = localizer.update(*observe(*map, planar(1.0, 0, 0)), 0.1);
  EXPECT_EQ(e.status, Status::kPredicted);
  EXPECT_EQ(e.reason, "implausible translation jump");
  EXPECT_TRUE(e.pose.isIdentity(1e-9));
}

TEST(Localizer, ReportsNonConvergence) {
  const Cloud::Ptr map = loc::test::makeScene();
  loc::LocalizerConfig config;
  config.recovery_after = 0;
  config.registration.icp.max_correspondence_distance = 0.01;
  loc::Localizer localizer(config, map);
  localizer.initialize(planar(0, 0, 0), 0.0);
  const loc::Estimate e = localizer.update(*observe(*map, planar(100, 100, 0)), 0.1);
  EXPECT_EQ(e.reason, "registration did not converge");
}

TEST(Localizer, RejectsStaleScans) {
  const Cloud::Ptr map = loc::test::makeScene();
  loc::Localizer localizer(loc::LocalizerConfig(), map);
  localizer.initialize(planar(0, 0, 0), 1.0);
  EXPECT_EQ(localizer.update(*observe(*map, planar(0, 0, 0)), 0.5).reason, "stale scan");
}

TEST(Localizer, RecoversAfterAPositionError) {
  const Cloud::Ptr map = loc::test::makeScene();
  loc::LocalizerConfig config;
  config.recovery_after = 2;
  config.gates.max_translation_correction = 1.5;  // widens to 2.25 m in recovery
  loc::Localizer localizer(config, map);
  localizer.initialize(planar(0, 0, 0), 0.0);
  const Eigen::Matrix4d truth = planar(1.8, 0, 0);
  const loc::Estimate first = localizer.update(*observe(*map, truth), 0.1);
  EXPECT_EQ(first.status, Status::kPredicted);
  const loc::Estimate second = localizer.update(*observe(*map, truth), 0.2);
  ASSERT_EQ(second.status, Status::kRecovered) << second.reason;
  EXPECT_LT(loc::translationNorm(loc::inverseRigid(truth) * second.pose), 0.1);
}

TEST(Localizer, RecoveryNeverSettlesForAWeakerAlignmentInsideTheGate) {
  const Cloud::Ptr map = loc::test::makeScene();
  loc::LocalizerConfig config;
  config.recovery_after = 2;
  config.gates.max_translation_correction = 0.8;  // widens to 1.2 m, short of 1.8 m
  loc::Localizer localizer(config, map);
  localizer.initialize(planar(0, 0, 0), 0.0);
  const Eigen::Matrix4d truth = planar(1.8, 0, 0);
  localizer.update(*observe(*map, truth), 0.1);
  const loc::Estimate e = localizer.update(*observe(*map, truth), 0.2);
  EXPECT_EQ(e.status, Status::kPredicted);
  EXPECT_TRUE(e.pose.isIdentity(1e-9));
}

// End to end over the project map with the synthetic sensor (not CARLA).
class ReplayDrive : public ::testing::TestWithParam<Method> {};

TEST_P(ReplayDrive, StaysWithinOneMetreOverFortyMetres) {
  Cloud::Ptr full(new Cloud);
  ASSERT_EQ(pcl::io::loadPCDFile(LOC_MAP_PATH, *full), 0);
  Cloud::Ptr map(new Cloud);
  Cloud::Ptr world(new Cloud);
  loc::replay::splitCloud(*full, 7, map.get(), world.get());
  loc::LocalizerConfig config;
  config.registration.method = GetParam();
  loc::Localizer localizer(config, map);
  loc::replay::ReplayLidar lidar(world, loc::replay::LidarModel(), 1);
  localizer.initialize(planar(0, 0, 0), 0.0);
  for (int i = 1; i <= 50; ++i) {
    const Eigen::Matrix4d truth = planar(0.8 * i, 0, 0);  // 8 m/s
    const loc::Estimate e = localizer.update(*lidar.scan(truth), 0.1 * i);
    ASSERT_LT(loc::translationNorm(loc::inverseRigid(truth) * e.pose), 1.0) << "step " << i;
  }
}

INSTANTIATE_TEST_SUITE_P(Methods, ReplayDrive,
                         ::testing::Values(Method::kIcp, Method::kNdt, Method::kHybrid),
                         [](const ::testing::TestParamInfo<Method>& info) {
                           return std::string(loc::toString(info.param));
                         });

}  // namespace
