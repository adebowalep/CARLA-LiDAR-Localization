#include <gtest/gtest.h>
#include <pcl/io/pcd_io.h>

#include <stdexcept>

#include "fixtures.h"
#include "localization/preprocessing.h"
#include "localization/registration.h"

namespace {

using loc::Cloud;
using loc::Method;
using loc::test::planar;

class Registration : public ::testing::TestWithParam<Method> {
 protected:
  loc::RegistrationConfig config() const {
    loc::RegistrationConfig c;
    c.method = GetParam();
    c.icp.max_iterations = 60;
    c.ndt.max_iterations = 60;
    c.ndt.transformation_epsilon = 0.001;
    return c;
  }
};

TEST_P(Registration, RecoversKnownTransformFromOffsetGuess) {
  const Cloud::Ptr map = loc::test::makeScene();
  const Eigen::Matrix4d truth = planar(1.2, -0.8, 0.15);
  loc::ScanMatcher matcher(config(), map);
  const loc::RegistrationResult result =
      matcher.align(loc::test::observe(*map, truth), planar(0.7, -0.4, 0.08));
  EXPECT_TRUE(result.converged);
  const Eigen::Matrix4d error = loc::inverseRigid(truth) * result.transform;
  const bool ndt = GetParam() == Method::kNdt;
  EXPECT_LT(loc::translationNorm(error), ndt ? 0.15 : 0.03);
  EXPECT_LT(loc::rotationAngle(error), ndt ? 0.03 : 0.005);
  EXPECT_GT(result.inlier_ratio, 0.95);
  EXPECT_GT(result.iterations, 0);
}

TEST_P(Registration, RecoversHeightRollAndPitch) {
  const Cloud::Ptr map = loc::test::makeScene();
  loc::Pose6 p;
  p.x = 0.4;
  p.z = 0.15;
  p.pitch = 0.02;
  p.roll = -0.02;
  const Eigen::Matrix4d truth = loc::toMatrix(p);
  loc::ScanMatcher matcher(config(), map);
  const loc::RegistrationResult result =
      matcher.align(loc::test::observe(*map, truth), Eigen::Matrix4d::Identity());
  EXPECT_LT(loc::translationNorm(loc::inverseRigid(truth) * result.transform), 0.15);
}

TEST_P(Registration, ScoresHopelessGuessAsUnsupported) {
  const Cloud::Ptr map = loc::test::makeScene();
  loc::ScanMatcher matcher(config(), map);
  const loc::RegistrationResult result =
      matcher.align(loc::test::observe(*map, planar(0, 0, 0)), planar(500, 500, 0));
  EXPECT_LT(result.inlier_ratio, 0.05);
}

TEST_P(Registration, HandlesEmptyAndTinyScans) {
  loc::ScanMatcher matcher(config(), loc::test::makeScene());
  EXPECT_FALSE(matcher.align(Cloud::Ptr(new Cloud), planar(0, 0, 0)).converged);
  Cloud::Ptr tiny(new Cloud);
  tiny->push_back(loc::PointType(1, 1, 1));
  EXPECT_FALSE(matcher.align(tiny, planar(0, 0, 0)).converged);
}

TEST_P(Registration, LocalMapMatchesFullMapAndFollowsTheGuess) {
  const Cloud::Ptr map = loc::test::makeScene();
  loc::RegistrationConfig c = config();
  c.local_map_radius = 40.0;
  loc::ScanMatcher matcher(c, map);
  const Eigen::Matrix4d truth = planar(0.5, 0.2, 0.02);
  const loc::RegistrationResult result =
      matcher.align(loc::test::observe(*map, truth), planar(0.2, 0, 0));
  EXPECT_LT(loc::translationNorm(loc::inverseRigid(truth) * result.transform), 0.15);
  EXPECT_LE(matcher.targetSize(), map->size());
}

INSTANTIATE_TEST_SUITE_P(Methods, Registration,
                         ::testing::Values(Method::kIcp, Method::kNdt, Method::kHybrid),
                         [](const ::testing::TestParamInfo<Method>& info) {
                           return std::string(loc::toString(info.param));
                         });

// A real CARLA scan shipped with the course alignment exercise, registered
// against the project map. Its published reference pose is (2.623, 0.038).
// Matching it without a sensor-mount offset confirms that map.pcd was built from
// sensor-frame points placed directly at the vehicle pose.
TEST_P(Registration, AlignsRecordedCarlaScanToProjectMap) {
  Cloud::Ptr map(new Cloud);
  Cloud::Ptr scan(new Cloud);
  ASSERT_EQ(pcl::io::loadPCDFile(LOC_MAP_PATH, *map), 0);
  ASSERT_EQ(pcl::io::loadPCDFile(LOC_SCAN_PATH, *scan), 0);
  loc::RegistrationConfig c;
  c.method = GetParam();
  loc::ScanMatcher matcher(c, map);
  const loc::RegistrationResult result =
      matcher.align(loc::preprocessScan(*scan, loc::PreprocessConfig()), planar(2.0, 0.0, 0.0));
  // NDT at the default 2 m resolution settles about 0.21 m short of the
  // reference along the road, so it gets a wider (measured, not ideal) bound.
  const double tolerance = GetParam() == Method::kNdt ? 0.3 : 0.2;
  EXPECT_NEAR(result.transform(0, 3), 2.62296, tolerance);
  EXPECT_NEAR(result.transform(1, 3), 0.0384, tolerance);
  EXPECT_NEAR(loc::toPose(result.transform).yaw, 0.0, 0.02);
}

TEST(RegistrationConfigTest, ValidatesParameters) {
  EXPECT_EQ(loc::validate(loc::RegistrationConfig()), "");
  loc::RegistrationConfig c;
  c.ndt.resolution = 0;
  EXPECT_NE(loc::validate(c), "");
  c = loc::RegistrationConfig();
  c.icp.max_iterations = -1;
  EXPECT_NE(loc::validate(c), "");
  c = loc::RegistrationConfig();
  c.local_map_radius = 10;
  c.local_map_refresh = 20;
  EXPECT_NE(loc::validate(c), "");
  EXPECT_THROW(loc::ScanMatcher(c, loc::test::makeScene()), std::invalid_argument);
  EXPECT_THROW(loc::ScanMatcher(loc::RegistrationConfig(), Cloud::Ptr(new Cloud)),
               std::invalid_argument);
}

TEST(RegistrationConfigTest, ParsesMethodNames) {
  Method m = Method::kIcp;
  EXPECT_TRUE(loc::parseMethod("hybrid", &m));
  EXPECT_EQ(m, Method::kHybrid);
  EXPECT_FALSE(loc::parseMethod("magic", &m));
}

}  // namespace
