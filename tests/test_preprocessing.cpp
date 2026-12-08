#include <gtest/gtest.h>

#include <limits>

#include "fixtures.h"
#include "localization/preprocessing.h"

namespace {

using loc::Cloud;
using loc::PointType;

TEST(Preprocessing, DropsNonFiniteAndOutOfRangePoints) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  Cloud scan;
  scan.push_back(PointType(5, 0, 0));
  scan.push_back(PointType(nan, 0, 0));
  scan.push_back(PointType(0, inf, 0));
  scan.push_back(PointType(1, 0, 0));    // too close
  scan.push_back(PointType(100, 0, 0));  // too far
  loc::PreprocessConfig config;
  config.voxel_size = 0.0;
  config.min_range = 2.0;
  config.max_range = 50.0;
  const Cloud::Ptr out = loc::preprocessScan(scan, config);
  ASSERT_EQ(out->size(), 1u);
  EXPECT_FLOAT_EQ(out->front().x, 5.0f);
}

TEST(Preprocessing, VoxelGridReducesDensityButKeepsExtent) {
  const Cloud::Ptr scene = loc::test::makeScene();
  loc::PreprocessConfig config;
  config.voxel_size = 1.0;
  const Cloud::Ptr coarse = loc::preprocessScan(*scene, config);
  config.voxel_size = 0.25;
  const Cloud::Ptr fine = loc::preprocessScan(*scene, config);
  EXPECT_LT(coarse->size(), fine->size());
  EXPECT_LT(fine->size(), scene->size());
  EXPECT_GT(loc::minimumSpread(*coarse), 0.5);
}

TEST(Preprocessing, EmptyInputGivesEmptyOutput) {
  const Cloud::Ptr out = loc::preprocessScan(Cloud(), loc::PreprocessConfig());
  ASSERT_TRUE(static_cast<bool>(out));
  EXPECT_TRUE(out->empty());
}

TEST(Preprocessing, GroundRemovalIsOptIn) {
  Cloud scan;
  scan.push_back(PointType(5, 0, -1.9f));
  scan.push_back(PointType(5, 0, 0.5f));
  loc::PreprocessConfig config;
  EXPECT_EQ(loc::preprocessScan(scan, config)->size(), 2u);
  config.remove_ground = true;
  EXPECT_EQ(loc::preprocessScan(scan, config)->size(), 1u);
}

TEST(Preprocessing, SensorAxesAreFlippedThenRotated) {
  Cloud scan;
  scan.push_back(PointType(1, 2, 3));
  const Cloud same = loc::toVehicleAxes(scan, {});
  EXPECT_FLOAT_EQ(same[0].x, 1);
  EXPECT_FLOAT_EQ(same[0].y, 2);
  const Cloud turned = loc::toVehicleAxes(scan, {90.0, true, true});
  EXPECT_NEAR(turned[0].x, 2, 1e-5);
  EXPECT_NEAR(turned[0].y, 1, 1e-5);
  EXPECT_FLOAT_EQ(turned[0].z, -3);
}

TEST(Preprocessing, SpreadDetectsPlanarClouds) {
  std::mt19937 random(1);
  Cloud plane;
  loc::test::addPatch(&plane, &random, {0, 0, 0}, {10, 0, 0}, {0, 10, 0}, 500);
  EXPECT_LT(loc::minimumSpread(plane), 1e-3);
  EXPECT_EQ(loc::minimumSpread(Cloud()), 0.0);
}

}  // namespace
