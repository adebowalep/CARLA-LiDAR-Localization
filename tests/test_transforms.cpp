#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "localization/transforms.h"

namespace {

loc::Pose6 samplePose() {
  loc::Pose6 p;
  p.x = 3.0;
  p.y = -2.0;
  p.z = 0.5;
  p.yaw = 1.2;
  p.pitch = -0.1;
  p.roll = 0.05;
  return p;
}

TEST(Transforms, PoseSurvivesMatrixRoundTrip) {
  const loc::Pose6 in = samplePose();
  const loc::Pose6 out = loc::toPose(loc::toMatrix(in));
  EXPECT_NEAR(out.x, in.x, 1e-9);
  EXPECT_NEAR(out.y, in.y, 1e-9);
  EXPECT_NEAR(out.z, in.z, 1e-9);
  EXPECT_NEAR(out.yaw, in.yaw, 1e-9);
  EXPECT_NEAR(out.pitch, in.pitch, 1e-9);
  EXPECT_NEAR(out.roll, in.roll, 1e-9);
}

TEST(Transforms, YawRotatesForwardAxisTowardsY) {
  loc::Pose6 p;
  p.x = 1.0;
  p.yaw = M_PI / 2;
  const Eigen::Vector4d point = loc::toMatrix(p) * Eigen::Vector4d(1, 0, 0, 1);
  EXPECT_NEAR(point.x(), 1.0, 1e-9);
  EXPECT_NEAR(point.y(), 1.0, 1e-9);
}

TEST(Transforms, InverseAndComposition) {
  const Eigen::Matrix4d a = loc::toMatrix(samplePose());
  EXPECT_TRUE((a * loc::inverseRigid(a)).isIdentity(1e-9));
  loc::Pose6 step;
  step.x = 1.0;
  const Eigen::Matrix4d b = a * loc::toMatrix(step);  // 1 m along a's x axis
  EXPECT_NEAR(loc::translationNorm(loc::inverseRigid(a) * b), 1.0, 1e-9);
  EXPECT_TRUE((loc::inverseRigid(a) * b).isApprox(loc::toMatrix(step), 1e-9));
}

TEST(Transforms, RejectsNonRigidMatrices) {
  Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
  EXPECT_TRUE(loc::isRigidTransform(m));
  m(0, 3) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(loc::isRigidTransform(m));
  m = Eigen::Matrix4d::Identity();
  m(0, 0) = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(loc::isRigidTransform(m));
  m = Eigen::Matrix4d::Identity();
  m(0, 0) = 2.0;  // scaled
  EXPECT_FALSE(loc::isRigidTransform(m));
  m = Eigen::Matrix4d::Identity();
  m(2, 2) = -1.0;  // reflection
  EXPECT_FALSE(loc::isRigidTransform(m));
}

TEST(Transforms, ScaleMotionScalesTranslationAndAngle) {
  loc::Pose6 p;
  p.x = 2.0;
  p.yaw = 0.4;
  const Eigen::Matrix4d half = loc::scaleMotion(loc::toMatrix(p), 0.5);
  EXPECT_NEAR(half(0, 3), 1.0, 1e-9);
  EXPECT_NEAR(loc::rotationAngle(half), 0.2, 1e-9);
}

}  // namespace
