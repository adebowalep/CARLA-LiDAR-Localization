#include <gtest/gtest.h>

#include "fixtures.h"
#include "localization/motion_predictor.h"

namespace {

using loc::test::planar;

TEST(MotionPredictor, HoldsPoseWithoutVelocity) {
  loc::MotionPredictor predictor;
  predictor.reset(planar(1, 2, 0.3), 0.0);
  EXPECT_TRUE(predictor.predict(1.0).isApprox(planar(1, 2, 0.3), 1e-9));
}

TEST(MotionPredictor, ExtrapolatesInTheBodyFrame) {
  loc::MotionPredictor predictor;
  const double quarter = M_PI / 2;
  predictor.reset(planar(0, 0, quarter), 0.0);
  predictor.correct(planar(0, 1, quarter), 0.1);  // 10 m/s along +y
  const Eigen::Matrix4d next = predictor.predict(0.3);
  EXPECT_NEAR(next(0, 3), 0.0, 1e-9);
  EXPECT_NEAR(next(1, 3), 3.0, 1e-9);
}

TEST(MotionPredictor, FollowsTurns) {
  loc::MotionPredictor predictor;
  predictor.reset(planar(0, 0, 0), 0.0);
  predictor.correct(planar(0, 0, 0.1), 0.1);
  EXPECT_NEAR(loc::toPose(predictor.predict(0.2)).yaw, 0.2, 1e-9);
}

TEST(MotionPredictor, LimitsExtrapolation) {
  loc::MotionPredictor predictor(true, 0.5);
  predictor.reset(planar(0, 0, 0), 0.0);
  predictor.correct(planar(1, 0, 0), 0.1);
  EXPECT_NEAR(predictor.predict(100.0)(0, 3), 6.0, 1e-9);
  EXPECT_NEAR(predictor.predict(0.0)(0, 3), 1.0, 1e-9);  // never extrapolates backwards
}

TEST(MotionPredictor, IgnoresRepeatedTimestampsAndCanBeDisabled) {
  loc::MotionPredictor predictor;
  predictor.reset(planar(0, 0, 0), 0.0);
  predictor.correct(planar(1, 0, 0), 0.0);
  EXPECT_NEAR(predictor.predict(1.0)(0, 3), 1.0, 1e-9);
  loc::MotionPredictor disabled(false);
  disabled.reset(planar(0, 0, 0), 0.0);
  disabled.correct(planar(1, 0, 0), 0.1);
  EXPECT_NEAR(disabled.predict(0.2)(0, 3), 1.0, 1e-9);
}

}  // namespace
