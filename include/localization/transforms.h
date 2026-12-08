// Rigid-body (SE(3)) helpers.
//
// Naming convention: T_a_b maps coordinates expressed in frame b into frame a,
// so p_a = T_a_b * p_b and T_a_c = T_a_b * T_b_c.
#pragma once

#include <Eigen/Geometry>

namespace loc {

// Position in metres, angles in radians, applied as Rz(yaw) * Ry(pitch) * Rx(roll).
struct Pose6 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
  double pitch = 0.0;
  double roll = 0.0;
};

Eigen::Matrix4d toMatrix(const Pose6& pose);
Pose6 toPose(const Eigen::Matrix4d& transform);

// Inverse of a rigid transform, using the transpose of the rotation block.
Eigen::Matrix4d inverseRigid(const Eigen::Matrix4d& transform);

// True when the matrix is finite, has an orthonormal right-handed rotation and
// a [0 0 0 1] bottom row.
bool isRigidTransform(const Eigen::Matrix4d& transform, double tolerance = 1e-3);

// Projects the rotation block back onto SO(3) to stop round-off accumulating.
Eigen::Matrix4d orthonormalized(const Eigen::Matrix4d& transform);

double translationNorm(const Eigen::Matrix4d& transform);
double rotationAngle(const Eigen::Matrix4d& transform);

// Scales a relative motion: translation and rotation angle are both multiplied.
Eigen::Matrix4d scaleMotion(const Eigen::Matrix4d& motion, double factor);

}  // namespace loc
