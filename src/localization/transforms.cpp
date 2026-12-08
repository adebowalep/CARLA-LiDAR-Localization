#include "localization/transforms.h"

#include <Eigen/SVD>
#include <cmath>

namespace loc {

Eigen::Matrix4d toMatrix(const Pose6& pose) {
  const Eigen::Matrix3d rotation = (Eigen::AngleAxisd(pose.yaw, Eigen::Vector3d::UnitZ()) *
                                    Eigen::AngleAxisd(pose.pitch, Eigen::Vector3d::UnitY()) *
                                    Eigen::AngleAxisd(pose.roll, Eigen::Vector3d::UnitX()))
                                       .toRotationMatrix();
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) = rotation;
  transform.block<3, 1>(0, 3) = Eigen::Vector3d(pose.x, pose.y, pose.z);
  return transform;
}

Pose6 toPose(const Eigen::Matrix4d& m) {
  Pose6 pose;
  pose.x = m(0, 3);
  pose.y = m(1, 3);
  pose.z = m(2, 3);
  pose.yaw = std::atan2(m(1, 0), m(0, 0));
  pose.pitch = std::atan2(-m(2, 0), std::hypot(m(2, 1), m(2, 2)));
  pose.roll = std::atan2(m(2, 1), m(2, 2));
  return pose;
}

Eigen::Matrix4d inverseRigid(const Eigen::Matrix4d& transform) {
  const Eigen::Matrix3d rotation_t = transform.block<3, 3>(0, 0).transpose();
  Eigen::Matrix4d inverse = Eigen::Matrix4d::Identity();
  inverse.block<3, 3>(0, 0) = rotation_t;
  inverse.block<3, 1>(0, 3) = -rotation_t * transform.block<3, 1>(0, 3);
  return inverse;
}

bool isRigidTransform(const Eigen::Matrix4d& transform, double tolerance) {
  if (!transform.allFinite()) return false;
  const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
  const bool orthonormal =
      (rotation * rotation.transpose() - Eigen::Matrix3d::Identity()).norm() < tolerance;
  const bool right_handed = std::abs(rotation.determinant() - 1.0) < tolerance;
  const bool homogeneous = (transform.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() < tolerance;
  return orthonormal && right_handed && homogeneous;
}

Eigen::Matrix4d orthonormalized(const Eigen::Matrix4d& transform) {
  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(transform.block<3, 3>(0, 0),
                                              Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d u = svd.matrixU();
  if ((u * svd.matrixV().transpose()).determinant() < 0) u.col(2) *= -1.0;
  Eigen::Matrix4d result = Eigen::Matrix4d::Identity();
  result.block<3, 3>(0, 0) = u * svd.matrixV().transpose();
  result.block<3, 1>(0, 3) = transform.block<3, 1>(0, 3);
  return result;
}

double translationNorm(const Eigen::Matrix4d& transform) {
  return transform.block<3, 1>(0, 3).norm();
}

double rotationAngle(const Eigen::Matrix4d& transform) {
  return std::abs(Eigen::AngleAxisd(Eigen::Matrix3d(transform.block<3, 3>(0, 0))).angle());
}

Eigen::Matrix4d scaleMotion(const Eigen::Matrix4d& motion, double factor) {
  const Eigen::AngleAxisd rotation(Eigen::Matrix3d(motion.block<3, 3>(0, 0)));
  Eigen::Matrix4d scaled = Eigen::Matrix4d::Identity();
  scaled.block<3, 3>(0, 0) =
      Eigen::AngleAxisd(rotation.angle() * factor, rotation.axis()).toRotationMatrix();
  scaled.block<3, 1>(0, 3) = motion.block<3, 1>(0, 3) * factor;
  return scaled;
}

}  // namespace loc
