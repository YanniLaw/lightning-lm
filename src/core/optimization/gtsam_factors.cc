// Copyright 2026

#include "core/optimization/gtsam_factors.h"

namespace lightning {
namespace {

gtsam::Quaternion CanonicalQuaternion(const gtsam::Rot3& rotation) {
  gtsam::Quaternion quaternion = rotation.toQuaternion();
  bool negate = quaternion.w() < 0.0;
  if (quaternion.w() == 0.0) {
    Eigen::Index axis = 0;
    quaternion.vec().cwiseAbs().maxCoeff(&axis);
    negate = quaternion.vec()[axis] < 0.0;
  }
  if (negate) {
    quaternion.coeffs() *= -1.0;
  }
  return quaternion;
}

}  // namespace

GtsamRelativePoseFactor::GtsamRelativePoseFactor(
    gtsam::Key from, gtsam::Key to, const gtsam::Pose3& measurement,
    const gtsam::SharedNoiseModel& noise)
    : NoiseModelFactor2(noise, from, to),
      inverse_measurement_(measurement.inverse()) {}

gtsam::Vector GtsamRelativePoseFactor::evaluateError(
    const gtsam::Pose3& from, const gtsam::Pose3& to,
    boost::optional<gtsam::Matrix&> from_derivative,
    boost::optional<gtsam::Matrix&> to_derivative) const {
  gtsam::Matrix6 relative_from;
  const gtsam::Pose3 relative =
      from.between(to, from_derivative ? &relative_from : nullptr);
  const gtsam::Pose3 delta = inverse_measurement_.compose(relative);
  const gtsam::Quaternion rotation = CanonicalQuaternion(delta.rotation());

  if (from_derivative || to_derivative) {
    // Right perturbations place rotation first. Left composition by the fixed
    // inverse measurement preserves this perturbation of the relative pose.
    gtsam::Matrix6 residual_derivative = gtsam::Matrix6::Zero();
    residual_derivative.topRightCorner<3, 3>() = delta.rotation().matrix();
    residual_derivative.bottomLeftCorner<3, 3>() =
        0.5 * (rotation.w() * gtsam::Matrix3::Identity() +
               gtsam::skewSymmetric(rotation.vec()));
    if (from_derivative) {
      *from_derivative = residual_derivative * relative_from;
    }
    if (to_derivative) {
      *to_derivative = residual_derivative;
    }
  }

  gtsam::Vector6 residual;
  residual << delta.translation(), rotation.vec();
  return residual;
}

GtsamHeightFactor::GtsamHeightFactor(gtsam::Key key, double height,
                                     const gtsam::SharedNoiseModel& noise)
    : NoiseModelFactor1(noise, key), height_(height) {}

gtsam::Vector GtsamHeightFactor::evaluateError(
    const gtsam::Pose3& pose,
    boost::optional<gtsam::Matrix&> derivative) const {
  gtsam::Matrix36 translation_derivative;
  const double height =
      pose.translation(derivative ? &translation_derivative : nullptr).z();
  if (derivative) {
    *derivative = translation_derivative.row(2);
  }
  return gtsam::Vector1(height - height_);
}

}  // namespace lightning
