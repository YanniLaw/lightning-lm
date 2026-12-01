// Copyright 2026

#ifndef SRC_CORE_OPTIMIZATION_GTSAM_FACTORS_H_
#define SRC_CORE_OPTIMIZATION_GTSAM_FACTORS_H_

#include <boost/optional.hpp>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

namespace lightning {

// Uses the pose graph's [translation, quaternion vector] residual convention.
class GtsamRelativePoseFactor final
    : public gtsam::NoiseModelFactor2<gtsam::Pose3, gtsam::Pose3> {
 public:
  GtsamRelativePoseFactor(gtsam::Key from, gtsam::Key to,
                          const gtsam::Pose3& measurement,
                          const gtsam::SharedNoiseModel& noise);

  gtsam::Vector evaluateError(
      const gtsam::Pose3& from, const gtsam::Pose3& to,
      boost::optional<gtsam::Matrix&> from_derivative = boost::none,
      boost::optional<gtsam::Matrix&> to_derivative = boost::none) const override;

 private:
  gtsam::Pose3 inverse_measurement_;
};

class GtsamHeightFactor final : public gtsam::NoiseModelFactor1<gtsam::Pose3> {
 public:
  GtsamHeightFactor(gtsam::Key key, double height,
                    const gtsam::SharedNoiseModel& noise);

  gtsam::Vector evaluateError(
      const gtsam::Pose3& pose,
      boost::optional<gtsam::Matrix&> derivative = boost::none) const override;

 private:
  double height_;
};

}  // namespace lightning

#endif  // SRC_CORE_OPTIMIZATION_GTSAM_FACTORS_H_
