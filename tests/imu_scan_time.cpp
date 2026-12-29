#include "core/lio/aa-fasterlio/imu_processing.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <iostream>
#include <memory>

#include "common/options.h"

namespace {
using namespace lightning;

IMUPtr Sample(double time, double yaw_rate) {
  auto imu = std::make_shared<IMU>();
  imu->timestamp = time;
  imu->angular_velocity.z() = yaw_rate;
  imu->linear_acceleration.z() = G_m_s2;
  return imu;
}

CloudPtr Scan(std::initializer_list<double> offsets) {
  auto cloud = std::make_shared<PointCloudType>();
  for (double offset : offsets) {
    PointType point;
    point.getVector4fMap() << 10, 0, 0, 1;
    point.intensity = 0.0f;
    point.time = offset;
    cloud->push_back(point);
  }
  return cloud;
}

bool CheckDeskew(bool wheel) {
  ImuProcess proc;
  ESKF kf;
  CloudPtr output;
  proc.SetAccCov(Vec3d::Constant(0.1));
  proc.SetGyrCov(Vec3d::Constant(0.1));
  proc.SetUseIMUFilter(false);
  auto process = [&](MeasureGroup& group) {
    if (wheel) {
      proc.ProcessWithWheelOdometry(group, kf, output, false);
    } else {
      proc.Process(group, kf, output);
    }
  };

  MeasureGroup init;
  init.lidar_end_time_ = 1.0;
  for (int i = -20; i <= 0; ++i) {
    init.imu_.push_back(Sample(1.0 + i * 0.005, 0.0));
  }
  process(init);

  MeasureGroup first;
  first.scan_ = Scan({});
  first.lidar_begin_time_ = 1.0;
  first.lidar_end_time_ = 1.1;
  for (int i = 1; i <= 10; ++i) {
    first.imu_.push_back(Sample(1.0 + i * 0.01, 1.0));
  }
  process(first);

  // The preceding state is 5 ms before this scan. The last IMU is 5 ms
  // before its end. Check points at the start, between samples and at the end.
  MeasureGroup scan;
  scan.lidar_begin_time_ = 1.105;
  scan.lidar_end_time_ = 1.125;
  scan.imu_ = {Sample(1.110, 1.0), Sample(1.120, 1.0)};
  scan.scan_ = Scan({0.0, 0.001, 0.005, 0.018, 0.020});
  process(scan);
  if (!output || output->size() != 5 ||
      std::abs(proc.GetLastPropagationTime() - scan.lidar_end_time_) > 1e-9) {
    return false;
  }
  double max_error = 0.0;
  for (const auto& point : *output) {
    const double angle = point.time - 0.020;
    max_error = std::max(max_error, std::hypot(point.x - 10 * std::cos(angle),
                                               point.y - 10 * std::sin(angle)));
  }
  std::cout << "wheel=" << wheel << " max_error_m=" << max_error << '\n';

  // Consecutive Livox scans can overlap. The first point precedes the
  // trajectory by 0.4 ms, while both later points are covered.
  MeasureGroup overlap;
  overlap.lidar_begin_time_ = 1.1246;
  overlap.lidar_end_time_ = 1.140;
  overlap.imu_ = {Sample(1.130, 1.0), Sample(1.140, 1.0)};
  overlap.scan_ = Scan({0.0, 0.0005, 0.0154});
  process(overlap);
  std::cout << "overlap points=" << output->size() << '\n';
  if (output->size() != 2 || output->front().time != 0.0005) return false;
  if (wheel) return max_error < 1e-5;

  // A future IMU supplied directly to Process must not cause a second advance.
  MeasureGroup future;
  future.scan_ = Scan({});
  future.lidar_begin_time_ = 1.140;
  future.lidar_end_time_ = 1.155;
  future.imu_ = {Sample(1.145, 1.0), Sample(1.160, 1.0)};
  process(future);
  std::cout << "state time=" << kf.GetX().timestamp_ << '\n';
  return std::abs(kf.GetX().timestamp_ - 1.160) <= 1e-9 && max_error < 1e-5;
}
}  // namespace

int main() {
  const bool with_wheel = CheckDeskew(true);
  const bool without_wheel = CheckDeskew(false);
  return with_wheel && without_wheel ? 0 : 1;
}
