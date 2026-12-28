// Copyright 2026

#ifndef LIGHTNING_ROS_POSE_PUBLISHER_H_
#define LIGHTNING_ROS_POSE_PUBLISHER_H_

#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include "common/eigen_types.h"
#include "core/lio/lio_result.h"

namespace YAML {
class Node;
}

namespace lightning::ros {

// Publishes Cartographer-style TF and independent LIO body odometry.
// Chassis TF uses its original ROS timestamp, without a wheel time offset.
class PosePublisher {
 public:
  struct Options {
    bool publish_tf = true;
    bool provide_odom_frame = false;
    std::string odom_frame = "odom";
    std::string published_frame = "imu_frame";
  };

  PosePublisher(const rclcpp::Node::SharedPtr& node, Options options,
                std::optional<SE3> imu_from_wheel,
                rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry =
                    nullptr);

  bool RequiresLocalPose() const { return options_.provide_odom_frame; }

  // Both IMU poses refer to timestamp when inserting an odom frame.
  void PublishPose(double timestamp, const SE3& map_from_imu,
                   const SE3& local_from_imu);
  void PublishOdometry(const LIOState& state, const SE3& map_from_imu);
  void Reset();

 private:
  struct TimedPose {
    rclcpp::Time stamp;
    SE3 pose;
  };

  struct PendingPose {
    rclcpp::Time stamp;
    SE3 parent_from_wheel;
    SE3 map_from_local;
  };

  SE3 GetBodyPose(const SE3& map_from_imu, const SE3& local_from_imu) const;
  void HandleOdometryTf(tf2_msgs::msg::TFMessage::ConstSharedPtr message);
  void AddOdometryPose(const rclcpp::Time& stamp, const SE3& odom_from_wheel);
  // Called with mutex_ held. Interpolate at the wheel center before moving
  // to the published frame, preserving rotation of the installation lever arm.
  void PublishPendingPose();
  void PublishTransforms(const rclcpp::Time& stamp,
                         const SE3& parent_from_published,
                         const SE3& map_from_local);

  const Options options_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr odom_tf_subscription_;
  const std::optional<SE3> imu_from_wheel_;
  std::mutex mutex_;
  std::deque<TimedPose> odom_poses_;  // T_OB, bounded to two seconds at 100 Hz.
  std::deque<PendingPose> pending_poses_;  // Two seconds at 200 Hz.
  std::optional<rclcpp::Time> last_published_time_;
};

bool ParsePoseOptions(const YAML::Node& yaml, PosePublisher::Options* options);

}  // namespace lightning::ros

#endif  // LIGHTNING_ROS_POSE_PUBLISHER_H_
