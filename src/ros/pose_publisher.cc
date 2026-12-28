// Copyright 2026

#include "ros/pose_publisher.h"

#include <glog/logging.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "ros/ros_conversions.h"

namespace lightning::ros {
namespace {

geometry_msgs::msg::TransformStamped MakeTransform(
    const rclcpp::Time& stamp, const SE3& pose, const std::string& parent,
    const std::string& child) {
  geometry_msgs::msg::TransformStamped message;
  message.header.stamp = stamp;
  message.header.frame_id = parent;
  message.child_frame_id = child;
  const auto& translation = pose.translation();
  const auto quaternion = pose.unit_quaternion();
  message.transform.translation.x = translation.x();
  message.transform.translation.y = translation.y();
  message.transform.translation.z = translation.z();
  message.transform.rotation.x = quaternion.x();
  message.transform.rotation.y = quaternion.y();
  message.transform.rotation.z = quaternion.z();
  message.transform.rotation.w = quaternion.w();
  return message;
}

}  // namespace

bool ParsePoseOptions(const YAML::Node& yaml, PosePublisher::Options* options) {
  const auto system = yaml["system"];
  if (system && system["pub_tf"]) {
    options->publish_tf = system["pub_tf"].as<bool>();
  }
  if (system && system["provide_odom_frame"]) {
    options->provide_odom_frame = system["provide_odom_frame"].as<bool>();
  }
  if (system && system["odom_frame"]) {
    options->odom_frame = system["odom_frame"].as<std::string>();
  }
  if (system && system["published_frame"]) {
    options->published_frame = system["published_frame"].as<std::string>();
  }
  if (options->published_frame != "imu_frame" &&
      options->published_frame != "center_of_rotation_link" &&
      options->published_frame != "odom") {
    LOG(ERROR) << "published_frame must be imu_frame, "
                  "center_of_rotation_link or odom";
    return false;
  }
  if (options->provide_odom_frame &&
      (options->odom_frame.empty() || options->odom_frame == "map" ||
       options->odom_frame == "imu_frame" ||
       options->odom_frame == "center_of_rotation_link" ||
       options->odom_frame == options->published_frame)) {
    LOG(ERROR) << "provided odom_frame must differ from map and body "
                  "frames and published_frame";
    return false;
  }
  const bool needs_wheel_frame = options->published_frame != "imu_frame";
  if (needs_wheel_frame &&
      (!yaml["wheel_odometry"] ||
       !yaml["wheel_odometry"]["extrinsic_T"] ||
       !yaml["wheel_odometry"]["extrinsic_R"])) {
    LOG(ERROR) << "wheel_odometry.extrinsic_T/R are required for "
               << options->published_frame << " output";
    return false;
  }
  return true;
}

PosePublisher::PosePublisher(
    const rclcpp::Node::SharedPtr& node, Options options,
    std::optional<SE3> imu_from_wheel,
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry)
    : options_(std::move(options)),
      odometry_publisher_(std::move(odometry)),
      imu_from_wheel_(std::move(imu_from_wheel)) {
  if (!options_.publish_tf) return;

  broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node);
  if (options_.published_frame != "imu_frame") {
    static_broadcaster_ =
        std::make_unique<tf2_ros::StaticTransformBroadcaster>(node);
    static_broadcaster_->sendTransform(MakeTransform(
        node->now(), imu_from_wheel_->inverse(), "center_of_rotation_link",
        "imu_frame"));
  }
  if (options_.published_frame == "odom") {
    odom_tf_subscription_ =
        node->create_subscription<tf2_msgs::msg::TFMessage>(
            "/tf", rclcpp::QoS(100),
            [this](tf2_msgs::msg::TFMessage::ConstSharedPtr message) {
              HandleOdometryTf(std::move(message));
            });
  }
}

void PosePublisher::Reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  odom_poses_.clear();
  pending_poses_.clear();
  last_published_time_.reset();
}

void PosePublisher::HandleOdometryTf(
    tf2_msgs::msg::TFMessage::ConstSharedPtr message) {
  for (const auto& transform : message->transforms) {
    if (transform.header.frame_id != "odom" ||
        transform.child_frame_id != "center_of_rotation_link") {
      continue;
    }
    const auto& translation = transform.transform.translation;
    const auto& rotation = transform.transform.rotation;
    const Vec3d position(translation.x, translation.y, translation.z);
    const Quatd orientation(rotation.w, rotation.x, rotation.y, rotation.z);
    // Sophus normalizes the quaternion and aborts on a near-zero norm.
    const double norm = orientation.norm();
    if (transform.header.stamp.sec < 0 || !position.allFinite() ||
        !std::isfinite(norm) ||
        norm < Sophus::Constants<double>::epsilon()) {
      LOG_FIRST_N(WARNING, 1)
          << "Ignoring invalid odom -> center_of_rotation_link TF";
      continue;
    }
    AddOdometryPose(transform.header.stamp, SE3(orientation, position));
  }
}

void PosePublisher::AddOdometryPose(const rclcpp::Time& stamp,
                                    const SE3& odom_from_wheel) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!odom_poses_.empty() && stamp <= odom_poses_.back().stamp) return;

  odom_poses_.push_back({stamp, odom_from_wheel});
  constexpr std::size_t kMaxOdomPoses = 200;
  while (odom_poses_.size() > kMaxOdomPoses) odom_poses_.pop_front();
  PublishPendingPose();
}

SE3 PosePublisher::GetBodyPose(const SE3& map_from_imu,
                               const SE3& local_from_imu) const {
  const SE3& parent_from_imu =
      options_.provide_odom_frame ? local_from_imu : map_from_imu;
  return options_.published_frame == "imu_frame"
             ? parent_from_imu
             : parent_from_imu * *imu_from_wheel_;
}

void PosePublisher::PublishPose(double timestamp, const SE3& map_from_imu,
                                const SE3& local_from_imu) {
  if (!broadcaster_) return;
  // Interpolate at the exact stamp that TF consumers will see.
  const rclcpp::Time stamp(ToRosTime(timestamp));
  std::lock_guard<std::mutex> lock(mutex_);
  if (last_published_time_ && stamp <= *last_published_time_) return;

  const SE3 parent_from_body = GetBodyPose(map_from_imu, local_from_imu);
  const SE3 map_from_local = options_.provide_odom_frame
                                 ? map_from_imu * local_from_imu.inverse()
                                 : SE3();
  if (options_.published_frame != "odom") {
    PublishTransforms(stamp, parent_from_body, map_from_local);
    return;
  }

  if (!pending_poses_.empty()) {
    if (stamp < pending_poses_.back().stamp) return;
    if (stamp == pending_poses_.back().stamp) pending_poses_.pop_back();
  }
  constexpr std::size_t kMaxPendingPoses = 400;
  pending_poses_.push_back({stamp, parent_from_body, map_from_local});
  if (pending_poses_.size() > kMaxPendingPoses) pending_poses_.pop_front();
  PublishPendingPose();
}

void PosePublisher::PublishPendingPose() {
  if (odom_poses_.empty()) return;

  // Publish only the newest covered pose, keeping later poses for the next TF.
  const auto& latest = odom_poses_.back().stamp;
  while (pending_poses_.size() > 1 && pending_poses_[1].stamp <= latest) {
    pending_poses_.pop_front();
  }
  if (pending_poses_.empty() || pending_poses_.front().stamp > latest) return;
  const auto& pending = pending_poses_.front();
  const auto& stamp = pending.stamp;
  if (stamp < odom_poses_.front().stamp) {
    pending_poses_.pop_front();
    return;
  }

  // Keep the left interpolation endpoint and discard older samples.
  while (odom_poses_.size() > 1 && odom_poses_[1].stamp <= stamp) {
    odom_poses_.pop_front();
  }
  const auto& left = odom_poses_.front();
  SE3 odom_from_wheel = left.pose;
  if (stamp > left.stamp) {
    const auto& right = odom_poses_[1];
    const double alpha =
        (stamp - left.stamp).seconds() / (right.stamp - left.stamp).seconds();
    odom_from_wheel = SE3(
        left.pose.unit_quaternion().slerp(alpha, right.pose.unit_quaternion()),
        (1.0 - alpha) * left.pose.translation() +
            alpha * right.pose.translation());
  }
  const SE3 parent_from_odom =
      pending.parent_from_wheel * odom_from_wheel.inverse();
  PublishTransforms(stamp, parent_from_odom, pending.map_from_local);
  pending_poses_.pop_front();
}

void PosePublisher::PublishTransforms(
    const rclcpp::Time& stamp, const SE3& parent_from_published,
    const SE3& map_from_local) {
  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  if (options_.provide_odom_frame) {
    transforms.push_back(
        MakeTransform(stamp, map_from_local, "map", options_.odom_frame));
  }
  transforms.push_back(MakeTransform(
      stamp, parent_from_published,
      options_.provide_odom_frame ? options_.odom_frame : "map",
      options_.published_frame));
  broadcaster_->sendTransform(transforms);
  last_published_time_ = stamp;
}

void PosePublisher::PublishOdometry(const LIOState& state,
                                    const SE3& map_from_imu) {
  if (!odometry_publisher_) return;
  const SE3 parent_from_body = GetBodyPose(map_from_imu, state.pose);
  nav_msgs::msg::Odometry message;
  message.header.stamp = ToRosTime(state.timestamp);
  message.header.frame_id =
      options_.provide_odom_frame ? options_.odom_frame : "map";
  message.child_frame_id = options_.published_frame == "imu_frame"
                               ? "imu_frame"
                               : "center_of_rotation_link";
  const auto& position = parent_from_body.translation();
  const auto orientation = parent_from_body.unit_quaternion();
  message.pose.pose.position.x = position.x();
  message.pose.pose.position.y = position.y();
  message.pose.pose.position.z = position.z();
  message.pose.pose.orientation.x = orientation.x();
  message.pose.pose.orientation.y = orientation.y();
  message.pose.pose.orientation.z = orientation.z();
  message.pose.pose.orientation.w = orientation.w();
  Vec3d angular_velocity = state.angular_velocity.value_or(Vec3d::Zero());
  if (state.velocity) {
    Vec3d velocity = state.pose.so3().inverse() * *state.velocity;
    if (options_.published_frame != "imu_frame") {
      // Move the velocity origin from the IMU to the wheel center, then
      // express it in wheel axes. T_IB.translation() is the lever arm in I.
      velocity = imu_from_wheel_->so3().inverse() *
                 (velocity + angular_velocity.cross(
                                 imu_from_wheel_->translation()));
    }
    message.twist.twist.linear.x = velocity.x();
    message.twist.twist.linear.y = velocity.y();
    message.twist.twist.linear.z = velocity.z();
  }
  if (state.angular_velocity) {
    if (options_.published_frame != "imu_frame") {
      angular_velocity = imu_from_wheel_->so3().inverse() * angular_velocity;
    }
    message.twist.twist.angular.x = angular_velocity.x();
    message.twist.twist.angular.y = angular_velocity.y();
    message.twist.twist.angular.z = angular_velocity.z();
  }
  odometry_publisher_->publish(message);
}

}  // namespace lightning::ros
