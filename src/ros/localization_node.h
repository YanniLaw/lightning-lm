#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <memory>
#include <string>

#include "common/point_def.h"
#include "core/lio/pointcloud_preprocess.h"
#include "livox_ros_driver2/msg/custom_msg.hpp"
#include "ros/ros_localization_visualization.h"
#include "ui/pangolin_window.h"

namespace lightning::loc {
class Localization;
}  // namespace lightning::loc

namespace lightning::sys {
class SensorDispatcher;
}  // namespace lightning::sys

namespace lightning::ros {

/// ROS 2 transport and lifecycle wrapper around the localization core.
class LocalizationNode final : public rclcpp::Node {
   public:
    explicit LocalizationNode(const std::string& config_path,
                              const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~LocalizationNode() override;

    bool Init();
    void Stop();

   private:
    void HandleImu(sensor_msgs::msg::Imu::ConstSharedPtr message);
    void HandlePointCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr message);
    void HandleLivox(livox_ros_driver2::msg::CustomMsg::ConstSharedPtr message);
    void EnqueueScan(CloudPtr scan);

    std::string config_path_;
    PointCloudPreprocess preprocess_;
    std::unique_ptr<loc::Localization> localization_;
    std::unique_ptr<sys::SensorDispatcher> sensor_dispatcher_;
    std::shared_ptr<ui::PangolinWindow> ui_;
    std::shared_ptr<RosLocalizationVisualization> visualization_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    rclcpp::CallbackGroup::SharedPtr imu_callback_group_;
    rclcpp::CallbackGroup::SharedPtr lidar_callback_group_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr livox_subscription_;
};

}  // namespace lightning::ros
