#pragma once

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "common/point_def.h"
#include "common/wheel_odometry_options.h"
#include "core/lio/pointcloud_preprocess.h"
#include "core/system/sensor_dispatcher.h"
#include "lightning/srv/load_map.hpp"
#include "lightning/srv/set_initial_pose.hpp"
#include "livox_ros_driver2/msg/custom_msg.hpp"
#include "ros/ros_localization_visualization.h"
#include "ui/pangolin_window.h"

namespace lightning::loc {
class Localization;
}  // namespace lightning::loc

namespace lightning::ros {

class PosePublisher;

/// ROS 2 transport and lifecycle wrapper around the localization core.
class LocalizationNode final : public rclcpp::Node {
   public:
    explicit LocalizationNode(const std::string& config_path,
                              const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~LocalizationNode() override;

    bool Init();
    void Stop();

   private:
    bool LoadMap(const std::string& map_path, std::string& message);
    bool SetInitialPose(const geometry_msgs::msg::PoseStamped& pose, std::string& message);
    std::unique_ptr<sys::SensorDispatcher> CreateDispatcher(loc::Localization& localization);
    void StopDispatcher(sys::SensorDispatcher::StopMode mode);
    void RegisterOutputCallbacks(loc::Localization& localization);
    void ResetVisualization();
    std::optional<SE3> GetMapFromLocal();
    void PublishMap(const std::map<int, CloudPtr>& static_cloud,
                    const std::map<int, CloudPtr>& dynamic_cloud);
    void HandleInitialPose(geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message);
    void HandleImu(sensor_msgs::msg::Imu::ConstSharedPtr message);
    void HandlePointCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr message);
    void HandleLivox(livox_ros_driver2::msg::CustomMsg::ConstSharedPtr message);
    void HandleWheelOdometry(nav_msgs::msg::Odometry::ConstSharedPtr message);
    std::optional<std::uint64_t> GetDispatcherGeneration();
    void EnqueueScan(CloudPtr scan, std::uint64_t generation, double end_time = 0.0);

    std::string config_path_;
    std::string default_map_path_;
    std::mutex input_mutex_;
    std::uint64_t dispatcher_generation_ = 0;
    PointCloudPreprocess preprocess_;
    WheelOdometryOptions wheel_options_;
    SE3 imu_from_wheel_;
    std::unique_ptr<loc::Localization> localization_;
    std::unique_ptr<sys::SensorDispatcher> sensor_dispatcher_;
    std::shared_ptr<ui::PangolinWindow> ui_;
    std::shared_ptr<RosLocalizationVisualization> visualization_;
    std::unique_ptr<PosePublisher> pose_publisher_;
    std::mutex map_correction_mutex_;
    std::optional<SE3> map_from_local_;

    rclcpp::CallbackGroup::SharedPtr imu_callback_group_;
    rclcpp::CallbackGroup::SharedPtr lidar_callback_group_;
    rclcpp::CallbackGroup::SharedPtr wheel_odometry_callback_group_;
    rclcpp::CallbackGroup::SharedPtr control_callback_group_;
    rclcpp::Service<srv::LoadMap>::SharedPtr load_map_service_;
    rclcpp::Service<srv::SetInitialPose>::SharedPtr initial_pose_service_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr livox_subscription_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_odometry_subscription_;
};

}  // namespace lightning::ros
