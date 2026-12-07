#include "ros/slam_node.h"

#include <glog/logging.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <filesystem>
#include <mutex>
#include <optional>
#include <utility>

#include "core/maps/keyframe_map.h"
#include "io/wheel_odometry_options.h"
#include "lightning/srv/save_map.hpp"
#include "ros/ros_visualization.h"
#include "ros/sensor_bridge.h"
#include "ros/slam_pose_publisher.h"
#include "utils/tic_toc.h"
#include "utils/timer.h"

namespace lightning::ros {
namespace {

bool ParsePoseOptions(const YAML::Node& yaml,
                      SlamPosePublisher::Options* options) {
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

}  // namespace

SlamNode::SlamNode(const std::string& config_path, const rclcpp::NodeOptions& options)
    : rclcpp::Node("lightning_slam", options), config_path_(config_path) {}

SlamNode::~SlamNode() { Stop(); }

bool SlamNode::Init() {
    YAML::Node yaml;
    SlamPosePublisher::Options pose_options;
    try {
        yaml = YAML::LoadFile(config_path_);
        if (!preprocess_.Init(yaml)) return false;
        std::string error;
        if (!ParseWheelOdometryOptions(yaml, wheel_options_, error)) {
          LOG(ERROR) << error;
          return false;
        }
        if (!ParsePoseOptions(yaml, &pose_options)) return false;
        if (wheel_options_.fusion_enabled ||
            pose_options.published_frame != "imu_frame") {
          imu_from_wheel_ = preprocess_.GetImuFromLidar() *
                            wheel_options_.lidar_from_wheel;
        }
    } catch (const std::exception& exception) {
        LOG(ERROR) << "failed to read config: " << exception.what();
        return false;
    }

    stopping_.store(false);

    SlamSystem::Options options;
    options.online_mode_ = true;
    system_ = std::make_shared<SlamSystem>(options);
    if (!system_->Init(config_path_)) {
        system_.reset();
        return false;
    }

    const bool with_ui = yaml["system"]["with_ui"] ? yaml["system"]["with_ui"].as<bool>() : false;
    if (with_ui) {
        LOG(INFO) << "slam with 3D UI";
        ui_ = std::make_shared<ui::PangolinWindow>();
        if (!ui_->Init()) {
            LOG(ERROR) << "failed to initialize Pangolin UI";
            ui_.reset();
            system_.reset();
            return false;
        }
        system_->SetNavStateCallback([this](const NavState& state) {
            if (ui_) {
                ui_->UpdateNavState(state);
            }
        });
        system_->SetScanCallback([this](const CloudPtr& cloud, const SE3& pose) {
            if (ui_) {
                ui_->UpdateScan(cloud, pose);
            }
        });
        system_->SetKeyframeCallback([this](const Keyframe::Ptr& keyframe) {
            if (ui_) {
                ui_->UpdateKF(keyframe);
            }
        });
    }

    const bool with_rviz = yaml["system"]["with_rviz"] && yaml["system"]["with_rviz"].as<bool>();
    std::optional<SE3> imu_from_wheel;
    if (pose_options.published_frame != "imu_frame") {
      imu_from_wheel = imu_from_wheel_;
    }
    pose_publisher_ = std::make_shared<SlamPosePublisher>(
        shared_from_this(), pose_options, imu_from_wheel);
    if (with_rviz) {
        const double publish_hz = yaml["system"]["rviz_local_map_publish_hz"]
                                      ? yaml["system"]["rviz_local_map_publish_hz"].as<double>()
                                      : 2.0;
        const std::size_t max_scans = yaml["system"]["rviz_local_map_max_scans"]
                                          ? yaml["system"]["rviz_local_map_max_scans"].as<std::size_t>()
                                          : 200;
        const double path_publish_hz = yaml["system"]["rviz_path_publish_hz"]
                                           ? yaml["system"]["rviz_path_publish_hz"].as<double>()
                                           : 10.0;
        visualization_ = std::make_shared<RosVisualization>(shared_from_this(), publish_hz,
                                                            max_scans, path_publish_hz);
        system_->SetLIODataCallback([this](const LIOData& data) {
            const SE3 map_from_local = GetMapFromLocal();
            if (pose_publisher_) {
                pose_publisher_->PublishPose(data.state, map_from_local);
            }
            if (visualization_) {
                visualization_->PublishLIOData(data, map_from_local);
            }
        }, [this](double timestamp) {
            return visualization_->ShouldPublishIvox(timestamp);
        });
        system_->SetGridMapCallback([this](GridMapDataPtr map) {
            if (visualization_) {
                visualization_->PublishGridMap(std::move(map));
            }
        });
    } else if (pose_publisher_) {
        system_->SetLIOPoseCallback([this](const LIOState& state) {
            pose_publisher_->PublishPose(state, GetMapFromLocal());
        });
    }
    if (pose_publisher_ || visualization_) {
        system_->SetPoseGraphDataCallback([this](PoseGraphDataPtr data) {
            if (!data) return;
            {
                std::lock_guard<std::mutex> lock(map_correction_mutex_);
                map_from_local_ = data->map_from_local;
            }
            if (visualization_) visualization_->SetPendingPoseGraph(std::move(data));
        });
    }

    const auto imu_topic = yaml["common"]["imu_topic"].as<std::string>();
    const auto cloud_topic = yaml["common"]["lidar_topic"].as<std::string>();
    const auto livox_topic = yaml["common"]["livox_lidar_topic"].as<std::string>();
    const rclcpp::QoS qos(10);
    rclcpp::SubscriptionOptions subscription_options;

    imu_callback_group_ =
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    subscription_options.callback_group = imu_callback_group_;
    imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, qos,
        [this](sensor_msgs::msg::Imu::ConstSharedPtr message) {
            HandleImu(std::move(message));
        },
        subscription_options);

    // Both LiDAR subscriptions use the same point cloud preprocessor.
    lidar_callback_group_ =
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    subscription_options.callback_group = lidar_callback_group_;
    cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        cloud_topic, qos,
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
            HandlePointCloud(std::move(message));
        },
        subscription_options);
    livox_subscription_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
        livox_topic, qos,
        [this](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr message) {
            HandleLivox(std::move(message));
        },
        subscription_options);

    if (wheel_options_.fusion_enabled) {
        const std::string wheel_odometry_topic = yaml["common"]["wheel_odom_topic"].as<std::string>();
        wheel_odometry_callback_group_ =
            create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        subscription_options.callback_group = wheel_odometry_callback_group_;
        wheel_odometry_subscription_ =
            create_subscription<nav_msgs::msg::Odometry>(
                wheel_odometry_topic, rclcpp::SensorDataQoS(),
                [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
                  HandleWheelOdometry(std::move(message));
                },
                subscription_options);
        LOG(INFO) << "wheel odometry input enabled on " << wheel_odometry_topic;
    }

    // Serialize map publishing and saving in their own group.
    map_callback_group_ =
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    save_map_service_ = create_service<srv::SaveMap>(
        "lightning/save_map",
        [this](const srv::SaveMap::Request::SharedPtr request,
               srv::SaveMap::Response::SharedPtr response) {
            const std::filesystem::path name(request->map_id);
            if (!system_ || name.empty() || name != name.filename() || name == "." || name == ".." ||
                request->map_id.find('\0') != std::string::npos) {
                LOG(WARNING) << "Cannot save map with requested name: " << name;
                response->response = static_cast<std::uint32_t>(SlamSystem::SaveMapResult::kFailed);
                return;
            }
            const auto target = std::filesystem::path("./data") / name;
            response->response = static_cast<std::uint32_t>(system_->SaveMap(target.string()));
        },
        rclcpp::ServicesQoS(), map_callback_group_);
    if (visualization_) {
        published_map_version_ = 0;
        global_map_timer_ = create_wall_timer(
            std::chrono::seconds(5), [this]() { PublishGlobalMapIfChanged(); },
            map_callback_group_);
    }

    system_->StartSLAM();
    LOG(INFO) << "SLAM ROS node has been created";
    return true;
}

void SlamNode::HandleImu(sensor_msgs::msg::Imu::ConstSharedPtr message) {
  if (stopping_.load() || !system_ || !message) {
    return;
  }
    IMUPtr imu;
    if (ToImuData(*message, imu)) {
        system_->ProcessIMU(imu);
    }
}

void SlamNode::HandlePointCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
  if (stopping_.load() || !system_ || !message) {
    return;
  }
    CloudPtr scan;
    if (preprocess_.Process(*message, scan)) {
      system_->ProcessLidar(scan);
    }
}

void SlamNode::HandleLivox(livox_ros_driver2::msg::CustomMsg::ConstSharedPtr message) {
  if (stopping_.load() || !system_ || !message) {
    return;
  }
  CloudPtr scan;
  const TicToc preprocess_timer;
  const bool has_scan = preprocess_.Process(*message, scan);
  Timer::RecordTime("Livox preprocessing", preprocess_timer.toc());
  if (has_scan) {
    system_->ProcessLidar(scan);
  }
}

void SlamNode::HandleWheelOdometry(nav_msgs::msg::Odometry::ConstSharedPtr message) {
  if (stopping_.load() || !system_ || !message) {
    return;
  }

  OdomPtr data;
  if (!ToOdom(*message, imu_from_wheel_, wheel_options_.wheel_time_offset, data)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Reject invalid wheel odometry");
    return;
  }
  if (!wheel_options_.fusion_enabled) return;
  const LIOInputStatus status = system_->ProcessWheelOdometry(data);
  if (status != LIOInputStatus::kAccepted) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Wheel odometry rejected: status=%d",
                         static_cast<int>(status));
  }
}

SE3 SlamNode::GetMapFromLocal() {
  std::lock_guard<std::mutex> lock(map_correction_mutex_);
  return map_from_local_;
}

void SlamNode::PublishGlobalMapIfChanged() {
  if (stopping_.load() || !visualization_->HasGlobalMapSubscribers()) {
    return;
  }

  const TicToc publish_timer;
  const auto snapshot =
      system_->GetMapSnapshotIfChanged(published_map_version_);
  if (!snapshot) {
    return;
  }

  const auto cloud =
      BuildKeyframeMap(snapshot->keyframes, /*use_lio_pose=*/false);
  if (cloud->empty()) {
    LOG(WARNING) << "global map is empty, not publishing";
    return;
  }
  visualization_->PublishGlobalMap(
      *cloud, snapshot->keyframes.back().timestamp);
  published_map_version_ = snapshot->version;
  Timer::RecordTime("Global map publish", publish_timer.toc());
}

void SlamNode::Stop() {
    if (stopping_.exchange(true)) {
        return;
    }
    if (global_map_timer_) {
        global_map_timer_->cancel();
        global_map_timer_.reset();
    }
    if (!system_) {
        LOG(WARNING) << "System is not initialized, stopping SlamNode.";
        return;
    }
    imu_subscription_.reset();
    cloud_subscription_.reset();
    livox_subscription_.reset();
    wheel_odometry_subscription_.reset();
    save_map_service_.reset();
    system_->Stop();
    const auto stats = system_->GetInputStats();
    LOG(INFO) << "sensor input stats: imu accepted=" << stats.accepted_imu
              << " processed=" << stats.processed_imu << ", scans accepted=" << stats.accepted_scans
              << " processed=" << stats.processed_scans << ", invalid=" << stats.rejected_invalid
              << " time_rejected=" << stats.rejected_time << " queue_full=" << stats.rejected_queue_full
              << " dropped_scans=" << stats.dropped_scans
              << " max_scan_queue_wait_s=" << stats.max_scan_queue_wait_seconds;
    LOG(INFO) << "wheel input stats: accepted=" << stats.accepted_wheel
              << " processed=" << stats.processed_wheel
              << " dropped=" << stats.dropped_wheel
              << " cancelled=" << stats.cancelled_wheel
              << " invalid=" << stats.invalid_wheel
              << " time_rejected=" << stats.time_rejected_wheel;
    visualization_.reset();
    pose_publisher_.reset();
    ui_.reset();
    system_.reset();
}

}  // namespace lightning::ros
