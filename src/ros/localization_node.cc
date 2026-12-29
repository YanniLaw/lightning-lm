#include "ros/localization_node.h"

#include <exception>
#include <filesystem>
#include <map>
#include <utility>

#include <glog/logging.h>
#include <yaml-cpp/yaml.h>

#include "common/eigen_types.h"
#include "core/localization/localization.h"
#include "io/wheel_odometry_options.h"
#include "ros/pose_publisher.h"
#include "ros/sensor_bridge.h"

namespace lightning::ros {

LocalizationNode::LocalizationNode(const std::string& config_path, const rclcpp::NodeOptions& options)
    : rclcpp::Node("lightning_localization", options), config_path_(config_path) {}

LocalizationNode::~LocalizationNode() { Stop(); }

bool LocalizationNode::Init() {
    YAML::Node yaml;
    PosePublisher::Options pose_options;
    std::string wheel_topic;
    try {
        yaml = YAML::LoadFile(config_path_);
        if (!preprocess_.Init(yaml)) return false;
        const auto system = yaml["system"];
        default_map_path_ = system["map_path"].as<std::string>("");
        if (!ParsePoseOptions(yaml, &pose_options)) return false;
        std::string error;
        if (!ParseWheelOdometryOptions(yaml, wheel_options_, error)) {
            LOG(ERROR) << error;
            return false;
        }
        if (wheel_options_.fusion_enabled) {
            wheel_topic = yaml["common"]["wheel_odom_topic"].as<std::string>();
        }
        if (wheel_options_.fusion_enabled || pose_options.published_frame != "imu_frame") {
            imu_from_wheel_ = preprocess_.GetImuFromLidar() * wheel_options_.lidar_from_wheel;
        }
    } catch (const std::exception& exception) {
        LOG(ERROR) << "failed to read config: " << exception.what();
        return false;
    }

    const bool with_ui = yaml["system"]["with_ui"] ? yaml["system"]["with_ui"].as<bool>() : false;
    if (with_ui) {
        ui_ = std::make_shared<ui::PangolinWindow>();
        ui_->SetCurrentScanSize(1);
        if (!ui_->Init()) {
            LOG(ERROR) << "failed to initialize Pangolin UI";
            ui_.reset();
            return false;
        }
    }

    const bool with_rviz = yaml["system"]["with_rviz"] ? yaml["system"]["with_rviz"].as<bool>() : false;
    if (with_rviz) {
        const double local_map_publish_hz = yaml["system"]["rviz_local_map_publish_hz"]
                                                ? yaml["system"]["rviz_local_map_publish_hz"].as<double>()
                                                : 2.0;
        const std::size_t local_map_max_scans = yaml["system"]["rviz_local_map_max_scans"]
                                                    ? yaml["system"]["rviz_local_map_max_scans"].as<std::size_t>()
                                                    : 200;
        const double path_publish_hz = yaml["system"]["rviz_path_publish_hz"]
                                           ? yaml["system"]["rviz_path_publish_hz"].as<double>()
                                           : 10.0;
        visualization_ = std::make_shared<RosLocalizationVisualization>(
            shared_from_this(), local_map_publish_hz, local_map_max_scans, path_publish_hz);
    }

    if (pose_options.publish_tf) {
        pose_publisher_ = std::make_unique<PosePublisher>(shared_from_this(), pose_options, imu_from_wheel_);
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
        wheel_odometry_callback_group_ =
            create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        subscription_options.callback_group = wheel_odometry_callback_group_;
        wheel_odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
            wheel_topic, rclcpp::SensorDataQoS(),
            [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
                HandleWheelOdometry(std::move(message));
            },
            subscription_options);
        LOG(INFO) << "wheel odometry input enabled on " << wheel_topic;
    }

    control_callback_group_ =
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    load_map_service_ = create_service<srv::LoadMap>(
        "/localization/load_map",
        [this](const std::shared_ptr<srv::LoadMap::Request> request,
               std::shared_ptr<srv::LoadMap::Response> response) {
            response->success = LoadMap(request->map_path, response->message);
        },
        rclcpp::ServicesQoS(), control_callback_group_);
    initial_pose_service_ = create_service<srv::SetInitialPose>(
        "/localization/set_initial_pose",
        [this](const std::shared_ptr<srv::SetInitialPose::Request> request,
               std::shared_ptr<srv::SetInitialPose::Response> response) {
            response->success = SetInitialPose(request->pose, response->message);
        },
        rclcpp::ServicesQoS(), control_callback_group_);
    subscription_options.callback_group = control_callback_group_;
    initial_pose_subscription_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", qos,
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message) {
            HandleInitialPose(std::move(message));
        },
        subscription_options);

    LOG(INFO) << "localization ROS node is waiting for a map";
    return true;
}

bool LocalizationNode::LoadMap(const std::string& map_path, std::string& message) {
    const std::string& requested_path = map_path.empty() ? default_map_path_ : map_path;
    if (requested_path.empty()) {
        message = "Map path is empty and system.map_path is not configured";
        LOG(WARNING) << message;
        return false;
    }

    std::string resolved_path;
    std::unique_ptr<loc::Localization> next;
    std::unique_ptr<sys::SensorDispatcher> dispatcher;
    try {
        resolved_path = std::filesystem::absolute(requested_path).string();
        if (localization_ && localization_->IsCurrentMap(resolved_path)) {
            std::lock_guard<std::mutex> lock(input_mutex_);
            if (sensor_dispatcher_ && sensor_dispatcher_->IsFaulted()) {
                message = "Sensor dispatcher faulted";
                return false;
            }
            if (!sensor_dispatcher_ || !sensor_dispatcher_->IsRunning()) {
                message = "Tracking stopped, set an initial pose to restart";
                return false;
            }
            message = "Map already loaded";
            return true;
        }

        // 准备新地图期间，旧分发器继续向原定位核心提供数据。
        loc::Localization::Options options;
        options.online_mode_ = true;
        next = std::make_unique<loc::Localization>(options);
        if (!next->InitWithMap(config_path_, resolved_path, &message)) {
            LOG(ERROR) << message;
            return false;
        }
        dispatcher = CreateDispatcher(*next);
    } catch (const std::exception& exception) {
        message = "Could not load map " + requested_path + ": " + exception.what();
        LOG(ERROR) << message;
        return false;
    }

    if (localization_) {
        StopDispatcher(sys::SensorDispatcher::StopMode::kCancel);
        localization_->Finish();
        if (pose_publisher_) pose_publisher_->Reset();
    }

    localization_ = std::move(next);
    ResetVisualization();
    RegisterOutputCallbacks(*localization_);
    {
        std::lock_guard<std::mutex> lock(input_mutex_);
        sensor_dispatcher_ = std::move(dispatcher);
    }
    message = "Map loaded " + resolved_path + ", LIO started, waiting for an initial pose";
    LOG(INFO) << message;
    return true;
}

std::unique_ptr<sys::SensorDispatcher> LocalizationNode::CreateDispatcher(loc::Localization& localization) {
    sys::SensorDispatcher::Options options;
    options.wheel_fusion_enabled = wheel_options_.fusion_enabled;
    auto dispatcher = std::make_unique<sys::SensorDispatcher>(
        options,
        [core = &localization](const IMUPtr& imu) { core->ProcessIMU(imu); },
        [core = &localization](const CloudPtr& scan, double end_time) { core->ProcessLidar(scan, end_time); },
        [core = &localization](const OdomPtr& odom) { core->ProcessWheelOdometry(odom); });
    dispatcher->Start();
    return dispatcher;
}

void LocalizationNode::ResetVisualization() {
    {
        std::lock_guard<std::mutex> lock(map_correction_mutex_);
        map_from_local_.reset();
    }
    if (ui_) {
        ui_->Reset();
    }
    if (visualization_) {
        visualization_->Reset();
    }
}

std::optional<SE3> LocalizationNode::GetMapFromLocal() {
    std::lock_guard<std::mutex> lock(map_correction_mutex_);
    return map_from_local_;
}

void LocalizationNode::PublishMap(const std::map<int, CloudPtr>& static_cloud,
                                  const std::map<int, CloudPtr>& dynamic_cloud) {
    if (ui_) {
        ui_->UpdatePointCloudGlobal(static_cloud);
        ui_->UpdatePointCloudDynamic(dynamic_cloud);
    }
    if (visualization_) {
        visualization_->PublishMap(static_cloud, dynamic_cloud);
    }
}

void LocalizationNode::RegisterOutputCallbacks(loc::Localization& localization) {
    if (ui_ || visualization_) {
        localization.SetNavStateCallback([this](const NavState& state) {
            if (ui_) {
                ui_->UpdateNavState(state);
            }
            if (visualization_) {
                visualization_->PublishNavState(state);
            }
        });
        localization.SetMatchedScanCallback([this](const CloudPtr& cloud, const SE3& pose) {
            if (ui_) {
                ui_->UpdateScan(cloud, pose);
            }
            if (visualization_) {
                visualization_->PublishMatchedScan(cloud, pose);
            }
        });
        localization.SetMapUpdateCallback(
            [this](const std::map<int, CloudPtr>& static_cloud,
                   const std::map<int, CloudPtr>& dynamic_cloud) {
                PublishMap(static_cloud, dynamic_cloud);
            });
    }
    if (ui_) {
        localization.SetRecentPoseCallback([this](const SE3& pose) { ui_->UpdateRecentPose(pose); });
    }
    if (visualization_) {
        localization.SetCurrentScanCallback(
            [this](const CloudConstPtr& cloud, const LIOState& state) {
                const auto map_from_local = GetMapFromLocal();
                if (map_from_local) {
                    visualization_->PublishCurrentScan(cloud, *map_from_local * state.pose, state.timestamp);
                }
            },
            [this] { return visualization_->HasCurrentScanSubscribers(); });
    }
    if (pose_publisher_ || visualization_) {
        localization.SetResultCallback([this](const loc::LocalizationResult& result) {
            if (!result.valid_) {
                return;
            }
            if (visualization_ && result.rel_pose_set_) {
                // 用 PGO 同一时刻的全局和局部位姿计算校正，扫描仍使用自己的帧末位姿。
                std::lock_guard<std::mutex> lock(map_correction_mutex_);
                map_from_local_ = result.pose_ * result.rel_pose_.inverse();
            }
            if (pose_publisher_ && (!pose_publisher_->RequiresLocalPose() || result.rel_pose_set_)) {
                pose_publisher_->PublishPose(result.timestamp_, result.pose_, result.rel_pose_);
            }
        });
    }
}

bool LocalizationNode::SetInitialPose(const geometry_msgs::msg::PoseStamped& pose, std::string& message) {
    if (!localization_) {
        message = "Load a map before setting an initial pose";
        return false;
    }
    if (pose.header.frame_id != "map" || !IsValidPose(pose.pose)) {
        message = "Initial pose must be a finite pose in map with a valid quaternion";
        return false;
    }

    const auto& position = pose.pose.position;
    const auto& orientation = pose.pose.orientation;
    const Quatd rotation(orientation.w, orientation.x, orientation.y, orientation.z);
    const SE3 initial_pose(rotation.normalized(), Vec3d(position.x, position.y, position.z));
    if (!localization_->ValidateInitialPose(initial_pose, &message)) {
        return false;
    }

    std::unique_ptr<sys::SensorDispatcher> dispatcher;
    // 检查是否首次设置初始位姿。首次设置时，会复用现有的LIO核心，否则需要停止旧的分发器并重新创建新的分发器。
    if (!localization_->IsWaitingForInitialPose()) {
        try {
            dispatcher = CreateDispatcher(*localization_);
        } catch (const std::exception& exception) {
            message = exception.what();
            return false;
        }
        StopDispatcher(sys::SensorDispatcher::StopMode::kCancel);
        localization_->SetMapUpdateCallback({});
    }

    const bool success = localization_->SetInitialPose(initial_pose, &message);
    if (dispatcher) {
        // 等旧匹配线程退出后再清理轨迹。重启失败也保留地图预览。
        if (pose_publisher_) pose_publisher_->Reset();
        ResetVisualization();
        RegisterOutputCallbacks(*localization_);
        if (success) {
            std::lock_guard<std::mutex> lock(input_mutex_);
            sensor_dispatcher_ = std::move(dispatcher);
        }
    }
    if (success) {
        message = "Initial pose set";
    }
    return success;
}

void LocalizationNode::HandleInitialPose(geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = message->header;
    pose.pose = message->pose.pose;
    std::string result;
    if (!SetInitialPose(pose, result)) {
        LOG(WARNING) << result;
    }
}

void LocalizationNode::HandleImu(sensor_msgs::msg::Imu::ConstSharedPtr message) {
    std::lock_guard<std::mutex> lock(input_mutex_);
    if (!sensor_dispatcher_) {
        return;
    }

    IMUPtr imu;
    if (ToImuData(*message, imu)) {
        sensor_dispatcher_->AddImu(std::move(imu));
    }
}

void LocalizationNode::HandleWheelOdometry(nav_msgs::msg::Odometry::ConstSharedPtr message) {
    std::lock_guard<std::mutex> lock(input_mutex_);
    if (!sensor_dispatcher_) {
        return;
    }

    OdomPtr odom;
    if (ToOdom(*message, imu_from_wheel_, wheel_options_.wheel_time_offset, odom)) {
        sensor_dispatcher_->AddWheelOdometry(std::move(odom));
    }
}

void LocalizationNode::HandlePointCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
    const auto generation = GetDispatcherGeneration();
    CloudPtr scan;
    if (generation && preprocess_.Process(*message, scan)) {
        EnqueueScan(std::move(scan), *generation);
    }
}

void LocalizationNode::HandleLivox(livox_ros_driver2::msg::CustomMsg::ConstSharedPtr message) {
    const auto generation = GetDispatcherGeneration();
    CloudPtr scan;
    double end_time = 0.0;
    if (generation && preprocess_.Process(*message, scan, &end_time)) {
        EnqueueScan(std::move(scan), *generation, end_time);
    }
}

std::optional<std::uint64_t> LocalizationNode::GetDispatcherGeneration() {
    std::lock_guard<std::mutex> lock(input_mutex_);
    if (!sensor_dispatcher_) {
        return std::nullopt;
    }
    return dispatcher_generation_;
}

void LocalizationNode::EnqueueScan(CloudPtr scan, std::uint64_t generation, double end_time) {
    std::lock_guard<std::mutex> lock(input_mutex_);
    // StopDispatcher 移除分发器时递增代次，丢弃在切换前开始预处理的点云。
    if (generation != dispatcher_generation_) {
        return;
    }
    sensor_dispatcher_->AddPointCloud(std::move(scan), end_time);
}

void LocalizationNode::StopDispatcher(sys::SensorDispatcher::StopMode mode) {
    std::unique_ptr<sys::SensorDispatcher> dispatcher;
    {
        std::lock_guard<std::mutex> lock(input_mutex_);
        if (!sensor_dispatcher_) {
            return;
        }
        ++dispatcher_generation_;
        dispatcher = std::move(sensor_dispatcher_);
    }

    dispatcher->Stop(mode);
    const auto stats = dispatcher->GetStats();
    LOG(INFO) << "sensor input stats: imu accepted=" << stats.accepted_imu
              << " processed=" << stats.processed_imu << ", scans accepted=" << stats.accepted_scans
              << " processed=" << stats.processed_scans << ", invalid=" << stats.rejected_invalid
              << " time_rejected=" << stats.rejected_time << " queue_full=" << stats.rejected_queue_full
              << " dropped_scans=" << stats.dropped_scans
              << " max_scan_queue_wait_s=" << stats.max_scan_queue_wait_seconds;
    if (wheel_options_.fusion_enabled) {
        LOG(INFO) << "wheel input stats: accepted=" << stats.accepted_wheel
                  << " processed=" << stats.processed_wheel << " dropped=" << stats.dropped_wheel
                  << " cancelled=" << stats.cancelled_wheel << " invalid=" << stats.invalid_wheel
                  << " time_rejected=" << stats.time_rejected_wheel;
    }
}

void LocalizationNode::Stop() {
    load_map_service_.reset();
    initial_pose_service_.reset();
    initial_pose_subscription_.reset();
    imu_subscription_.reset();
    cloud_subscription_.reset();
    livox_subscription_.reset();
    wheel_odometry_subscription_.reset();

    StopDispatcher(sys::SensorDispatcher::StopMode::kDrain);
    if (localization_) {
        localization_->Finish();
        localization_.reset();
    }
    pose_publisher_.reset();
    visualization_.reset();
    ui_.reset();
}

}  // namespace lightning::ros
