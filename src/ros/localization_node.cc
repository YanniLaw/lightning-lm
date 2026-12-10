#include "ros/localization_node.h"

#include <exception>
#include <map>
#include <utility>

#include <glog/logging.h>
#include <yaml-cpp/yaml.h>

#include "common/eigen_types.h"
#include "common/sensor_data.h"
#include "core/localization/localization.h"
#include "core/system/sensor_dispatcher.h"
#include "ros/ros_conversions.h"
#include "ros/sensor_bridge.h"

namespace lightning::ros {

LocalizationNode::LocalizationNode(const std::string& config_path, const rclcpp::NodeOptions& options)
    : rclcpp::Node("lightning_localization", options), config_path_(config_path) {}

LocalizationNode::~LocalizationNode() { Stop(); }

bool LocalizationNode::Init() {
    YAML::Node yaml;
    std::string map_path;
    bool pub_tf = true;
    try {
        yaml = YAML::LoadFile(config_path_);
        if (!preprocess_.Init(yaml)) return false;
        const auto system = yaml["system"];
        map_path = system["map_path"].as<std::string>();
        if (const auto setting = system["pub_tf"]) {
            pub_tf = setting.as<bool>();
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

    loc::Localization::Options options;
    options.online_mode_ = true;
    localization_ = std::make_unique<loc::Localization>(options);

    // Fan out each core callback so Pangolin and RViz can consume the same
    // localization output without replacing one another's handlers.
    if (ui_ || visualization_) {
        localization_->SetNavStateCallback([this](const NavState& state) {
            if (ui_) {
                ui_->UpdateNavState(state);
            }
            if (visualization_) {
                visualization_->PublishNavState(state);
            }
        });
        localization_->SetScanCallback([this](const CloudPtr& cloud, const SE3& pose) {
            if (ui_) {
                ui_->UpdateScan(cloud, pose);
            }
            if (visualization_) {
                visualization_->PublishScan(cloud, pose);
            }
        });
        localization_->SetMapUpdateCallback(
            [this](const std::map<int, CloudPtr>& static_cloud,
                   const std::map<int, CloudPtr>& dynamic_cloud) {
                if (ui_) {
                    ui_->UpdatePointCloudGlobal(static_cloud);
                    ui_->UpdatePointCloudDynamic(dynamic_cloud);
                }
                if (visualization_) {
                    visualization_->PublishMap(static_cloud, dynamic_cloud);
                }
            });
    }
    if (ui_) {
        localization_->SetRecentPoseCallback([this](const SE3& pose) { ui_->UpdateRecentPose(pose); });
    }

    // The map thread can publish as soon as the core starts.
    if (!localization_->Init(config_path_, map_path)) {
        LOG(ERROR) << "failed to initialize localization core";
        Stop();
        return false;
    }

    if (pub_tf) {
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(shared_from_this());
        localization_->SetResultCallback([this](const loc::LocalizationResult& result) {
            if (result.valid_) {
                tf_broadcaster_->sendTransform(ToTransform(result));
            }
        });
    }

    sensor_dispatcher_ = std::make_unique<sys::SensorDispatcher>(
        sys::SensorDispatcher::Options{},
        [this](const IMUPtr& imu) { localization_->ProcessIMU(imu); },
        [this](const CloudPtr& scan) { localization_->ProcessLidar(scan); });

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

    localization_->SetExternalPose(Quatd::Identity(), Vec3d::Zero());
    sensor_dispatcher_->Start();
    LOG(INFO) << "localization ROS node has been created";
    return true;
}

void LocalizationNode::HandleImu(sensor_msgs::msg::Imu::ConstSharedPtr message) {
    IMUPtr imu;
    if (!message || !ToImuData(*message, imu)) {
        return;
    }
    const InputResult result = sensor_dispatcher_->AddImu(std::move(imu));
    if (result == InputResult::InvalidData || result == InputResult::TimeDiscontinuity) {
        LOG(WARNING) << "reject IMU input: " << static_cast<int>(result);
    }
}

void LocalizationNode::HandlePointCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
    CloudPtr scan;
    if (message && preprocess_.Process(*message, scan)) {
        EnqueueScan(std::move(scan));
    }
}

void LocalizationNode::HandleLivox(livox_ros_driver2::msg::CustomMsg::ConstSharedPtr message) {
    CloudPtr scan;
    if (message && preprocess_.Process(*message, scan)) {
        EnqueueScan(std::move(scan));
    }
}

void LocalizationNode::EnqueueScan(CloudPtr scan) {
    const InputResult result = sensor_dispatcher_->AddPointCloud(std::move(scan));
    if (result == InputResult::InvalidData || result == InputResult::TimeDiscontinuity) {
        LOG(WARNING) << "reject lidar input: " << static_cast<int>(result);
    }
}

void LocalizationNode::Stop() {
    imu_subscription_.reset();
    cloud_subscription_.reset();
    livox_subscription_.reset();

    // Draining input and finishing localization can still invoke output callbacks.
    if (sensor_dispatcher_) {
        sensor_dispatcher_->Stop(sys::SensorDispatcher::StopMode::kDrain);
    }
    if (localization_) {
        localization_->Finish();
    }
    if (sensor_dispatcher_) {
        const auto stats = sensor_dispatcher_->GetStats();
        LOG(INFO) << "sensor input stats: imu accepted=" << stats.accepted_imu
                  << " processed=" << stats.processed_imu << ", scans accepted=" << stats.accepted_scans
                  << " processed=" << stats.processed_scans << ", invalid=" << stats.rejected_invalid
                  << " time_rejected=" << stats.rejected_time << " queue_full=" << stats.rejected_queue_full
                  << " dropped_scans=" << stats.dropped_scans
                  << " max_scan_queue_wait_s=" << stats.max_scan_queue_wait_seconds;
    }
    sensor_dispatcher_.reset();
    localization_.reset();
    tf_broadcaster_.reset();
    visualization_.reset();
    ui_.reset();
}

}  // namespace lightning::ros
