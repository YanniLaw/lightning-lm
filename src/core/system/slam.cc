//
// Created by xiang on 25-5-6.
//

#include "core/system/slam.h"

#include <pcl/io/pcd_io.h>
#include <yaml-cpp/yaml.h>

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <system_error>

#include "core/g2p5/g2p5.h"
#include "core/lio/lio_factory.h"
#include "core/lio/lio_result_conversion.h"
#include "core/maps/keyframe_map.h"
#include "core/maps/tiled_map.h"
#include "io/wheel_odometry_options.h"
#include "utils/tic_toc.h"
#include "utils/timer.h"

namespace lightning {

SlamSystem::SlamSystem(lightning::SlamSystem::Options options) : options_(options) {}

bool SlamSystem::Init(const std::string& yaml_path) {
    auto yaml = YAML::LoadFile(yaml_path);
    std::string wheel_error;
    if (!ParseWheelOdometryOptions(yaml, wheel_options_, wheel_error)) {
      LOG(ERROR) << wheel_error;
      return false;
    }
    sys::SensorDispatcher::Options dispatcher_options;
    dispatcher_options.wheel_fusion_enabled = wheel_options_.fusion_enabled;
    sensor_dispatcher_ = std::make_unique<sys::SensorDispatcher>(
        dispatcher_options,
        [this](const IMUPtr& imu) { ProcessIMUOnWorker(imu); },
        [this](const CloudPtr& scan) { ProcessLidarOnWorker(scan); },
        [this](const OdomPtr& data) {
          ProcessWheelOdometryOnWorker(data);
        });
    std::string lio_type = "aa_fasterlio";
    if (yaml["system"] && yaml["system"]["lio_type"]) {
        lio_type = yaml["system"]["lio_type"].as<std::string>();
    }

    lio_ = CreateLIO(lio_type);
    if (!lio_) {
        LOG(ERROR) << "failed to create LIO frontend: " << lio_type;
        return false;
    }

    lio_->SetResultCallback(
        [this](const LIOResult& result) { HandleLIOResult(result); },
        [this] { return static_cast<bool>(scan_callback_); });
    if (nav_state_callback_) {
        lio_->SetPredictionCallback([this](const LIOState& state) { HandleLIOPrediction(state); });
    }
    lio_->SetDataCallback(lio_data_callback_, publish_ivox_);

    LIOOptions lio_options;
    lio_options.usage = LIOUsage::kMapping;
    if (!lio_->Init(yaml_path, lio_options)) {
        LOG(ERROR) << "failed to init lio module";
        lio_.reset();
        return false;
    }

    options_.with_loop_closing_ = yaml["system"]["with_loop_closing"].as<bool>();
    options_.with_visualization_ = yaml["system"]["with_ui"].as<bool>();
    options_.with_2dvisualization_ = yaml["system"]["with_2dui"].as<bool>();
    options_.with_gridmap_ = yaml["system"]["with_g2p5"].as<bool>();
    options_.step_on_kf_ = yaml["system"]["step_on_kf"].as<bool>();
    options_.with_rviz_ = yaml["system"]["with_rviz"] ? yaml["system"]["with_rviz"].as<bool>() : false;
    options_.rviz_local_map_publish_hz_ = yaml["system"]["rviz_local_map_publish_hz"]
                                             ? yaml["system"]["rviz_local_map_publish_hz"].as<double>()
                                             : 2.0;
    options_.rviz_local_map_max_scans_ = yaml["system"]["rviz_local_map_max_scans"]
                                             ? yaml["system"]["rviz_local_map_max_scans"].as<std::size_t>()
                                             : 200;

    LOG(INFO) << "slam with loop closing: " << std::boolalpha << options_.with_loop_closing_;
    PoseGraph::Options pose_graph_options;
    pose_graph_options.enable_loop_closing_ = options_.with_loop_closing_;
    pose_graph_ = std::make_shared<PoseGraph>(pose_graph_options);
    if (!pose_graph_->Init(yaml_path)) {
        LOG(ERROR) << "Failed to initialize pose graph";
        return false;
    }
    if (pose_graph_data_callback_) {
        pose_graph_->SetDataCallback(pose_graph_data_callback_);
    }

    if (options_.with_gridmap_) {
        g2p5::G2P5::Options opt;
        opt.online_mode_ = options_.online_mode_;

        g2p5_ = std::make_shared<g2p5::G2P5>(opt);
        g2p5_->Init(yaml_path);

        pose_graph_->SetKeyframeAddedCallback([this](MapKeyframe keyframe) {
            g2p5_->PushKeyframe(std::move(keyframe));
        });
        if (pose_graph_->IsOptimizationEnabled()) {
            pose_graph_->SetOptimizedCallback([this]() {
                if (auto map = pose_graph_->GetMapSnapshotIfChanged(0)) {
                    g2p5_->RedrawGlobalMap(std::move(*map));
                }
            });
        }

        g2p5_->SetMapUpdateCallback([this](GridMapDataPtr map) {
            if (grid_map_callback_) {
                grid_map_callback_(std::move(map));
            }
        });
    }

    return true;
}

SlamSystem::~SlamSystem() { Stop(); }

void SlamSystem::StartSLAM(/*std::string map_name*/) {
    map_name_ = "new_map";
    running_ = true;
    if (options_.online_mode_ && sensor_dispatcher_) {
        sensor_dispatcher_->Start();
    }
    LOG(INFO) << "SLAM started.";
}

std::optional<MapSnapshot> SlamSystem::GetMapSnapshotIfChanged(
    std::uint64_t last_version) const {
  if (!pose_graph_) {
    return std::nullopt;
  }
  return pose_graph_->GetMapSnapshotIfChanged(last_version);
}

namespace {

namespace fs = std::filesystem;

void WriteGridMap(const GridMapData& grid, const fs::path& directory) {
  const int width = static_cast<int>(grid.width);
  const int height = static_cast<int>(grid.height);
  cv::Mat image(height, width, CV_8UC1);
  for (int y = 0; y < height; ++y) {
    auto* row = image.ptr<uchar>(height - 1 - y);
    for (int x = 0; x < width; ++x) {
      const auto cell = grid.cells[static_cast<std::size_t>(y) * width + x];
      row[x] = cell == 0 ? 255 : (cell == 100 ? 0 : 128);
    }
  }
  if (!cv::imwrite((directory / "map.pgm").string(), image)) {
    throw std::runtime_error("Could not write map.pgm");
  }

  YAML::Emitter yaml;
  yaml << YAML::BeginMap
       << YAML::Key << "image" << YAML::Value << "map.pgm"
       << YAML::Key << "mode" << YAML::Value << "trinary"
       << YAML::Key << "width" << YAML::Value << grid.width
       << YAML::Key << "height" << YAML::Value << grid.height
       << YAML::Key << "resolution" << YAML::Value << grid.resolution
       << YAML::Key << "origin" << YAML::Value
       << std::vector<double>{grid.origin.x(), grid.origin.y(), 0.0}
       << YAML::Key << "negate" << YAML::Value << 0
       << YAML::Key << "occupied_thresh" << YAML::Value << 0.65
       << YAML::Key << "free_thresh" << YAML::Value << 0.25 << YAML::EndMap;
  if (!yaml.good()) {
    throw std::runtime_error(yaml.GetLastError());
  }
  std::ofstream file(directory / "map.yaml");
  file.exceptions(std::ios::badbit | std::ios::failbit);
  file << yaml.c_str();
  file.close();
}

void InstallMapDirectory(const fs::path& staging, const fs::path& target) {
  const auto backup = staging / "previous";
  const bool has_previous = fs::exists(target);
  if (has_previous) {
    fs::rename(target, backup);
  }
  std::error_code error;
  fs::rename(staging / "new", target, error);
  if (error) {
    if (has_previous) {
      std::error_code restore_error;
      fs::rename(backup, target, restore_error);
      if (restore_error) {
        LOG(ERROR) << "Could not restore previous map. Backup retained at "
                   << backup << ": " << restore_error.message();
      }
    }
    throw fs::filesystem_error("Could not install new map", target, error);
  }
  if (has_previous) {
    fs::remove_all(backup, error);
    if (error) {
      LOG(WARNING) << "New map installed. Could not remove backup " << backup
                   << ": " << error.message();
    }
  }
}

}  // namespace

SlamSystem::SaveMapResult SlamSystem::SaveMap(const std::string& path) {
  const TicToc save_timer;
  const auto finish_save = [&](SaveMapResult status) {
    Timer::RecordTime("Map save", save_timer.toc());
    return status;
  };
  fs::path target = path.empty() ? fs::path("./data") / map_name_ : fs::path(path);
  if (!target.has_filename()) {
    target = target.parent_path();
  }
  fs::path staging;
  SaveMapResult result = SaveMapResult::kFailed;
  try {
    if (!target.has_filename() || target.filename() == "." || target.filename() == ".." ||
        fs::is_symlink(target) || (fs::exists(target) && !fs::is_directory(target))) {
      LOG(ERROR) << "Invalid map directory " << target;
      return finish_save(result);
    }
    std::vector<MapKeyframe> keyframes;
    const TicToc snapshot_timer;
    const bool has_snapshot = pose_graph_ && pose_graph_->FlushAndGetMapKeyframes(&keyframes);
    Timer::RecordTime("Map save snapshot", snapshot_timer.toc());
    if (!has_snapshot) {
      LOG(ERROR) << "Could not obtain keyframes for " << target;
      return finish_save(result);
    }
    const bool use_lio_pose = !pose_graph_->IsOptimizationEnabled();
    const TicToc cloud_timer;
    auto cloud = BuildKeyframeMap(keyframes, use_lio_pose);
    Timer::RecordTime("Map save 3D cloud", cloud_timer.toc());
    if (cloud->empty()) {
      LOG(WARNING) << "No map points to save in " << target;
      return finish_save(SaveMapResult::kEmpty);
    }

    // All artifacts use the same frozen poses and clouds, including the grid.
    GridMapDataPtr grid;
    if (options_.with_gridmap_) {
      const TicToc grid_timer;
      grid = g2p5_->BuildGridMap(keyframes, use_lio_pose);
      Timer::RecordTime("Map save 2D grid", grid_timer.toc());
      if (!grid || !grid->width || !grid->height ||
          grid->cells.size() != static_cast<std::size_t>(grid->width) * grid->height) {
        LOG(ERROR) << "Could not build occupancy grid for " << target;
        return finish_save(result);
      }
    }

    const TicToc write_timer;
    const auto parent = target.has_parent_path() ? target.parent_path() : fs::path(".");
    fs::create_directories(parent);
    std::string pattern = (parent / ".lightning-map-XXXXXX").string();
    if (!mkdtemp(pattern.data())) {
      throw std::system_error(errno, std::generic_category(), "Could not create map staging directory");
    }
    staging = pattern;
    const fs::path output = staging / "new";
    fs::create_directory(output);
    const auto& first = keyframes.front();
    const SE3& start_pose = use_lio_pose ? first.lio_pose : first.optimized_pose;
    TiledMap tiles;
    if (!tiles.ConvertFromFullPCD(cloud, start_pose, output.string(), target.string())) {
      throw std::runtime_error("Could not write map tiles or index.txt");
    }
    if (pcl::io::savePCDFileBinaryCompressed((output / "global.pcd").string(), *cloud) != 0) {
      throw std::runtime_error("Could not write global.pcd");
    }
    if (grid) {
      WriteGridMap(*grid, output);
    }
    InstallMapDirectory(staging, target);
    Timer::RecordTime("Map save write", write_timer.toc());
    LOG(INFO) << "Saved map to " << target;
    result = SaveMapResult::kSuccess;
  } catch (const std::exception& error) {
    LOG(ERROR) << "Could not save map to " << target << ": " << error.what();
  }

  if (!staging.empty()) {
    // Never remove a backup left behind by an unsuccessful restore.
    std::error_code error;
    fs::remove_all(staging / "new", error);
    fs::remove(staging, error);
    if (error) {
      LOG(WARNING) << "Map staging directory retained at " << staging << ": " << error.message();
    }
  }
  return finish_save(result);
}

void SlamSystem::ProcessIMU(const lightning::IMUPtr& imu) {
    if (!running_ || !lio_ || !imu) {
        return;
    }
    if (!options_.online_mode_ || !sensor_dispatcher_) {
        ProcessIMUOnWorker(imu);
        return;
    }

    const InputResult result = sensor_dispatcher_->AddImu(imu);
    if (result == InputResult::InvalidData || result == InputResult::TimeDiscontinuity) {
        LOG(WARNING) << "reject IMU input: " << static_cast<int>(result);
    }
}

bool SlamSystem::ProcessLidar(const CloudPtr& cloud) {
    if (!running_ || !lio_) {
        return false;
    }

    if (!options_.online_mode_ || !sensor_dispatcher_) {
        return ProcessLidarOnWorker(cloud);
    }

    const InputResult result = sensor_dispatcher_->AddPointCloud(cloud);
    if (result == InputResult::InvalidData || result == InputResult::TimeDiscontinuity) {
        LOG(WARNING) << "reject lidar input: " << static_cast<int>(result);
    }
    return result == InputResult::Accepted;
}

void SlamSystem::ProcessIMUOnWorker(const IMUPtr& imu) {
    if (!lio_ || !imu) {
        return;
    }
    lio_->AddImu(imu);
}

bool SlamSystem::ProcessLidarOnWorker(const CloudPtr& cloud) {
    if (!lio_) {
        return false;
    }
    const LIOInputStatus result = lio_->AddPointCloud(cloud);
    return result == LIOInputStatus::kAccepted;
}

void SlamSystem::HandleLIOPrediction(const LIOState& state) {
    NavState nav_state;
    if (!ConvertToNavState(state, nav_state)) {
        return;
    }
    if (nav_state_callback_) {
        nav_state_callback_(nav_state);
    }
}

void SlamSystem::HandleLIOResult(const LIOResult& result) {
    if (!result.state.pose_is_valid || !result.state.pose.matrix().allFinite()) {
        return;
    }

    if (lio_pose_callback_) {
        lio_pose_callback_(result.state);
    }

    if (scan_callback_ && result.display_cloud) {
        auto display_cloud = std::make_shared<PointCloudType>(*result.display_cloud);
        scan_callback_(std::move(display_cloud), result.state.pose);
    }

    if (result.update_type != LIOUpdateType::kScanMatched || !result.keyframe_selected || !pose_graph_) {
        return;
    }

    auto keyframe = pose_graph_->AddKeyframe(result);
    if (!keyframe) {
        LOG(WARNING) << "LIO keyframe result was rejected by pose graph";
        return;
    }

    if (keyframe_callback_) {
        keyframe_callback_(keyframe);
    }
}

LIOInputStatus SlamSystem::ProcessWheelOdometry(const OdomPtr& data) {
    if (!running_ || !lio_) {
        return LIOInputStatus::kNotRunning;
    }
    if (!wheel_options_.fusion_enabled)
      return LIOInputStatus::kUnsupported;
    if (!data || !std::isfinite(data->timestamp) || data->timestamp <= 0.0)
      return LIOInputStatus::kInvalidData;
    if (!options_.online_mode_ || !sensor_dispatcher_)
      return lio_->AddWheelOdometry(data);
    switch (sensor_dispatcher_->AddWheelOdometry(data)) {
      case InputResult::Accepted:
        return LIOInputStatus::kAccepted;
      case InputResult::NotRunning:
        return LIOInputStatus::kNotRunning;
      case InputResult::TimeDiscontinuity:
        return LIOInputStatus::kTimeDiscontinuity;
      default:
        return LIOInputStatus::kInvalidData;
    }
}

void SlamSystem::ProcessWheelOdometryOnWorker(const OdomPtr& data) {
  if (lio_) lio_->AddWheelOdometry(data);
}

void SlamSystem::SetLIODataCallback(LIO::DataCallback callback,
                                  LIO::IvoxPublishCheck publish_ivox) {
    lio_data_callback_ = std::move(callback);
    publish_ivox_ = std::move(publish_ivox);
    if (lio_) {
        lio_->SetDataCallback(lio_data_callback_, publish_ivox_);
    }
}

void SlamSystem::SetNavStateCallback(std::function<void(const NavState&)> callback) {
    nav_state_callback_ = std::move(callback);
    if (lio_) {
        LIO::PredictionCallback prediction;
        if (nav_state_callback_) {
            prediction = [this](const LIOState& state) { HandleLIOPrediction(state); };
        }
        lio_->SetPredictionCallback(std::move(prediction));
    }
}

void SlamSystem::SetLIOPoseCallback(std::function<void(const LIOState&)> callback) {
    lio_pose_callback_ = std::move(callback);
}

void SlamSystem::SetScanCallback(std::function<void(const CloudPtr&, const SE3&)> callback) {
    scan_callback_ = std::move(callback);
}

void SlamSystem::SetKeyframeCallback(std::function<void(const Keyframe::Ptr&)> callback) {
    keyframe_callback_ = std::move(callback);
}

void SlamSystem::SetGridMapCallback(std::function<void(GridMapDataPtr)> callback) {
    grid_map_callback_ = std::move(callback);
}

void SlamSystem::SetPoseGraphDataCallback(std::function<void(PoseGraphDataPtr)> callback) {
    pose_graph_data_callback_ = std::move(callback);
    if (pose_graph_) {
        pose_graph_->SetDataCallback(pose_graph_data_callback_);
    }
}

sys::SensorDispatcher::Stats SlamSystem::GetInputStats() const {
    return sensor_dispatcher_ ? sensor_dispatcher_->GetStats() : sys::SensorDispatcher::Stats();
}

void SlamSystem::Stop() {
    if (options_.online_mode_ && sensor_dispatcher_) {
        sensor_dispatcher_->Stop(sys::SensorDispatcher::StopMode::kDrain);
    }
    if (pose_graph_) {
        pose_graph_->Stop();
    }
    if (lio_) {
        lio_->Stop();
    }
    running_ = false;
    if (g2p5_) {
        g2p5_->Quit();
    }
}

}  // namespace lightning
