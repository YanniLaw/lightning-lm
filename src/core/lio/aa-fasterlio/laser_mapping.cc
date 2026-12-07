#include "core/lio/aa-fasterlio/laser_mapping.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <iomanip>

#include "common/options.h"
#include "core/lightning_math.hpp"
#include "io/wheel_odometry_options.h"
#include "utils/tic_toc.h"
#include "utils/timer.h"

namespace lightning {

namespace {

constexpr std::size_t kWheelQueueSize = 512;

LIOState ToLIOState(const NavState& state, const IMUPtr& imu = nullptr) {
    LIOState result;
    result.timestamp = state.timestamp_;
    result.pose = state.GetPose();
    result.velocity = state.vel_;
    if (imu) result.angular_velocity = imu->angular_velocity - state.bg_;
    result.gyro_bias = state.bg_;
    result.accel_bias = state.Getba();
    result.gravity = state.grav_;
    result.pose_is_valid = state.pose_is_ok_;
    result.lidar_odom_reliable = state.lidar_odom_reliable_;
    return result;
}

CloudPtr CopyCloud(const CloudPtr& cloud) {
    if (!cloud) {
        return nullptr;
    }
    return std::make_shared<PointCloudType>(*cloud);
}

bool IsFinite(const IMUPtr& imu) {
    return imu && std::isfinite(imu->timestamp) && imu->timestamp >= 0.0 &&
           imu->angular_velocity.allFinite() && imu->linear_acceleration.allFinite();
}

bool IsFinite(const CloudPtr& scan) {
  if (!scan || scan->header.stamp == 0 || scan->empty()) return false;
  for (const auto& point : *scan) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z) || !std::isfinite(point.intensity) ||
        !std::isfinite(point.time)) return false;
  }
  return true;
}

}  // namespace

LaserMapping::~LaserMapping() {
    Stop();
    scan_down_body_ = nullptr;
    scan_undistort_ = nullptr;
    scan_down_world_ = nullptr;
    LOG(INFO) << "laser mapping deconstruct";
}

bool LaserMapping::Init(const std::string& config_yaml, const LIOOptions& options) {
    options_.is_in_slam_mode_ = options.usage == LIOUsage::kMapping;
    return Init(config_yaml);
}

bool LaserMapping::Init(const std::string& config_yaml) {
    LOG(INFO) << "init laser mapping from " << config_yaml;
    if (!LoadParamsFromYAML(config_yaml)) {
        return false;
    }
    if (IsWheelOdomEnabled()) {
      const SE3 imu_from_lidar(SO3(offset_R_lidar_fixed_), offset_t_lidar_fixed_);
      p_imu_->ConfigureWheelSpeedObservation(
          imu_from_lidar * wheel_options_.lidar_from_wheel,
          Vec3d(wheel_options_.default_velocity_variance,
                wheel_options_.nhc_lateral_variance,
                wheel_options_.nhc_vertical_variance));
    }

    // localmap init (after LoadParams)
    ivox_ = std::make_shared<IVoxType>(ivox_options_);

    // esekf init
    ESKF::Options eskf_options;
    eskf_options.max_iterations_ = fasterlio::NUM_MAX_ITERATIONS;
    eskf_options.epsi_ = 1e-3 * Eigen::Matrix<double, ESKF::state_dim_, 1>::Ones();
    eskf_options.lidar_obs_func_ = [this](NavState &s, ESKF::CustomObservationModel &obs) { LidarObsModel(s, obs); };
    eskf_options.wheelspeed_obs_func_ =
        [this](NavState& state, ESKF::CustomObservationModel& observation) {
          p_imu_->WheelSpeedObsModel(state, observation);
        };
    eskf_options.zero_velocity_obs_func_ =
        [this](NavState& state, ESKF::CustomObservationModel& observation) {
          zero_velocity_updater_.ZeroVelocityObsModel(state, observation);
        };
    eskf_options.use_aa_ = use_aa_;
    kf_.Init(eskf_options);

    running_.store(true);
    LOG(INFO) << "LIO ba estimation: "
              << (LIGHTNING_ESTIMATE_ACCEL_BIAS ? "enabled" : "disabled")
              << ", state dimension: " << ESKF::state_dim_;
    LOG(INFO) << "LIO zero velocity update: "
              << (with_zero_velocity_update_ ? "enabled" : "disabled");

    return true;
}

bool LaserMapping::LoadParamsFromYAML(const std::string &yaml_file) {
    // get params from yaml
    int ivox_nearby_type;
    double gyr_cov, acc_cov, b_gyr_cov, b_acc_cov;
    double filter_size_scan;

    auto yaml = YAML::LoadFile(yaml_file);
    std::string wheel_error;
    if (!ParseWheelOdometryOptions(yaml, wheel_options_, wheel_error)) {
      LOG(ERROR) << wheel_error;
      return false;
    }
    try {
        if (!LoadZuptParams(yaml)) {
            return false;
        }
        fasterlio::NUM_MAX_ITERATIONS = yaml["fasterlio"]["max_iteration"].as<int>();
        fasterlio::ESTI_PLANE_THRESHOLD = yaml["fasterlio"]["esti_plane_threshold"].as<float>();

        filter_size_scan = yaml["fasterlio"]["filter_size_scan"].as<float>();
        filter_size_map_min_ = yaml["fasterlio"]["filter_size_map"].as<float>();
        keep_first_imu_estimation_ = yaml["fasterlio"]["keep_first_imu_estimation"].as<bool>();
        gyr_cov = yaml["fasterlio"]["gyr_cov"].as<float>();
        acc_cov = yaml["fasterlio"]["acc_cov"].as<float>();
        b_gyr_cov = yaml["fasterlio"]["b_gyr_cov"].as<float>();
        b_acc_cov = yaml["fasterlio"]["b_acc_cov"].as<float>();
        extrinT_ = yaml["fasterlio"]["extrinsic_T"].as<std::vector<double>>();
        extrinR_ = yaml["fasterlio"]["extrinsic_R"].as<std::vector<double>>();

        ivox_options_.resolution_ = yaml["fasterlio"]["ivox_grid_resolution"].as<float>();
        ivox_nearby_type = yaml["fasterlio"]["ivox_nearby_type"].as<int>();
        use_aa_ = yaml["fasterlio"]["use_aa"].as<bool>();

        skip_lidar_num_ = yaml["fasterlio"]["skip_lidar_num"].as<int>();
        enable_skip_lidar_ = skip_lidar_num_ > 0;

        options_.kf_dis_th_ = yaml["fasterlio"]["kf_dis_th"].as<double>();
        options_.kf_angle_th_ = yaml["fasterlio"]["kf_angle_th"].as<double>() * M_PI / 180.0;
        options_.enable_icp_part_ = yaml["fasterlio"]["enable_icp_part"].as<bool>();
        options_.min_pts = yaml["fasterlio"]["min_pts"].as<int>();
        options_.plane_icp_weight_ = yaml["fasterlio"]["plane_icp_weight"].as<float>();

        bool use_imu_filter = yaml["fasterlio"]["imu_filter"].as<bool>();
        p_imu_->SetUseIMUFilter(use_imu_filter);
        options_.proj_kfs_ = yaml["fasterlio"]["proj_kfs"].as<bool>();

        KeyframeSelector::Options selector_options;
        selector_options.translation_threshold = options_.kf_dis_th_;
        selector_options.rotation_threshold = options_.kf_angle_th_;
        selector_options.localization_mode = !options_.is_in_slam_mode_;
        keyframe_selector_.SetOptions(selector_options);

        ScanAccumulator::Options accumulator_options;
        accumulator_options.max_scans = static_cast<std::size_t>(options_.max_proj_kfs_);
        scan_accumulator_.SetOptions(accumulator_options);

    } catch (...) {
        LOG(ERROR) << "bad conversion";
        return false;
    }

    if (ivox_nearby_type == 0) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::CENTER;
    } else if (ivox_nearby_type == 6) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY6;
    } else if (ivox_nearby_type == 18) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
    } else if (ivox_nearby_type == 26) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY26;
    } else {
        LOG(WARNING) << "unknown ivox_nearby_type, use NEARBY18";
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
    }

    voxel_scan_.setLeafSize(filter_size_scan, filter_size_scan, filter_size_scan);

    offset_t_lidar_fixed_ = math::VecFromArray<double>(extrinT_);
    offset_R_lidar_fixed_ = math::MatFromArray<double>(extrinR_);

    p_imu_->SetGyrCov(Vec3d(gyr_cov, gyr_cov, gyr_cov));
    p_imu_->SetAccCov(Vec3d(acc_cov, acc_cov, acc_cov));
    p_imu_->SetGyrBiasCov(Vec3d(b_gyr_cov, b_gyr_cov, b_gyr_cov));
    p_imu_->SetAccBiasCov(Vec3d(b_acc_cov, b_acc_cov, b_acc_cov));
    return true;
}

bool LaserMapping::LoadZuptParams(const YAML::Node& yaml) {
  const auto system = yaml["system"];
  with_zero_velocity_update_ =
      system && system["with_zero_velocity_update"] &&
      system["with_zero_velocity_update"].as<bool>() && IsWheelOdomEnabled();
  if (!with_zero_velocity_update_) {
    return true;
  }

  ZeroVelocityUpdater::Options options;
  const auto node = yaml["zupt"];
  if (node) {
    options.confirm_duration =
        node["confirm_duration"].as<double>(options.confirm_duration);
    options.max_wheel_speed =
        node["max_wheel_speed"].as<double>(options.max_wheel_speed);
    options.max_wheel_angular_speed =
        node["max_wheel_angular_speed"].as<double>(options.max_wheel_angular_speed);
    if (node["max_imu_angular_speed"]) {
      options.max_imu_angular_speed = node["max_imu_angular_speed"].as<double>();
    }
    options.imu_noise_multiplier =
        node["imu_noise_multiplier"].as<double>(options.imu_noise_multiplier);
    options.velocity_variance =
        node["velocity_variance"].as<double>(options.velocity_variance);
  }
  if (!std::isfinite(options.confirm_duration) ||
      options.confirm_duration < 0.0) {
    LOG(ERROR) << "Invalid zupt.confirm_duration";
    return false;
  }
  for (double value :
       {options.max_wheel_speed, options.max_wheel_angular_speed,
        options.max_imu_angular_speed,
        options.imu_noise_multiplier, options.velocity_variance}) {
    if (!std::isfinite(value) || value <= 0.0) {
      LOG(ERROR) << "ZUPT speed limits and observation variances "
                    "must be positive";
      return false;
    }
  }
  zero_velocity_updater_.SetOptions(options);
  return true;
}

LaserMapping::LaserMapping(Options options) : options_(options) {
    p_imu_.reset(new ImuProcess());
}

LIOInputStatus LaserMapping::AddImu(const IMUPtr& imu) {
    if (!running_.load()) {
        return LIOInputStatus::kNotRunning;
    }
    if (!IsFinite(imu)) {
        return LIOInputStatus::kInvalidData;
    }
    if ((IsWheelOdomEnabled() && imu->timestamp <= 0.0) ||
        (last_timestamp_imu_ >= 0.0 &&
         imu->timestamp < last_timestamp_imu_)) {
      return LIOInputStatus::kTimeDiscontinuity;
    }

    ProcessIMU(imu);
    if (HasPendingLidar() &&
        (!lidar_pushed_ || last_timestamp_imu_ >= lidar_end_time_)) {
        Run();
    }
    return LIOInputStatus::kAccepted;
}

LIOInputStatus LaserMapping::AddPointCloud(const CloudPtr& scan) {
    if (!running_.load()) {
        return LIOInputStatus::kNotRunning;
    }
    if (!IsFinite(scan)) {
        return LIOInputStatus::kInvalidData;
    }

    const double timestamp = math::ToSec(scan->header.stamp);
    if (timestamp < last_timestamp_lidar_) {
        return LIOInputStatus::kTimeDiscontinuity;
    }
    if (!ProcessPointCloud(scan)) {
        return LIOInputStatus::kInvalidData;
    }

    Run();
    return LIOInputStatus::kAccepted;
}

LIOInputStatus LaserMapping::AddWheelOdometry(const OdomPtr& data) {
  if (!running_.load()) {
    return LIOInputStatus::kNotRunning;
  }
  if (!IsWheelOdomEnabled()) {
    return LIOInputStatus::kUnsupported;
  }
  if (!data) return LIOInputStatus::kInvalidData;
  const double time = data->timestamp;
  if (!std::isfinite(time) || time <= 0.0 ||
      !data->linear_velocity.allFinite() || !data->angular_velocity.allFinite()) {
    return LIOInputStatus::kInvalidData;
  }
  if (time <= last_synced_odom_time_ || time < last_timestamp_odom_) {
    return LIOInputStatus::kTimeDiscontinuity;
  }
  if (time == last_timestamp_odom_) {
    return LIOInputStatus::kTimeDiscontinuity;
  }
  last_timestamp_odom_ = time;
  if (odom_buffer_.size() >= kWheelQueueSize) {
    odom_buffer_.pop_front();
  }
  odom_buffer_.push_back(data);
  return LIOInputStatus::kAccepted;
}

void LaserMapping::Stop() {
  running_.store(false);
  zero_velocity_updater_.Reset();
  imu_buffer_.clear();
  lidar_buffer_.clear();
  odom_buffer_.clear();
  measures_ = MeasureGroup{};
  lidar_pushed_ = false;
}

void LaserMapping::ProcessIMU(const IMUPtr& imu) {
    if (!imu) {
        return;
    }

    publish_count_++;

    double timestamp = imu->timestamp;
    NavState nav_state;
    bool should_notify = false;

    {
        UL lock(mtx_buffer_);
        if (timestamp < last_timestamp_imu_) {
            LOG(WARNING) << "imu loop back, clear buffer";
            imu_buffer_.clear();
        }

        IMUPtr prepared = imu;
        if (p_imu_->IsIMUInited()) {
          prepared = std::make_shared<IMU>(p_imu_->PreprocessImu(*imu));
          if (AdvanceImuPrediction(prepared)) {
            nav_state = kf_imu_.GetX();
            should_notify = true;
          }
        }

        last_timestamp_imu_ = timestamp;

        imu_buffer_.emplace_back(std::move(prepared));
    }

    if (should_notify) {
        NotifyPrediction(nav_state);
    }
}

void LaserMapping::NotifyPrediction(const NavState& state) {
    if (prediction_callback_) {
        prediction_callback_(ToLIOState(state));
    }
}

void LaserMapping::NotifyLIOData(const CloudPtr& cloud, const NavState& state) {
    if (!lio_data_callback_) {
        return;
    }

    const SE3 pose = state.GetPose();
    auto registered_cloud = std::make_shared<PointCloudType>();
    registered_cloud->resize(cloud->size());
    for (size_t index = 0; index < cloud->size(); ++index) {
        PointType& registered_point = registered_cloud->points[index];
        registered_point = cloud->points[index];
        const Vec3d point_in_map =
            pose * ToVec3d(cloud->points[index]);
        registered_point.x = point_in_map.x();
        registered_point.y = point_in_map.y();
        registered_point.z = point_in_map.z();
    }

    LIOData data;
    data.state = ToLIOState(state, p_imu_->GetLastImu());
    data.registered_cloud = std::move(registered_cloud);
    if (!publish_ivox_ || publish_ivox_(data.state.timestamp)) {
        auto ivox_map = std::make_shared<PointCloudType>();
        ivox_map->points = ivox_->GetAllPoints();
        ivox_map->width = static_cast<uint32_t>(ivox_map->points.size());
        ivox_map->height = 1;
        ivox_map->is_dense = false;
        data.ivox_map = std::move(ivox_map);
    }
    lio_data_callback_(data);
}

void LaserMapping::NotifyResult(const NavState& state,
                                LIOUpdateType update_type,
                                bool keyframe_selected) {
    if (!result_callback_) {
        return;
    }

    LIOResult result;
    result.state = ToLIOState(state, p_imu_->GetLastImu());
    result.update_type = update_type;
    if (!options_.is_in_slam_mode_ || keyframe_selected) {
        result.cloud = CopyCloud(scan_undistort_);
    }
    if (!needs_display_cloud_ || needs_display_cloud_()) {
        const auto& display_source =
            update_type == LIOUpdateType::kScanMatched ? scan_down_body_ : scan_undistort_;
        result.display_cloud = CopyCloud(display_source);
    }
    if (!options_.is_in_slam_mode_) {
        result.projected_cloud = update_type == LIOUpdateType::kScanMatched
                                     ? scan_accumulator_.BuildProjectedCloud(result)
                                     : result.cloud;
    }
    result.keyframe_selected = keyframe_selected;
    result_callback_(result);
}

bool LaserMapping::Run() {
    if (!SyncPackages()) {
        // LOG(WARNING) << "sync package failed";
        return false;
    }

    const TicToc scan_timer;
    // 静止成功才提交并短路；失败时测量包和滤波器仍可进入原有运动流程。
    if (with_zero_velocity_update_ &&
        p_imu_->IsIMUInited() && keyframe_selector_.HasSelected() &&
        zero_velocity_updater_.TryUpdate(measures_, p_imu_->Q_, kf_)) {
        p_imu_->FinishStationaryScan(measures_, kf_.GetX(), scan_undistort_);
        last_lidar_time_ = measures_.lidar_begin_time_;
        last_keyframe_selected_ = false;
        SyncStateAndPrediction(measures_.lidar_end_time_);
        NotifyLIOData(scan_undistort_, state_point_);
        NotifyResult(state_point_, LIOUpdateType::kZeroVelocity, false);
        Timer::RecordTime("LIO scan (ZUPT)", scan_timer.toc());
        return true;
    }

    const bool processed = ProcessScan();
    Timer::RecordTime("LIO scan (regular)", scan_timer.toc());
    return processed;
}

bool LaserMapping::ProcessScan() {
    /// IMU process, kf prediction, undistortion
    const bool imu_was_initialized = p_imu_->IsIMUInited();
    const auto previous_propagation_time = p_imu_->GetLastPropagationTime();
    const bool fuse_wheel_odometry = IsWheelOdomEnabled();
    const TicToc imu_timer;
    if (fuse_wheel_odometry) {
        const bool wheel_updates_allowed =
            imu_was_initialized && !flg_first_scan_;
        p_imu_->ProcessWithWheelOdometry(
            measures_, kf_, scan_undistort_, wheel_updates_allowed);
    } else {
        p_imu_->Process(measures_, kf_, scan_undistort_);
    }
    Timer::RecordTime(fuse_wheel_odometry ? "    IMU, wheel odometry and deskew"
                                         : "    IMU and deskew",
                      imu_timer.toc());

    if (!imu_was_initialized && p_imu_->IsIMUInited()) {
      // Pending samples were received before initialization and are still raw.
      for (auto& imu : imu_buffer_) {
        imu = std::make_shared<IMU>(p_imu_->PreprocessImu(*imu));
      }
      RebuildImuPrediction();
    }

    if (scan_undistort_ == nullptr || scan_undistort_->empty()) {
        if (imu_was_initialized &&
            p_imu_->GetLastPropagationTime() > previous_propagation_time) {
            SyncStateAndPrediction(p_imu_->GetLastPropagationTime());
        }
        LOG(WARNING) << "No point, skip this scan!";
        return false;
    }

    /// the first scan
    if (flg_first_scan_) {
        LOG(INFO) << "first scan pts: " << scan_undistort_->size();

        state_point_ = kf_.GetX();
        scan_down_world_->resize(scan_undistort_->size());
        for (int i = 0; i < scan_undistort_->size(); i++) {
            PointBodyToWorld(scan_undistort_->points[i], scan_down_world_->points[i]);
        }
        ivox_->AddPoints(scan_down_world_->points);

        first_lidar_time_ = measures_.lidar_end_time_;
        state_point_.timestamp_ = lidar_end_time_;
        flg_first_scan_ = false;
        SyncStateAndPrediction(p_imu_->GetLastPropagationTime());
        return true;
    }

    if (enable_skip_lidar_) {
        skip_lidar_cnt_++;
        skip_lidar_cnt_ = skip_lidar_cnt_ % skip_lidar_num_;

        if (skip_lidar_cnt_ != 0) {
            SyncStateAndPrediction(p_imu_->GetLastPropagationTime());
            NotifyLIOData(scan_undistort_, kf_.GetX());
            NotifyResult(kf_.GetX(), LIOUpdateType::kPrediction, false);

            return false;
        }
    }

    // LOG(INFO) << "=============================";
    // LOG(INFO) << "LIO get cloud at beg: " << std::setprecision(14) << measures_.lidar_begin_time_
    //           << ", end: " << measures_.lidar_end_time_;

    if (last_lidar_time_ > 0 && (measures_.lidar_begin_time_ - last_lidar_time_) > 0.5) {
        LOG(ERROR) << "检测到雷达断流，时长：" << (measures_.lidar_begin_time_ - last_lidar_time_);
    }

    last_lidar_time_ = measures_.lidar_begin_time_;

    flg_EKF_inited_ = (measures_.lidar_begin_time_ - first_lidar_time_) >= fasterlio::INIT_TIME;

    /// downsample
    voxel_scan_.setInputCloud(scan_undistort_);
    voxel_scan_.filter(*scan_down_body_);

    // if (options_.proj_kfs_) {
    //     ProjectKFs();
    // }

    int cur_pts = scan_down_body_->size();

    if (cur_pts < (scan_undistort_->size() * 0.1) || cur_pts < options_.min_pts) {
        /// 降采样太狠了,有效点数不够，用0.1分辨率代替
        // LOG(INFO) << "too few points, using 0.1 resol";
        auto v = voxel_scan_;
        v.setLeafSize(0.1, 0.1, 0.1);
        v.setInputCloud(scan_undistort_);
        v.filter(*scan_down_body_);

        // LOG(INFO) << "Now pts: " << scan_down_body_->size() << ", before: " << cur_pts;
        cur_pts = scan_down_body_->size();
    }

    if (cur_pts < 5) {
        SyncStateAndPrediction(p_imu_->GetLastPropagationTime());
        NotifyLIOData(scan_undistort_, state_point_);
        NotifyResult(state_point_, LIOUpdateType::kPrediction, false);
        LOG(WARNING) << "Too few points, skip this scan!" << scan_undistort_->size() << ", " << scan_down_body_->size();
        return false;
    }

    scan_down_world_->resize(cur_pts);
    nearest_points_.resize(cur_pts);

    // 成员变量预分配
    residuals_.resize(cur_pts, 0);
    point_selected_surf_.resize(cur_pts, 1);
    point_selected_icp_.resize(cur_pts, 1);
    plane_coef_.resize(cur_pts, Vec4f::Zero());

    const auto pred_state = kf_.GetX();
    // pred_state.pos_ = state_point_.pos_;  // 假定位置不动行不行,防止速度漂移
    // kf_.ChangeX(pred_state);

    const TicToc lidar_update_timer;
    const bool matched = kf_.Update(ESKF::ObsType::LIDAR, 1.0);
    Timer::RecordTime("    Lidar update", lidar_update_timer.toc());
    SyncStateAndPrediction(p_imu_->GetLastPropagationTime());

    if (!matched) {
        NotifyLIOData(scan_undistort_, state_point_);
        NotifyResult(state_point_, LIOUpdateType::kPrediction, false);
        LOG(WARNING) << "LIDAR update failed, keeping prediction.";
        return false;
    }

    const double delta_translation = (pred_state.pos_ - state_point_.pos_).norm();
    const double delta_rotation_deg = (pred_state.rot_.inverse() * state_point_.rot_).log().norm() * 180.0 / M_PI;
    const double delta_velocity = (pred_state.vel_ - state_point_.vel_).norm();

    const double current_speed = state_point_.vel_.norm();

    // LOG(INFO) << "[ mapping ]: In num: " << scan_undistort_->points.size() << " down " << cur_pts
    //           << " Map grid num: " << ivox_->NumValidGrids() << " effect num : " << effect_feat_surf_ << ", "
    //           << effect_feat_icp_;
    // LOG(INFO) << "delta trans: " << (pred_state.pos_ - state_point_.pos_).transpose()
    //           << ", ang: " << delta_rotation_deg;

    // LOG(INFO) << "P diag: " << kf_.GetP().diagonal().transpose();

    // Vec3d v_from_last = (state_point_.pos_ - last_state.pos_) / (state_point_.timestamp_ - last_state.timestamp_);
    // LOG(INFO) << "v from last: " << v_from_last.transpose();

    // if (delta_velocity > 1.0 || current_speed > 4.0) {
    //     LOG(ERROR) << "detected very large vel change, last: " << last_state.vel_.transpose()
    //                << ", pred: " << pred_state.vel_.transpose() << ", cur:" << state_point_.vel_.transpose();
    //     LOG(ERROR) << "please check";
    // }

    /// Keyframe selection remains inside the frontend, but IDs belong to PoseGraph.
    last_keyframe_selected_ = SelectKeyframe();

    NotifyLIOData(scan_down_body_, state_point_);
    NotifyResult(state_point_, LIOUpdateType::kScanMatched, last_keyframe_selected_);

    // LOG(INFO) << "LIO state: " << state_point_.pos_.transpose() << ", yaw "
    //           << state_point_.rot_.angleZ<double>() * 180 / M_PI << ", vel: " << state_point_.vel_.transpose()
    //           << ", grav: " << state_point_.grav_.transpose() << ", grav norm: " << state_point_.grav_.norm();

    return true;
}

bool LaserMapping::AdvanceImuPrediction(const IMUPtr& imu) {
  if (!prediction_callback_ || !p_imu_->IsIMUInited() || !last_prediction_imu_) {
    return false;
  }
  const double dt = imu->timestamp - kf_imu_.GetX().timestamp_;
  if (dt <= 0) {
    return false;
  }
  const Vec3d gyro =
      0.5 * (last_prediction_imu_->angular_velocity + imu->angular_velocity);
  const Vec3d acceleration =
      0.5 * (last_prediction_imu_->linear_acceleration + imu->linear_acceleration);
  kf_imu_.Predict(dt, p_imu_->Q_, gyro, acceleration);
  last_prediction_imu_ = imu;
  return true;
}

void LaserMapping::RebuildImuPrediction() {
  if (!prediction_callback_) {
    return;
  }
  kf_imu_ = kf_;
  last_prediction_imu_ = p_imu_->GetLastImu();
  for (const auto& imu : imu_buffer_) {
    AdvanceImuPrediction(imu);
  }
}

bool LaserMapping::IsWheelOdomEnabled() const {
  return options_.is_in_slam_mode_ && wheel_options_.fusion_enabled;
}

void LaserMapping::SyncStateAndPrediction(double scan_end_time) {
  if (scan_end_time <= 0) return;
  kf_.SetTime(scan_end_time);
  state_point_ = kf_.GetX();
  RebuildImuPrediction();
}

bool LaserMapping::SelectKeyframe() {
    if (!scan_undistort_ || scan_undistort_->empty()) {
        return false;
    }

    const LIOState state = ToLIOState(state_point_);
    if (!keyframe_selector_.Select(state)) {
        return false;
    }

    // LOG(INFO) << "Add keyframe, state: " << state_point_.pos_.transpose()
    //           << ", time: " << std::setprecision(14) << state_point_.timestamp_;

    // 有keyframes时更新local map
    Timer::Evaluate([&, this]() { MapIncremental(); }, "    Incremental Mapping");

    if (!options_.is_in_slam_mode_) {
        LIOResult selected_result;
        selected_result.state = state;
        selected_result.cloud = scan_undistort_;
        selected_result.keyframe_selected = true;
        scan_accumulator_.AddSelected(selected_result);
    }

    return true;
}

bool LaserMapping::ProcessPointCloud(const CloudPtr& scan) {
    const double timestamp = math::ToSec(scan->header.stamp);
    if (timestamp <= 0.0) {
        LOG(ERROR) << "invalid lidar timestamp: " << timestamp;
        return false;
    }

    UL lock(mtx_buffer_);
    scan_count_++;
    if (timestamp < last_timestamp_lidar_) {
        LOG(ERROR) << "lidar loop back, dt: " << timestamp - last_timestamp_lidar_;
        return false;
    }

    lidar_buffer_.push_back(scan);
    last_timestamp_lidar_ = timestamp;
    return true;
}

bool LaserMapping::SyncPackages() {
    if (lidar_buffer_.empty() || imu_buffer_.empty()) {
        LOG(INFO) << "lidar or imu is empty";
        return false;
    }

    /*** push a lidar scan ***/
    if (!lidar_pushed_) {
        const auto& scan = lidar_buffer_.front();
        measures_.scan_ = scan;
        measures_.lidar_begin_time_ = math::ToSec(scan->header.stamp);
        if (measures_.scan_->points.size() <= 1) {
            LOG(WARNING) << "Too few input point cloud!";
            lidar_end_time_ = measures_.lidar_begin_time_ + lidar_mean_scantime_;
        } else if (measures_.scan_->points.back().time < 0.5 * lidar_mean_scantime_) {
            lidar_end_time_ = measures_.lidar_begin_time_ + lidar_mean_scantime_;
        } else {
            scan_num_++;
            lidar_end_time_ = measures_.lidar_begin_time_ +
                              measures_.scan_->points.back().time;

            lidar_mean_scantime_ +=
                (measures_.scan_->points.back().time - lidar_mean_scantime_) / scan_num_;

            if ((lidar_end_time_ - measures_.lidar_begin_time_) > 5 * lo::lidar_time_interval) {
                /// timestamp 有异常
                lidar_end_time_ = measures_.lidar_begin_time_ + lo::lidar_time_interval;
                lidar_mean_scantime_ = lo::lidar_time_interval;
            }
        }

        lo::lidar_time_interval = lidar_mean_scantime_;

        // LOG(INFO) << "recompute lidar end time: " << std::setprecision(14) << lidar_end_time_;
        measures_.lidar_end_time_ = lidar_end_time_;
        lidar_pushed_ = true;
    }

    if (last_timestamp_imu_ < lidar_end_time_) {
        LOG(WARNING) << "Waiting for IMU: latest=" << std::setprecision(14)
                     << last_timestamp_imu_ << ", scan_end=" << lidar_end_time_;
        return false;
    }

    /*** push imu_ data, and pop from imu_ buffer ***/
    measures_.imu_.clear();
    while (!imu_buffer_.empty() &&
           imu_buffer_.front()->timestamp <= lidar_end_time_) {
        measures_.imu_.push_back(imu_buffer_.front());
        imu_buffer_.pop_front();
    }

    measures_.odom_.clear();
    while (!odom_buffer_.empty() &&
           odom_buffer_.front()->timestamp <= lidar_end_time_) {
      measures_.odom_.push_back(std::move(odom_buffer_.front()));
      odom_buffer_.pop_front();
    }
    last_synced_odom_time_ = std::max(last_synced_odom_time_, lidar_end_time_);

    lidar_buffer_.pop_front();
    lidar_pushed_ = false;

    // LOG(INFO) << "sync: " << std::setprecision(14) << measures_.lidar_begin_time_ << ", " <<
    // measures_.lidar_end_time_;

    return true;
}

void LaserMapping::MapIncremental() {
    PointVector points_to_add;
    PointVector point_no_need_downsample;

    size_t cur_pts = scan_down_body_->size();
    points_to_add.reserve(cur_pts);
    point_no_need_downsample.reserve(cur_pts);

    std::vector<size_t> index(cur_pts);
    for (size_t i = 0; i < cur_pts; ++i) {
        index[i] = i;
    }

    std::for_each(index.begin(), index.end(), [&](const size_t &i) {
        /* transform to world frame */
        PointBodyToWorld(scan_down_body_->points[i], scan_down_world_->points[i]);

        /* decide if need add to map */
        PointType &point_world = scan_down_world_->points[i];
        if (!nearest_points_[i].empty() && flg_EKF_inited_) {
            const PointVector &points_near = nearest_points_[i];

            Eigen::Vector3f center =
                ((point_world.getVector3fMap() / filter_size_map_min_).array().floor() + 0.5) * filter_size_map_min_;

            Eigen::Vector3f dis_2_center = points_near[0].getVector3fMap() - center;

            if (fabs(dis_2_center.x()) > 0.5 * filter_size_map_min_ &&
                fabs(dis_2_center.y()) > 0.5 * filter_size_map_min_ &&
                fabs(dis_2_center.z()) > 0.5 * filter_size_map_min_) {
                point_no_need_downsample.emplace_back(point_world);
                return;
            }

            bool need_add = true;
            float dist = math::calc_dist(point_world.getVector3fMap(), center);
            if (points_near.size() >= fasterlio::NUM_MATCH_POINTS) {
                for (int readd_i = 0; readd_i < fasterlio::NUM_MATCH_POINTS; readd_i++) {
                    if (math::calc_dist(points_near[readd_i].getVector3fMap(), center) < dist + 1e-6) {
                        need_add = false;
                        break;
                    }
                }
            }

            if (need_add) {
                points_to_add.emplace_back(point_world);  // FIXME 这并发可能有点问题
            }
        } else {
            points_to_add.emplace_back(point_world);
        }
    });

    Timer::Evaluate(
        [&, this]() {
            ivox_->AddPoints(points_to_add);
            ivox_->AddPoints(point_no_need_downsample);
        },
        "    IVox Add Points");
}

/**
 * Lidar point cloud registration
 * will be called by the eskf custom observation model
 * compute point-to-plane residual here
 * @param s kf state
 * @param ekfom_data H matrix
 */
void LaserMapping::LidarObsModel(NavState& s, ESKF::CustomObservationModel& obs) {
  int cnt_pts = scan_down_body_->size();

  std::vector<size_t> index(cnt_pts);
  for (size_t i = 0; i < index.size(); ++i) {
    index[i] = i;
  }

    // LOG(INFO) << "obs from state: " << s.pos_.transpose() << ", " << s.rot_.unit_quaternion().coeffs().transpose();

    Timer::Evaluate(
        [&, this]() {
            Mat3f R_wi = s.rot_.matrix().cast<float>();
            Vec3f t_wi = s.pos_.cast<float>();

            std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const size_t &i) {
                PointType &point_body = scan_down_body_->points[i];
                PointType &point_world = scan_down_world_->points[i];

                /* transform to world frame */
                Vec3f p_body = point_body.getVector3fMap();
                point_world.getVector3fMap() = R_wi * p_body + t_wi;
                point_world.intensity = point_body.intensity;

                auto &points_near = nearest_points_[i];
                points_near.clear();

                /** Find the closest surfaces in the map **/
                ivox_->GetClosestPoint(point_world, points_near, fasterlio::NUM_MATCH_POINTS);
                point_selected_surf_[i] = points_near.size() >= fasterlio::MIN_NUM_MATCH_POINTS;

                point_selected_icp_[i] = point_selected_surf_[i];

                /// 能找到3个点以上，则估计平面
                if (point_selected_surf_[i]) {
                    point_selected_surf_[i] =
                        math::esti_plane(plane_coef_[i], points_near, fasterlio::ESTI_PLANE_THRESHOLD);
                }

                /// 计算平面阈值
                if (point_selected_surf_[i]) {
                    auto temp = point_world.getVector4fMap();
                    temp[3] = 1.0;
                    float pd2 = plane_coef_[i].dot(temp);

                    if ((p_body - offset_t_lidar_fixed_.cast<float>()).norm() > 81 * pd2 * pd2) {
                        point_selected_surf_[i] = true;
                        residuals_[i] = pd2;
                    } else {
                        point_selected_surf_[i] = false;
                    }
                }
            });
        },
        "    LidarObsModel (Lidar Match)");

    effect_feat_surf_ = 0;
    effect_feat_icp_ = 0;

    corr_pts_.resize(cnt_pts);
    corr_norm_.resize(cnt_pts);
    for (int i = 0; i < cnt_pts; i++) {
        if (point_selected_surf_[i]) {
            corr_norm_[effect_feat_surf_] = plane_coef_[i];
            corr_pts_[effect_feat_surf_] = scan_down_body_->points[i].getVector4fMap();
            corr_pts_[effect_feat_surf_][3] = residuals_[i];

            effect_feat_surf_++;
        }

        if (point_selected_icp_[i]) {
            effect_feat_icp_++;
        }
    }

    corr_pts_.resize(effect_feat_surf_);
    corr_norm_.resize(effect_feat_surf_);

    if (effect_feat_surf_ < 20) {
        obs.valid_ = false;
        LOG(WARNING) << "No enough effective surface points: " << effect_feat_surf_ << ", icp: " << effect_feat_icp_
                     << ", required: " << 20;
        return;
    }

    index.resize(effect_feat_surf_);
    const Mat3f Rt = s.rot_.matrix().transpose().cast<float>();

    /// 点面ICP部分
    obs.HTH_.setZero();
    obs.HTr_.setZero();

    std::vector<Mat6d> JTJ(effect_feat_surf_);
    std::vector<Vec6d> JTr(effect_feat_surf_);

    std::vector<double> res_sq(index.size());

    std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const size_t &i) {
        Vec3f point_this = corr_pts_[i].head<3>();
        Mat3f point_crossmat = math::SKEW_SYM_MATRIX(point_this);

        /*** get the normal vector of closest surface/corner ***/
        Vec3f norm_vec = corr_norm_[i].head<3>();

        /*** calculate the Measurement Jacobian matrix H ***/
        Vec3f C(Rt * norm_vec);
        Vec3f A(point_crossmat * C);

        Eigen::Matrix<double, 1, ESKF::pose_obs_dim_> J;
        J.setZero();
        J << norm_vec[0], norm_vec[1], norm_vec[2], A[0], A[1], A[2];

        float res = -corr_pts_[i][3];

        // double w = huber_weight(res);
        double w = 1.0;

        JTJ[i] = (J.transpose() * J).eval() * w;
        JTr[i] = J.transpose() * res * w;

        res_sq[i] = res * res;
    });

    for (int i = 0; i < index.size(); ++i) {
        obs.HTH_.topLeftCorner<ESKF::pose_obs_dim_, ESKF::pose_obs_dim_>() += JTJ[i] * options_.plane_icp_weight_;
        obs.HTr_.head<ESKF::pose_obs_dim_>() += JTr[i] * options_.plane_icp_weight_;
    }

    if (!res_sq.empty()) {
        std::sort(res_sq.begin(), res_sq.end());
        obs.lidar_residual_mean_ = res_sq[res_sq.size() / 2];
        obs.lidar_residual_max_ = res_sq[res_sq.size() - 1];
        // LOG(INFO) << "residual mean: " << obs.lidar_residual_mean_ << ", max: " << obs.lidar_residual_max_
        //           << ", 85%: " << res_sq[res_sq.size() * 0.85];
    }

    /// 点到点ICP部分

    if (options_.enable_icp_part_) {
        JTJ.resize(cnt_pts);
        JTr.resize(cnt_pts);

        std::vector<size_t> index(cnt_pts);
        for (size_t i = 0; i < index.size(); ++i) {
            index[i] = i;
        }

        std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const size_t &i) {
            if (point_selected_icp_[i] == false) {
                return;
            }

            Vec3d q = scan_down_body_->points[i].getVector3fMap().cast<double>();
            Vec3d qs = scan_down_world_->points[i].getVector3fMap().cast<double>();

            Eigen::Matrix<double, 3, ESKF::pose_obs_dim_> J;
            J.setZero();

            /// translation 部分
            J.block<3, 3>(0, 0) = Mat3d::Identity();

            /// rotation 部分
            J.block<3, 3>(0, 3) = -s.rot_.matrix() * SO3::hat(q);

            Vec3d e = qs - nearest_points_[i][0].getVector3fMap().cast<double>();

            if (e.norm() > 0.5) {
                point_selected_icp_[i] = false;
                return;
            }

            JTJ[i] = J.transpose() * J;
            JTr[i] = -J.transpose() * e;
        });

        for (int i = 0; i < cnt_pts; ++i) {
            if (point_selected_icp_[i] == false) {
                continue;
            }
            obs.HTH_.topLeftCorner<ESKF::pose_obs_dim_, ESKF::pose_obs_dim_>() += JTJ[i] * options_.icp_weight_;
            obs.HTr_.head<ESKF::pose_obs_dim_>() += JTr[i] * options_.icp_weight_;
        }
    }
}

///////////////////////////  private method /////////////////////////////////////////////////////////////////////

}  // namespace lightning
