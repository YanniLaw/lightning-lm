#pragma once

#include <atomic>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "common/imu.h"
#include "common/odom.h"
#include "common/sensor_data.h"
#include "core/lio/lio.h"
#include "core/lio/lio_result.h"
#include "core/localization/localization_result.h"
#include "core/system/async_message_process.h"

/// 预声明
namespace lightning {

class TiledMap;

namespace loc {

class LidarLoc;
class PGO;

/**
 * 实时定位接口实现
 */
class Localization {
   public:
    struct Options {
        Options() {}

        bool online_mode_ = false;  // 在线模式还是离线模式
        bool with_ui_ = false;      // 是否请求外层UI消费者

        /// 参数
        SE3 T_body_lidar_;

        bool enable_lidar_odom_skip_ = false;  // 是否允许激光里程计跳帧
        int lidar_odom_skip_num_ = 1;          // 如果允许跳帧，跳多少帧
        bool enable_lidar_loc_skip_ = true;    // 是否允许激光定位跳帧
        bool enable_lidar_loc_rviz_ = false;   // 是否允许调试用rviz
        int lidar_loc_skip_num_ = 4;           // 如果允许跳帧，跳多少帧
        bool loc_on_kf_ = false;
    };

    Localization(Options options = Options());
    ~Localization() = default;

    /// 直接读包时可按配置从地图功能点初始化。
    bool Init(const std::string& yaml_path, const std::string& global_map_path,
              std::string* error = nullptr);
    /// 加载地图并启动 LIO，等待外部初值。
    bool InitWithMap(const std::string& config_path, const std::string& map_path,
                     std::string* error = nullptr);
    bool IsCurrentMap(const std::string& map_path) const;

    /// Process a transport-independent lidar scan.
    bool ProcessLidar(const CloudPtr& scan, double end_time = 0.0);

    /// Process an internal IMU sample.
    void ProcessIMU(const IMUPtr& imu);

    /// Process a wheel-center velocity sample expressed in IMU axes.
    void ProcessWheelOdometry(const OdomPtr& odom);

    bool IsWaitingForInitialPose() const {
        return lio_ && initialization_state_ == InitializationState::kWaitingForPose;
    }
    bool ValidateInitialPose(const SE3& pose, std::string* error) const;
    /// 首次设值复用 LIO。重设前调用方需先停止传感器输入。
    bool SetInitialPose(const SE3& pose, std::string* error);
    void SetExternalPose(const Eigen::Quaterniond& q, const Eigen::Vector3d& t);

    /// 结束，保存临时地图
    void Finish();

    /// 异步处理函数
    void LidarLocProcCloud(const LidarScan& scan);

    using ResultCallback = std::function<void(const LocalizationResult& result)>;
    using LocStateCallback = std::function<void(LocalizationStatus status)>;
    using NavStateCallback = std::function<void(const NavState&)>;
    using RecentPoseCallback = std::function<void(const SE3&)>;
    using CurrentScanCallback = std::function<void(const CloudConstPtr&, const LIOState&)>;
    using MatchedScanCallback = std::function<void(const CloudPtr&, const SE3&)>;
    using MapUpdateCallback =
        std::function<void(const std::map<int, CloudPtr>&, const std::map<int, CloudPtr>&)>;

    void SetResultCallback(ResultCallback callback) { result_callback_ = std::move(callback); }
    void SetLocStateCallback(LocStateCallback callback) { loc_state_callback_ = std::move(callback); }
    void SetNavStateCallback(NavStateCallback callback) {
        nav_state_callback_ = std::move(callback);
    }
    void SetRecentPoseCallback(RecentPoseCallback callback) {
        recent_pose_callback_ = std::move(callback);
    }
    void SetCurrentScanCallback(CurrentScanCallback callback, LIO::DisplayCloudCheck needs_display_cloud = {}) {
        current_scan_callback_ = std::move(callback);
        needs_display_cloud_ = std::move(needs_display_cloud);
    }
    void SetMatchedScanCallback(MatchedScanCallback callback) { matched_scan_callback_ = std::move(callback); }
    void SetMapUpdateCallback(MapUpdateCallback callback);

    // void SetPathCallback(std::function<void(const nav_msgs::msg::Path& path)>&& callback);
   private:
    enum class InitializationState { kWaitingForPose, kInitializing, kTracking };

    // 负责初始化并启动定位算法涉及的各个模块
    bool StartTracking(std::string* error);
    // 负责停止当前这一轮定位算法并释放相关资源(不会释放地图)
    void StopTracking();
    void HandleLIOPrediction(const LIOState& state);
    void HandleLIOResult(const LIOResult& result);

    /// 模块  ========================================================================================================
    std::mutex global_mutex_;  // 防止处理过程中被重复init
    Options options_;
    std::string config_path_;
    std::shared_ptr<TiledMap> map_;

    /// 前端
    std::unique_ptr<LIO> lio_ = nullptr;

    // pose graph
    std::shared_ptr<PGO> pgo_ = nullptr;

    // lidar localization
    std::shared_ptr<LidarLoc> lidar_loc_;

    /// TODO async 处理
    sys::AsyncMessageProcess<LidarScan> lidar_loc_proc_cloud_;  // lidar loc 处理点云
    bool last_scan_parked_ = false;

    /// 结果数据 =====================================================================================================
    std::atomic<InitializationState> initialization_state_{InitializationState::kWaitingForPose};
    LocalizationResult loc_result_;

    /// 框架相关
    ResultCallback result_callback_;
    LocStateCallback loc_state_callback_;
    NavStateCallback nav_state_callback_;
    RecentPoseCallback recent_pose_callback_;
    CurrentScanCallback current_scan_callback_;
    LIO::DisplayCloudCheck needs_display_cloud_;
    MatchedScanCallback matched_scan_callback_;
    MapUpdateCallback map_update_callback_;

    /// 输入检查
    double last_imu_time_ = 0;
    double last_cloud_time_ = 0;
};
}  // namespace loc

}  // namespace lightning
