//
// Created by xiang on 25-6-23.
//

#ifndef LIGHTNING_G2P5_H
#define LIGHTNING_G2P5_H

#include "common/eigen_types.h"
#include "common/grid_map_data.h"
#include "common/keyframe.h"
#include "core/g2p5/g2p5_map.h"
#include "core/maps/keyframe_map.h"

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

namespace lightning::g2p5 {

/**
 * 地图渲染部分+3转2的部分
 *
 * g2p5 是一个2.5D地图模块，它计算从雷达中心点出发，打到障碍物部分的射线，然后进行occupancy map投影。
 * 可以很方便地将g2p5转换成opencv或者ros格式的地图进行发布和存储
 *
 * 以 IMU 原点为参考，按地图的水平轴投影。地面可按帧估计，也可指定相对原点的高度。
 * 比如 IMU 原点离地 1 m，默认地面高度为 -1.0。
 * 在地面上方一定区间内的点云才会参与栅格地图的计算，默认取 (min_floor, max_floor)
 * 之间的点云，比如地面以上的0.5至1.0米的障碍物 那么取 min_floor = 0.5, max_floor = 1.0
 *
 * 如果想过滤掉天花板，应该将max_floor适当设小一点
 *
 * 如果是这个区间的障碍物，g2p5会模拟一条从雷达高度的点射向障碍物点，并计算沿途的射线高度
 * 如果栅格中的物体高度低于此射线，则不会被刷新；如果高于此射线，则会被刷白
 *
 * 在lightning-lm中，栅格地图仅用于显示和存储（输出给导航），并不用于定位，所以默认不需要过高的分辨率
 *
 * 地图渲染主要有两个步骤组成：
 * 1. 前端在计算完关键帧时，会立即更新到最新的地图上，此时应该发布最新的地图
 * 2. 后端在发现回环时，触发一次地图重绘过程。由于重绘时间较长，需要在重绘完成后再放到1,
 * 此时1仍然是活跃的，仍然会发布地图
 *
 * g2p5的3转2目前角分辨率精度较低，但速度很快，正常情况一帧点云应该在10ms以内
 */
class G2P5 {
   public:
    struct Options {
        Options() {}

        bool online_mode_ = true;  // 是否为在线模式
        bool esti_floor_ = false;  // 是否需要估计地面

        double lidar_height_ = 0.0;  // 雷达的安装高度

        double default_floor_height_ = -1.0;  // 默认的地面高度(通常在雷达下方)
        double min_th_floor_ = 0.5;           /// 距离地面这个高的障碍物讲被扫入栅格地图中
        double max_th_floor_ = 1.2;           /// 距离地面这个高的障碍物讲被扫入栅格地图中
        float usable_scan_range_ = 50.0;      // 用于计算栅格地图的最远障碍物距离

        double grid_map_resolution_ = 0.1;  // 栅格地图的分辨率，室外建议为0.1，室内可以用0.05

        bool verbose_ = true;
    };

    explicit G2P5(Options options = Options()) : options_(options) {}
    ~G2P5();

    using MapUpdateCallback = std::function<void(GridMapDataPtr map)>;

    /// 从yaml中读取配置信息
    void Init(std::string yaml_path);

    /// 当地图发生改变时，可以向外发布，在这里设置它的回调
    void SetMapUpdateCallback(MapUpdateCallback callback);

    /// 退出渲染器
    void Quit();

    /// 增加一个关键帧，该关键帧会放到关键帧队列中
    void PushKeyframe(Keyframe::Ptr kf);
    void PushKeyframe(MapKeyframe keyframe);

    /// Update registered poses and redraw only when the projected map changes.
    void RedrawGlobalMap(MapSnapshot snapshot);

    /// 获取最新的地图
    G2P5MapPtr GetNewestMap();

    /// 使用同一次位姿图快照独立绘制保存用栅格。
    GridMapDataPtr BuildGridMap(const std::vector<MapKeyframe>& keyframes, bool use_lio_pose) const;

    /// 设置是否需要最快渲染速度
    bool SetParallelRendering(bool enable_parallel = false) {
        parallel_render_ = enable_parallel;
        return true;
    }

    /// 查看后台全图重绘是否仍在处理或等待交付
    bool IsBusy() { return is_busy_; }

   private:
    struct RedrawnMap {
        std::shared_ptr<const MapSnapshot> snapshot;
        G2P5MapPtr grid;
    };

    bool AddScanToMap(const PointCloudType& cloud, const SE3& pose, G2P5Map& map) const;
    // Called with map_mutex_ held.
    bool HasPendingFrames() const;
    bool RenderNextKeyframe();
    bool ProjectionChanged(const SE3& previous, const SE3& current) const;

    void RenderFront();
    void RunFrontend();
    void RenderBack();

    Vec4d GetFloorPlane(const PointCloudType& cloud, const Mat3d& rotation) const;

    Options options_;

    std::atomic_bool parallel_render_ = false;  // 是否需要并行渲染
    std::atomic_bool is_busy_ = false;          // 是否仍有未渲染完的
    std::atomic_bool quit_flag_ = false;        // 退出标记位

    std::mutex map_mutex_;
    std::mutex render_front_mutex_;
    std::condition_variable render_condition_;
    MapUpdateCallback map_update_cb_;
    std::vector<MapKeyframe> keyframes_;
    // A prefix of keyframes_, with the poses actually used for the active grid.
    std::vector<std::optional<SE3>> rendered_poses_;
    G2P5MapPtr frontend_map_;
    std::uint64_t last_optimization_version_ = 0;
    std::shared_ptr<const MapSnapshot> redraw_target_;
    std::shared_ptr<const MapSnapshot> pending_redraw_;
    std::optional<RedrawnMap> redrawn_map_;
    std::thread draw_frontend_map_thread_;
    std::thread draw_backend_map_thread_;
};

}  // namespace lightning::g2p5

#endif  // LIGHTNING_G2P5_H
