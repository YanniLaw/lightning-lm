//
// Created by xiang on 25-6-23.
//

#include "core/g2p5/g2p5.h"
#include "common/constant.h"

#include <pcl/ModelCoefficients.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <array>
#include <cmath>
#include <iterator>
#include <map>
#include <pcl/segmentation/impl/sac_segmentation.hpp>
#include <utility>

#include "utils/tic_toc.h"
#include "utils/timer.h"
#include "yaml-cpp/yaml.h"

namespace lightning::g2p5 {

G2P5::~G2P5() { Quit(); }

void G2P5::Quit() {
    {
        UL lock(map_mutex_);
        quit_flag_ = true;
    }
    render_condition_.notify_all();
    if (draw_frontend_map_thread_.joinable()) {
        draw_frontend_map_thread_.join();
    }
    if (draw_backend_map_thread_.joinable()) {
        draw_backend_map_thread_.join();
    }
}

void G2P5::SetMapUpdateCallback(MapUpdateCallback callback) {
    UL lock(map_mutex_);
    map_update_cb_ = std::move(callback);
}

void G2P5::PushKeyframe(Keyframe::Ptr keyframe) {
    if (keyframe) {
        PushKeyframe({keyframe->GetID(), keyframe->GetState().timestamp_,
                      keyframe->GetCloud(), keyframe->GetLIOPose(),
                      keyframe->GetOptPose()});
    }
}

void G2P5::PushKeyframe(MapKeyframe keyframe) {
    {
        UL lock(map_mutex_);
        if (quit_flag_ || !keyframe.cloud) {
            return;
        }
        keyframes_.push_back(std::move(keyframe));
    }
    if (options_.online_mode_) {
        render_condition_.notify_all();
    } else {
        RenderFront();
    }
}

bool G2P5::HasPendingFrames() const {
    return redrawn_map_ || rendered_poses_.size() < keyframes_.size();
}

bool G2P5::RenderNextKeyframe() {
    const auto& keyframe = keyframes_[rendered_poses_.size()];
    if (AddScanToMap(*keyframe.cloud, keyframe.optimized_pose, *frontend_map_)) {
        rendered_poses_.emplace_back(keyframe.optimized_pose);
        return true;
    }
    rendered_poses_.emplace_back(std::nullopt);
    LOG(WARNING) << "Failed to rasterize keyframe " << keyframe.id;
    return false;
}

void G2P5::RunFrontend() {
    while (true) {
        {
            UL lock(map_mutex_);
            render_condition_.wait(lock, [this] { return quit_flag_ || HasPendingFrames(); });
            if (quit_flag_) {
                return;
            }
        }
        RenderFront();
    }
}

void G2P5::RenderFront() {
    // The frontend also delivers finished redraws so grid callbacks keep their order.
    UL render_lock(render_front_mutex_);
    G2P5MapPtr map;
    MapUpdateCallback callback;
    std::size_t render_until;
    bool changed = false;
    {
        UL lock(map_mutex_);
        if (quit_flag_ || !HasPendingFrames()) {
            return;
        }
        if (redrawn_map_) {
            const std::size_t previous_count = rendered_poses_.size();
            frontend_map_ = std::move(redrawn_map_->grid);
            rendered_poses_.clear();
            for (const auto& keyframe : redrawn_map_->snapshot->keyframes) {
                rendered_poses_.emplace_back(keyframe.optimized_pose);
            }
            // Keep already published tail frames visible across the swap.
            while (rendered_poses_.size() < previous_count) {
                RenderNextKeyframe();
            }
            redrawn_map_.reset();
            redraw_target_.reset();
            is_busy_ = false;
            changed = true;
        }
        render_until = keyframes_.size();
    }

    const TicToc mapping_timer;
    // Limit each lock to one scan so graph updates can run between scans.
    while (true) {
        UL lock(map_mutex_);
        if (quit_flag_ || redrawn_map_ || rendered_poses_.size() == render_until) {
            break;
        }
        changed |= RenderNextKeyframe();
    }
    Timer::RecordTime("G2P5 Occupancy Mapping", mapping_timer.toc());

    {
        UL lock(map_mutex_);
        if (changed && !quit_flag_ && map_update_cb_) {
            map = frontend_map_;
            callback = map_update_cb_;
        }
    }
    if (callback) {
        const TicToc output_timer;
        callback(map->ToGridData());
        Timer::RecordTime("G2P5 grid output", output_timer.toc());
    }
}

bool G2P5::ProjectionChanged(const SE3& previous, const SE3& current) const {
    const double translation =
        (current.translation() - previous.translation()).head<2>().norm();
    const double angle = (previous.so3().inverse() * current.so3()).log().norm();
    const double rotation = 2.0 * options_.usable_scan_range_ * std::sin(0.5 * angle);
    return translation + rotation > 0.5 * options_.grid_map_resolution_;
}

void G2P5::RedrawGlobalMap(MapSnapshot snapshot) {
    {
        UL lock(map_mutex_);
        if (quit_flag_ || snapshot.version <= last_optimization_version_ ||
            snapshot.keyframes.size() != keyframes_.size()) {
            return;
        }

        bool redraw = false;
        // While a redraw is in flight, compare its prefix with the new poses.
        // A correction back toward the active grid can still supersede that redraw.
        for (std::size_t i = 0; i < keyframes_.size(); ++i) {
            const auto& pose = snapshot.keyframes[i].optimized_pose;
            if (redraw_target_ && i < redraw_target_->keyframes.size()) {
                redraw |= ProjectionChanged(redraw_target_->keyframes[i].optimized_pose, pose);
            } else if (i < rendered_poses_.size() && rendered_poses_[i]) {
                redraw |= ProjectionChanged(*rendered_poses_[i], pose);
            }
            keyframes_[i].optimized_pose = pose;
        }
        last_optimization_version_ = snapshot.version;
        if (!redraw) {
            return;
        }

        redraw_target_ = std::make_shared<MapSnapshot>(std::move(snapshot));
        pending_redraw_ = redraw_target_;
        redrawn_map_.reset();
        is_busy_ = true;
    }
    render_condition_.notify_all();
}

void G2P5::RenderBack() {
    while (true) {
        std::shared_ptr<const MapSnapshot> snapshot;
        {
            UL lock(map_mutex_);
            render_condition_.wait(lock, [this] { return quit_flag_ || pending_redraw_; });
            if (quit_flag_) {
                return;
            }
            snapshot = std::move(pending_redraw_);
        }

        G2P5Map::Options options;
        options.resolution_ = options_.grid_map_resolution_;
        auto grid = std::make_shared<G2P5Map>(options);
        bool success = true;
        const TicToc redraw_timer;
        for (const auto& keyframe : snapshot->keyframes) {
            if (quit_flag_ || !AddScanToMap(*keyframe.cloud, keyframe.optimized_pose, *grid)) {
                success = false;
                break;
            }
        }
        Timer::RecordTime("G2P5 Global Redraw", redraw_timer.toc());

        {
            UL lock(map_mutex_);
            if (quit_flag_ || snapshot != redraw_target_) {
                continue;
            }
            if (!success) {
                LOG(WARNING) << "Failed to redraw grid map at graph version " << snapshot->version;
                redraw_target_.reset();
                is_busy_ = false;
                continue;
            }
            redrawn_map_ = RedrawnMap{std::move(snapshot), std::move(grid)};
        }
        if (options_.online_mode_) {
            render_condition_.notify_all();
        } else {
            RenderFront();
        }
    }
}

G2P5MapPtr G2P5::GetNewestMap() {
    UL lock(map_mutex_);
    return frontend_map_ && !frontend_map_->IsEmpty() ? frontend_map_->MakeDeepCopy() : nullptr;
}

GridMapDataPtr G2P5::BuildGridMap(const std::vector<MapKeyframe>& keyframes, bool use_lio_pose) const {
    G2P5Map::Options options;
    options.resolution_ = options_.grid_map_resolution_;
    G2P5Map map(options);
    for (const auto& keyframe : keyframes) {
        const SE3& pose = use_lio_pose ? keyframe.lio_pose : keyframe.optimized_pose;
        if (!keyframe.cloud || !AddScanToMap(*keyframe.cloud, pose, map)) {
            return nullptr;
        }
    }
    return map.IsEmpty() ? nullptr : map.ToGridData();
}

bool G2P5::AddScanToMap(const PointCloudType& cloud, const SE3& pose, G2P5Map& map) const {
    const Mat3d rotation = pose.rotationMatrix();
    const Vec2d origin = pose.translation().head<2>();
    const Vec4d floor = GetFloorPlane(cloud, rotation);
    const double min_height = options_.min_th_floor_;
    const double max_height = options_.max_th_floor_;

    // XY is in the map frame. Z stores height above this scan's ground plane.
    std::array<std::map<double, Vec3d>, 360> rays;
    std::vector<Vec3d> obstacles;
    Vec2d min_xy = origin;
    Vec2d max_xy = origin;
    for (const auto& point : cloud) {
        const Vec3d level = rotation * point.getVector3fMap().cast<double>();
        const double range = level.head<2>().norm();
        if (!level.allFinite() || range <= 0.0 || range > options_.usable_scan_range_) {
            continue;
        }
        const double height = floor.head<3>().dot(level) + floor.w();
        if (height <= -min_height || height >= max_height) {
            continue;
        }
        const Vec2d xy = origin + level.head<2>();
        min_xy = min_xy.cwiseMin(xy);
        max_xy = max_xy.cwiseMax(xy);
        const Vec3d sample(xy.x(), xy.y(), height);
        if (height > min_height) {
            obstacles.push_back(sample);
        }
        const double angle = std::atan2(level.y(), level.x()) * constant::kRAD2DEG;
        const int sector = (static_cast<int>(std::lround(angle)) + 360) % 360;
        rays[sector].emplace(range, sample);
    }

    float min_x, min_y, max_x, max_y;
    map.GetMinAndMax(min_x, min_y, max_x, max_y);
    if (map.IsEmpty() || min_xy.x() < min_x || min_xy.y() < min_y ||
        max_xy.x() >= max_x || max_xy.y() >= max_y) {
        // Keep a margin for subsequent observations. Resize preserves all existing cells.
        if (!map.Resize(min_xy.x() - 1.0, min_xy.y() - 1.0, max_xy.x() + 1.0, max_xy.y() + 1.0)) {
            return false;
        }
    }

    for (const Vec3d& point : obstacles) {
        map.SetHitPoint(point.x(), point.y(), true, point.z());
    }

    for (const auto& ray : rays) {
        if (ray.size() < 2) {
            continue;
        }
        // Walk inward to the first obstacle with observed ground in front of it.
        auto endpoint = ray.rbegin();
        for (auto it = ray.rbegin(); it != ray.rend(); ++it) {
            const auto nearer = std::next(it);
            if (it->second.z() < min_height || nearer == ray.rend()) {
                endpoint = it;
            } else if (it->second.z() > min_height && nearer->second.z() < min_height) {
                endpoint = it;
                break;
            }
        }
        const Vec3d& point = endpoint->second;
        map.SetMissPoint(point.x(), point.y(), origin.x(), origin.y(), point.z(), floor.w());
    }
    return true;
}

Vec4d G2P5::GetFloorPlane(const PointCloudType& cloud, const Mat3d& rotation) const {
    const Vec4d fixed_floor(0, 0, 1, -options_.default_floor_height_);
    if (!options_.esti_floor_) {
        return fixed_floor;
    }

    auto candidates = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    for (const auto& point : cloud) {
        const Vec3d level = rotation * point.getVector3fMap().cast<double>();
        if (level.allFinite() && level.z() <= options_.lidar_height_ + options_.default_floor_height_) {
            candidates->emplace_back(level.x(), level.y(), level.z());
        }
    }
    if (candidates->size() < 200) {
        return fixed_floor;
    }

    pcl::SACSegmentation<pcl::PointXYZ> segmentation;
    segmentation.setOptimizeCoefficients(true);
    segmentation.setModelType(pcl::SACMODEL_PLANE);
    segmentation.setMethodType(pcl::SAC_RANSAC);
    segmentation.setDistanceThreshold(0.25);
    segmentation.setInputCloud(candidates);
    pcl::PointIndices inliers;
    pcl::ModelCoefficients coefficients;
    segmentation.segment(inliers, coefficients);
    if (inliers.indices.size() < 100 || coefficients.values.size() != 4) {
        return fixed_floor;
    }

    Vec4d floor = Eigen::Map<const Eigen::Vector4f>(coefficients.values.data()).cast<double>();
    if (floor.z() < 0) {
        floor = -floor;
    }
    if (floor.z() < 0.99) {
        return fixed_floor;
    }
    return floor;
}

void G2P5::Init(std::string yaml_path) {
    auto yaml = YAML::LoadFile(yaml_path);
    options_.esti_floor_ = yaml["g2p5"]["esti_floor"].as<bool>();
    options_.min_th_floor_ = yaml["g2p5"]["min_th_floor"].as<float>();
    options_.max_th_floor_ = yaml["g2p5"]["max_th_floor"].as<float>();
    options_.lidar_height_ = yaml["g2p5"]["lidar_height"].as<float>();
    options_.grid_map_resolution_ = yaml["g2p5"]["grid_map_resolution"].as<float>();
    options_.default_floor_height_ = yaml["g2p5"]["floor_height"].as<float>();

    G2P5Map::Options opt;
    opt.resolution_ = options_.grid_map_resolution_;
    frontend_map_ = std::make_shared<G2P5Map>(opt);

    if (options_.online_mode_) {
        draw_frontend_map_thread_ = std::thread([this] { RunFrontend(); });
    }

    draw_backend_map_thread_ = std::thread([this]() { RenderBack(); });
}

}  // namespace lightning::g2p5
