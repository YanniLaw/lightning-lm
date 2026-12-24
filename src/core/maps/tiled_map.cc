//
// Created by xiang on 23-2-7.
//

#include "core/maps/tiled_map.h"
#include "io/file_io.h"

#include <cmath>

#include <pcl/io/pcd_io.h>
#include <opencv2/opencv.hpp>

namespace lightning {
namespace {

bool WriteTile(const std::string& path, const CloudPtr& cloud, float voxel_size) {
  try {
    if (pcl::io::savePCDFileBinaryCompressed(path, *math::VoxelGrid(cloud, voxel_size)) == 0) {
      return true;
    }
    LOG(ERROR) << "Could not write map tile " << path;
  } catch (const pcl::IOException& error) {
    LOG(ERROR) << "Could not write map tile " << path << ": " << error.what();
  }
  return false;
}

}  // namespace

bool TiledMap::ConvertFromFullPCD(CloudPtr map, const SE3& start_pose, const std::string& map_path,
                                  const std::string& index_map_path) {
    origin_.setZero();
    if (!map || map->empty()) {
        return false;
    }

    options_.map_path_ = map_path;
    func_points_.emplace_back(FunctionalPoint("start", start_pose));

    chunk_id_ = 0;

    for (const auto& pt : map->points) {
        Vec2i grid = Pos2Grid(math::ToEigen<float, 2, PointType>(pt));
        auto iter = static_chunks_.find(grid);
        if (iter != static_chunks_.end()) {
            iter->second->AddPoint(pt);
        } else {
            int id = chunk_id_;
            auto new_chunk = std::make_shared<MapChunk>(id, grid, "");
            new_chunk->AddPoint(pt);
            static_chunks_.emplace(grid, new_chunk);
            id_to_grid_.emplace(id, grid);
            chunk_id_++;
        }
    }

    return SaveToBin(false, index_map_path);
}

bool TiledMap::SaveToBin(bool only_dynamic, const std::string& index_map_path) {
    if (!only_dynamic) {
        /// 原点+索引
        std::ofstream fout(options_.map_path_ + "/index.txt");
        if (!fout) {
            LOG(ERROR) << "Cannot open map index in " << options_.map_path_;
            return false;
        }
        const std::string& final_path = index_map_path.empty() ? options_.map_path_ : index_map_path;
        fout << std::setprecision(18) << origin_[0] << " " << origin_[1] << " " << origin_[2] << std::endl;

        for (auto& cp : static_chunks_) {
            if (cp.second->cloud_->empty()) {
                continue;
            }

            const std::string filename = std::to_string(cp.second->id_) + ".pcd";
            if (!WriteTile(options_.map_path_ + "/" + filename, cp.second->cloud_, options_.voxel_size_in_chunk_)) {
                return false;
            }
            fout << cp.second->id_ << " " << cp.first[0] << " " << cp.first[1] << " " << final_path << "/"
                 << filename << std::endl;
        }

        /// functional points
        fout << "# functional points" << std::endl;
        for (const auto& fp : func_points_) {
            auto t = fp.pose_.translation();
            auto q = fp.pose_.unit_quaternion();
            fout << fp.name_ << " " << t[0] << " " << t[1] << " " << t[2] << " " << q.x() << " " << q.y() << " "
                 << q.z() << " " << q.w() << std::endl;
        }

        fout.close();
        return !fout.fail();
    }

    for (auto& cp : dynamic_chunks_) {
        /// 只存储动态图层
        /// 如果同一栅格还存在动态图层，应该把动态图层也存下来
        if (cp.second->cloud_ != nullptr && !cp.second->cloud_->empty()) {
            std::string filename = options_.map_path_ + "/" + std::to_string(cp.second->id_) + "_dyn.pcd";
            cp.second->cloud_->width = cp.second->cloud_->size();
            if (!WriteTile(filename, cp.second->cloud_, options_.voxel_size_in_chunk_)) {
                return false;
            }
        }
    }
    return true;
}

bool TiledMap::LoadMapIndex(std::string* error) {
    const auto fail = [error](const std::string& message) {
        LOG(ERROR) << message;
        if (error) {
            *error = message;
        }
        return false;
    };
    std::ifstream fin(options_.map_path_ + "/index.txt");
    if (!fin) {
        return fail("Cannot read map index " + options_.map_path_ + "/index.txt");
    }

    LOG(INFO) << "loading maps...";
    ClearMap();

    bool first_line = true;
    bool reading_fp = false;

    UL lock(static_data_mutex_);
    UL lock2(dynamic_data_mutex_);

    while (fin) {
        std::string line;
        std::getline(fin, line);

        if (line.empty()) {
            continue;
        }

        std::stringstream ss;
        ss << line;

        if (first_line) {
            // 读地图原点
            if (!(ss >> origin_[0] >> origin_[1] >> origin_[2]) || !origin_.allFinite()) {
                return fail("Invalid map origin in " + options_.map_path_ + "/index.txt");
            }
            first_line = false;
            continue;
        }

        if (line == "# functional points") {
            reading_fp = true;
            continue;
        }

        if (reading_fp) {
            /// 读功能点
            std::string name;
            double data[7] = {};
            ss >> name;
            for (int i = 0; i < 7; ++i) {
                ss >> data[i];
            }

            Quatd rotation(data[6], data[3], data[4], data[5]);
            const Vec3d translation(data[0], data[1], data[2]);
            const double rotation_norm = rotation.norm();
            if (!ss || !translation.allFinite() || !std::isfinite(rotation_norm) || rotation_norm <= 0.0) {
                return fail("Invalid functional point in " + options_.map_path_ + "/index.txt");
            }
            rotation.normalize();
            func_points_.emplace_back(name, SE3(rotation, translation));
        } else {
            /// 读地图区块
            int id;
            Vec2i grid;
            std::string path;
            if (!(ss >> id >> grid[0] >> grid[1] >> path)) {
                return fail("Invalid map tile index in " + options_.map_path_ + "/index.txt");
            }

            // 将path改为yaml中配置的路径
            path = options_.map_path_ + "/" + std::to_string(id) + ".pcd";

            auto ck = std::make_shared<MapChunk>(id, grid, path);
            if (!ck->LoadCloud()) {
                return fail("Cannot read map tile " + path);
            }
            static_chunks_.emplace(grid, ck);
            id_to_grid_.emplace(id, grid);

            if (id > chunk_id_) {
                chunk_id_ = id;
            }

            if (options_.policy_ == DynamicCloudPolicy::PERSISTENT) {
                // 动态图层策略为永久时，从硬盘中读取动态区域信息
                // 看是否有该栅格的动态图层
                std::string dyn_filename = options_.map_path_ + "/" + std::to_string(id) + "_dyn.pcd";
                if (PathExists(dyn_filename)) {
                    LOG(INFO) << "load dynamic chunk: " << dyn_filename;
                    auto dyn_chunk = std::make_shared<MapChunk>(id, grid, dyn_filename);
                    dynamic_chunks_.emplace(grid, dyn_chunk);

                    if (options_.load_dyn_cloud_) {
                        /// 从硬盘中读点云
                        if (!dyn_chunk->LoadCloud()) {
                            return fail("Cannot read dynamic map tile " + dyn_filename);
                        }
                    }
                }
            }
        }
    }

    if (fin.bad() || static_chunks_.empty()) {
        return fail("Map contains no readable tiles in " + options_.map_path_ + "/index.txt");
    }
    LOG(INFO) << "loaded chunks: " << static_chunks_.size() << ", fps: " << func_points_.size();

    fin.close();

    // 尝试载入动态区域文件
    if (!options_.enable_dynamic_polygon_) {
        return true;
    }

    fin.open(options_.map_path_ + "/dynamic_polygon.txt");
    if (!fin) {
        options_.enable_dynamic_polygon_ = false;
        LOG(ERROR) << "找不到动态区域文件，不使用动态区域多边形：";
        return true;
    }

    while (!fin.eof()) {
        std::string line;
        std::getline(fin, line);

        if (line.empty()) {
            continue;
        }

        std::stringstream ss;
        ss << line;

        int id;
        Vec2d pos;
        std::string path;
        ss >> id >> pos[0] >> pos[1];

        // 减原点
        pos[0] -= origin_[0];
        pos[1] -= origin_[1];

        auto iter = dynamic_polygon_.find(id);
        if (iter == dynamic_polygon_.end()) {
            dynamic_polygon_.emplace(id, DynamicPolygon{id, pos});
        } else {
            iter->second.polygon_.emplace_back(cv::Point2f(pos[0], pos[1]));
        }
    }
    LOG(INFO) << "dynamic polygons: " << dynamic_polygon_.size();

    chunk_id_++;

    return true;
}

void TiledMap::ClearMap() {
    UL lock(static_data_mutex_);
    UL lock2(dynamic_data_mutex_);
    static_chunks_.clear();
    dynamic_chunks_.clear();
    origin_.setZero();
}

void TiledMap::AddStaticCloud(CloudPtr cloud) {
    std::set<KeyType, math::less_vec<3>> active_voxels;  // 记录哪些voxel被更新
    for (const auto& p : cloud->points) {
        auto pt = ToVec3f(p);
        auto key = (pt * ndt_map_options_.inv_voxel_size_).cast<int>();
        auto iter = static_grids_.find(key);
        if (iter == static_grids_.end()) {
            // 栅格不存在
            static_grids_.insert({key, VoxelData(pt)});

        } else {
            // 栅格存在，添加点，更新缓存
            iter->second.AddPoint(pt);
        }

        active_voxels.emplace(key);
    }

    // 更新active_voxels
    std::for_each(active_voxels.begin(), active_voxels.end(),
                  [this](const auto& key) { UpdateVoxel(static_grids_[key]); });
    flag_first_static_scan_ = false;
}

void TiledMap::AddDynamicCloud(CloudPtr cloud) {
    std::set<KeyType, math::less_vec<3>> active_voxels;  // 记录哪些voxel被更新
    for (const auto& p : cloud->points) {
        auto pt = ToVec3f(p);
        auto key = (pt * ndt_map_options_.inv_voxel_size_).cast<int>();
        auto iter = dynamic_grids_.find(key);
        if (iter == dynamic_grids_.end()) {
            // 栅格不存在
            dynamic_grids_.insert({key, VoxelData(pt)});

        } else {
            // 栅格存在，添加点，更新缓存
            iter->second.AddPoint(pt);
        }

        active_voxels.emplace(key);
    }

    // 更新active_voxels
    std::for_each(active_voxels.begin(), active_voxels.end(),
                  [this](const auto& key) { UpdateVoxel(dynamic_grids_[key]); });
    flag_first_dynamic_scan_ = false;
}

bool TiledMap::HasStaticTileNear(const SE3& pose) const {
    const Vec2d grid = GridCoordinates(pose.translation().head<2>());
    UL lock(static_data_mutex_);
    for (const auto& entry : static_chunks_) {
        if ((entry.first.cast<double>() - grid).lpNorm<1>() <= options_.load_map_size_ &&
            entry.second->cloud_ && !entry.second->cloud_->empty()) {
            return true;
        }
    }
    return false;
}

// 根据输入位姿，加载附近的地图块，并卸载过远的地图块
bool TiledMap::LoadOnPose(const SE3& pose) {
    Vec2d p = pose.translation().head<2>();
    auto this_grid = Pos2Grid(p);
    if (last_load_grid_set_ && last_load_grid_ == this_grid) {
        return false;
    }

    // 加载近邻范围内的地图
    UL lock(static_data_mutex_);
    UL lock2(dynamic_data_mutex_);

    for (const auto& cp : static_chunks_) {
        Vec2i d = cp.first - this_grid;
        int n = abs(d[0]) + abs(d[1]);
        if (n <= options_.load_map_size_) {
            if (loaded_chunks_.find(cp.first) == loaded_chunks_.end()) {
                /// 载入静态地图
                needs_map_update_ = true;
                if (cp.second->cloud_ == nullptr) {
                    cp.second->LoadCloud();  // 载入点云
                }

                loaded_chunks_.emplace(cp.first);
            }

            auto dyn_iter = dynamic_chunks_.find(cp.first);
            if (dyn_iter == dynamic_chunks_.end()) {
                // 创建这个动态区块
                auto new_chunk = std::make_shared<MapChunk>(
                    cp.second->id_, cp.first, options_.map_path_ + "/" + std::to_string(cp.second->id_) + "_dyn.pcd");
                dynamic_chunks_.emplace(cp.first, new_chunk);
                needs_map_update_ = true;
            } else {
                /// 如果该区块已经被卸载，那么重新读取该区块点云
                if (!dyn_iter->second->loaded_) {
                    dyn_iter->second->LoadCloud();
                }
            }
        }
    }

    // LOG(INFO) << "static_grids_ size is: " << static_grids_.size()
    //           << ", dynamic_grids_ size is: " << dynamic_grids_.size();

    // 卸载过远的点云
    for (auto iter = loaded_chunks_.begin(); iter != loaded_chunks_.end();) {
        Vec2i g = *iter;
        Vec2i d = g - this_grid;
        int n = abs(d[0]) + abs(d[1]);
        if (n > options_.unload_map_size_) {
            /// 卸载静态地图
            needs_map_update_ = true;
            // static_chunks_[g]->Unload();
            iter = loaded_chunks_.erase(iter);

            auto d = dynamic_chunks_.find(g);
            if (options_.policy_ == DynamicCloudPolicy::SHORT && d != dynamic_chunks_.end()) {
                dynamic_chunks_[g]->cloud_ = nullptr;
            }

            if (options_.policy_ == DynamicCloudPolicy::PERSISTENT && d != dynamic_chunks_.end() &&
                d->second->loaded_) {
                if (d->second->cloud_ == nullptr || d->second->cloud_->empty()) {
                    continue;
                }

                // 将本区块存盘并卸载点云
                if (options_.save_dyn_when_unload_) {
                    std::string filename = options_.map_path_ + "/" + std::to_string(d->second->id_) + "_dyn.pcd";
                    d->second->cloud_->width = d->second->cloud_->size();
                    pcl::io::savePCDFileBinaryCompressed(filename, *d->second->cloud_);
                }

                if (options_.delete_when_unload_) {
                    d->second->Unload();
                }
            }
        } else {
            iter++;
        }
    }

    last_load_grid_ = this_grid;
    last_load_grid_set_ = true;
    return true;
}

CloudPtr TiledMap::GetAllMap() {
    CloudPtr cloud(new PointCloudType);
    cloud->reserve(100000 * 25);

    {
        UL lock(static_data_mutex_);
        for (auto& idx : loaded_chunks_) {
            *cloud += *static_chunks_[idx]->cloud_;
        }
    }

    {
        UL lock(dynamic_data_mutex_);
        for (auto& idx : loaded_chunks_) {
            if (dynamic_chunks_.find(idx) != dynamic_chunks_.end()) {
                if (dynamic_chunks_[idx]->cloud_ != nullptr) {
                    *cloud += *dynamic_chunks_[idx]->cloud_;
                }
            }
        }
    }

    return cloud;
}

std::map<int, CloudPtr> TiledMap::GetStaticCloud() {
    std::map<int, CloudPtr> cloud;

    UL lock(static_data_mutex_);
    for (auto& idx : loaded_chunks_) {
        CloudPtr c(new PointCloudType);
        *c += *static_chunks_[idx]->cloud_;
        cloud.emplace(static_chunks_[idx]->id_, c);
    }

    return cloud;
}

std::map<int, CloudPtr> TiledMap::GetDynamicCloud() {
    std::map<int, CloudPtr> cloud;
    UL lock(dynamic_data_mutex_);
    for (auto& idx : loaded_chunks_) {
        if (dynamic_chunks_.find(idx) != dynamic_chunks_.end()) {
            if (dynamic_chunks_[idx]->cloud_ != nullptr) {
                /// 也可能没有这个块
                CloudPtr c(new PointCloudType);
                *c = *dynamic_chunks_[idx]->cloud_;  // needs deep copy
                cloud.emplace(dynamic_chunks_[idx]->id_, c);
            }
        }
    }

    return cloud;
}

TiledMap::GridHashMap TiledMap::GetStaticGridMap() {
    UL lock(static_data_mutex_);
    return static_grids_;
}

TiledMap::GridHashMap TiledMap::GetDynamicGridMap() {
    UL lock(dynamic_data_mutex_);
    return dynamic_grids_;
}

void TiledMap::ResetDynamicCloud() {
    UL lock(dynamic_data_mutex_);
    dynamic_chunks_.clear();
    dynamic_chunks_.reserve(0);
    dynamic_grids_.clear();
    dynamic_grids_.reserve(0);

    if (id_to_grid_.empty()) {
        LOG(WARNING) << "重置动态图层时，原始地图索引为空";
        return;
    }

    if (options_.policy_ == DynamicCloudPolicy::PERSISTENT) {
        // 沿用静态图层索引
        int init_dy_size = 0;
        for (auto it = id_to_grid_.begin(); it != id_to_grid_.end(); it++) {
            int id = it->first;
            Vec2i grid = it->second;
            std::string dyn_filename = options_.map_path_ + "/" + std::to_string(id) + "_dyn.pcd";
            if (PathExists(dyn_filename)) {
                LOG(INFO) << "reset dynamic chunk: " << dyn_filename;
                auto dyn_chunk = std::make_shared<MapChunk>(id, grid, dyn_filename);
                dynamic_chunks_.emplace(grid, dyn_chunk);

                // LoadOnPose also loads active tiles when startup preload is disabled.
                if (options_.load_dyn_cloud_ || loaded_chunks_.count(grid) > 0) {
                    /// 从硬盘中读点云
                    dyn_chunk->LoadCloud();
                    init_dy_size++;
                }
            }
        }

        if (init_dy_size > 0) {
            LOG(INFO) << "reset dynamic map success, load size: " << init_dy_size;
        }
    }

    return;
}

// 更新动态图层点云，可选移除旧点云
void TiledMap::UpdateDynamicCloud(CloudPtr cloud_world, bool remove_old) {
    std::set<Vec2i, math::less_vec<2>> updated_grids;  // 被更新的chunks
    UL lock(dynamic_data_mutex_);
    for (auto& pt : cloud_world->points) {
        if (FallsInDynamicArea(pt.getVector3fMap()) < 0) {
            continue;
        }

        needs_map_update_ = true;
        // 在动态区域增加点云
        Vec2i grid = Pos2Grid(math::ToEigen<float, 2, PointType>(pt));

        auto iter = dynamic_chunks_.find(grid);
        auto iter_static = static_chunks_.find(grid);

        if (iter != dynamic_chunks_.end()) {
            /// 该区块已经存在，则加入这个区块的点云
            if (!iter->second->loaded_) {
                iter->second->LoadCloud();
                continue;
            }

            if (!remove_old && iter->second->cloud_->size() >= options_.max_pts_in_dyn_chunk_) {
                /// 若不移除旧点云，则满了之后不再增加动态点
                continue;
            }

            iter->second->AddPoint(pt);
            updated_grids.emplace(grid);
        } else {
            int id = 0;
            // 当前机制只会补充已有地图覆盖的区域
            if (iter_static != static_chunks_.end()) {
                if (options_.policy_ == DynamicCloudPolicy::SHORT) {
                    // 要求该点至少不在unload范围内
                    Vec2i d = last_load_grid_ - grid;
                    int n = abs(d[0]) + abs(d[1]);
                    if (n > options_.unload_map_size_) {
                        continue;
                    }
                }

                // 使用和static相同的id
                id = iter_static->second->id_;

                auto new_chunk =
                    std::make_shared<MapChunk>(id, grid, options_.map_path_ + "/" + std::to_string(id) + "_dyn.pcd");
                new_chunk->AddPoint(pt);
                dynamic_chunks_.emplace(grid, new_chunk);

                updated_grids.emplace(grid);
            } else {
                // statics当中并不存在，目前不会创建动态图层
            }
        }
    }

    CloudPtr cloud(new PointCloudType);
    for (const auto& g : updated_grids) {
        if (dynamic_chunks_[g]->cloud_->size() > 1.5 * options_.max_pts_in_dyn_chunk_) {
            dynamic_chunks_[g]->cloud_ = math::VoxelGrid(dynamic_chunks_[g]->cloud_, 0.5);
        }

        size_t full_size = dynamic_chunks_[g]->cloud_->size();
        if (remove_old && full_size > options_.max_pts_in_dyn_chunk_) {
            // 先随机截取掉一部分点云，非全部清空
            // 删除点云前面 70% 的点，保留后面约 30% 的点，这样可以限制动态图层的内存占用，并逐步淘汰旧数据
            dynamic_chunks_[g]->cloud_->points.erase(
                dynamic_chunks_[g]->cloud_->points.begin(),
                dynamic_chunks_[g]->cloud_->points.begin() + size_t(0.7 * full_size));
            dynamic_chunks_[g]->cloud_->width = full_size - size_t(0.7 * full_size);
            dynamic_chunks_[g]->cloud_->points.shrink_to_fit();
        }
    }
}

void TiledMap::UpdateVoxel(VoxelData& v, bool flag_first_scan) {
    bool flag_first_scan_ = flag_first_scan;
    if (flag_first_scan_) {
        if (v.pts_.size() > 1) {
            math::ComputeMeanAndCov(v.pts_, v.mu_, v.sigma_, [this](const Vec3f& p) { return p; });
            v.info_ = (v.sigma_ + Mat3f::Identity() * 1e-3).inverse();  // 避免出nan
        } else {
            v.mu_ = v.pts_[0];
            v.info_ = Mat3f::Identity() * 1e2;
        }

        v.ndt_estimated_ = true;
        v.pts_.clear();
        return;
    }

    if (v.ndt_estimated_ && v.num_pts_ > ndt_map_options_.max_pts_in_voxel_) {
        return;
    }

    if (!v.ndt_estimated_ && v.pts_.size() > ndt_map_options_.min_pts_in_voxel_) {
        // 新增的voxel
        math::ComputeMeanAndCov(v.pts_, v.mu_, v.sigma_, [this](const Vec3f& p) { return p; });
        v.info_ = (v.sigma_ + Mat3f::Identity() * 1e-3).inverse();  // 避免出nan
        v.ndt_estimated_ = true;
        v.pts_.clear();
    } else if (v.ndt_estimated_ && v.pts_.size() > ndt_map_options_.min_pts_in_voxel_) {
        // 已经估计，而且还有新来的点
        Vec3f cur_mu, new_mu;
        Mat3f cur_var, new_var;
        math::ComputeMeanAndCov(v.pts_, cur_mu, cur_var, [this](const Vec3f& p) { return p; });
        math::UpdateMeanAndCov(v.num_pts_, v.pts_.size(), v.mu_, v.sigma_, cur_mu, cur_var, new_mu, new_var);

        v.mu_ = new_mu;
        v.sigma_ = new_var;
        v.num_pts_ += v.pts_.size();
        v.pts_.clear();

        // SVD 检查最大与最小奇异值，限制最小奇异值
        Eigen::JacobiSVD<Mat3f> svd(v.sigma_, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Vec3f lambda = svd.singularValues();

        for (int i = 1; i < 3; ++i) {
            if (lambda[i] < lambda[0] * 1e-3) {
                lambda[i] = lambda[0] * 1e-3;
            }
        }

        Mat3f inv_lambda = Vec3f(1.0 / lambda[0], 1.0 / lambda[1], 1.0 / lambda[2]).asDiagonal();
        v.info_ = svd.matrixV() * inv_lambda * svd.matrixU().transpose();
    }
}

int TiledMap::FallsInDynamicArea(const Vec3f& pt) {
    if (!options_.enable_dynamic_polygon_) {
        return true;
    }

    for (auto& pp : dynamic_polygon_) {
        if (cv::pointPolygonTest(pp.second.polygon_, cv::Point2f(pt[0], pt[1]), false) > 0) {
            return pp.first;
        }
    }

    return -1;
}

}  // namespace lightning
