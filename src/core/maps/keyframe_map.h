#ifndef LIGHTNING_KEYFRAME_MAP_H
#define LIGHTNING_KEYFRAME_MAP_H

#include <cstdint>
#include <memory>
#include <vector>

#include "common/eigen_types.h"
#include "common/point_def.h"

namespace lightning {

/// Poses and shared point cloud of a keyframe used to build the map.
struct MapKeyframe {
    std::uint64_t id = 0;
    double timestamp = 0.0;
    std::shared_ptr<const PointCloudType> cloud;
    SE3 lio_pose = SE3();
    SE3 optimized_pose = SE3();
};

/// Map keyframes captured at one pose graph version.
struct MapSnapshot {
  std::uint64_t version = 0;
  std::vector<MapKeyframe> keyframes;
};

/// Builds a point cloud map from a stable PoseGraph keyframe snapshot.
CloudPtr BuildKeyframeMap(const std::vector<MapKeyframe>& keyframes,
                          bool use_lio_pose,
                          bool use_voxel = true,
                          float resolution = 0.1F);

}  // namespace lightning

#endif  // LIGHTNING_KEYFRAME_MAP_H
