#pragma once

#include "common/point_def.h"

namespace lightning {

// header.stamp 仍是帧起点。原始帧末可能晚于过滤后最后一个点的时间。
struct LidarScan {
    CloudPtr cloud;
    double end_time = 0.0;  // 秒，未提供时由前端根据点时间估计。
};

enum class LidarType {
    AVIA = 1,
    VELO32 = 2,
    OUST64 = 3,
    ROBOSENSE = 4,
};

enum class InputResult {
    Accepted,
    NotRunning,
    InvalidData,
    QueueFull,
    TimeDiscontinuity,
};

}  // namespace lightning
