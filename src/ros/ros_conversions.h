#pragma once

#include <string>

#include <builtin_interfaces/msg/time.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include "common/grid_map_data.h"

namespace lightning::ros {

builtin_interfaces::msg::Time ToRosTime(double seconds);

nav_msgs::msg::OccupancyGrid ToOccupancyGrid(const GridMapData& map,
                                             const std::string& frame_id = "map");

}  // namespace lightning::ros
