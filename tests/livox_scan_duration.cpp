#include "core/lio/pointcloud_preprocess.h"
#include "core/system/sensor_dispatcher.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <utility>
#include <vector>

using namespace lightning;

int main() {
    auto config = YAML::LoadFile("config/indoor_mid360s_offline.yaml");
    config["fasterlio"]["point_filter_num"] = 2;
    config["fasterlio"]["blind"] = 0.5;
    PointCloudPreprocess preprocess;
    if (!preprocess.Init(config)) return 1;

    // No IMU yet. Evict the first scan and check that each remaining cloud keeps its own end time.
    sys::SensorDispatcher::Options options;
    options.max_scan_queue_size = 3;
    std::vector<double> received;
    sys::SensorDispatcher dispatcher(options, {}, [&](const CloudPtr& cloud, double end_time) {
        received.push_back(end_time - cloud->header.stamp * 1e-6);
    }, {});
    dispatcher.Start();

    constexpr double kLastPointTimes[] = {0.100, 0.080, 0.080, 0.090};
    for (int i = 0; i < 4; ++i) {
        livox_ros_driver2::msg::CustomMsg msg;
        msg.header.stamp.sec = 10 + i;
        msg.point_num = 11;
        msg.points.resize(msg.point_num);
        for (std::uint32_t j = 0; j < msg.point_num; ++j) {
            msg.points[j].x = j + 1;
            msg.points[j].offset_time = j * 10000000;
        }
        msg.points.back().offset_time += i * 1000000;
        if (i == 1) msg.points.back().x = 0;  // Blind zone.
        if (i == 2) std::swap(msg.points[8].offset_time, msg.points[10].offset_time);
        if (i == 3) std::swap(msg.points[9].offset_time, msg.points[10].offset_time);  // Decimation.

        CloudPtr cloud;
        double end_time = 0.0;
        if (!preprocess.Process(msg, cloud, &end_time)) return 1;
        const double duration = end_time - msg.header.stamp.sec;
        std::cout << "last point=" << cloud->back().time << " duration=" << duration << '\n';
        if (std::abs(duration - (0.100 + 0.001 * i)) > 1e-9 ||
            std::abs(cloud->back().time - kLastPointTimes[i]) > 1e-9) {
            return 1;
        }
        if (dispatcher.AddPointCloud(cloud, end_time) != InputResult::Accepted) return 1;
    }
    auto imu = std::make_shared<IMU>();
    imu->timestamp = 15.0;
    dispatcher.AddImu(imu);
    dispatcher.Stop();
    if (received.size() != 3 || dispatcher.GetStats().dropped_scans != 1) return 1;
    for (std::size_t i = 0; i < received.size(); ++i) {
        if (std::abs(received[i] - (0.101 + 0.001 * i)) > 1e-9) return 1;
    }
    return 0;
}
