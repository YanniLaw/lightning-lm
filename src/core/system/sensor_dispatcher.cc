#include "core/system/sensor_dispatcher.h"

#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "core/lightning_math.hpp"

namespace lightning::sys {

SensorDispatcher::SensorDispatcher(Options options, ImuCallback imu_callback,
                                   ScanCallback scan_callback,
                                   WheelCallback wheel_callback)
    : SensorDispatcher(options, std::move(imu_callback),
                       [callback = std::move(scan_callback)](const CloudPtr& scan, double) {
                           if (callback) callback(scan);
                       },
                       std::move(wheel_callback)) {}

SensorDispatcher::SensorDispatcher(Options options, ImuCallback imu_callback,
                                   TimedScanCallback scan_callback,
                                   WheelCallback wheel_callback)
    : options_(options),
      imu_callback_(std::move(imu_callback)),
      scan_callback_(std::move(scan_callback)),
      wheel_callback_(std::move(wheel_callback)) {}

SensorDispatcher::~SensorDispatcher() { Stop(StopMode::kCancel); }

void SensorDispatcher::Start() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (started_) {
        return;
    }

    stop_requested_ = false;
    drain_on_stop_ = true;
    faulted_ = false;
    scan_drops_since_drain_ = 0;
    started_ = true;
    worker_ = std::thread(&SensorDispatcher::Run, this);
}

InputResult SensorDispatcher::AddImu(IMUPtr imu) {
    if (!IsValidImu(imu)) {
        std::lock_guard<std::mutex> lock(mutex_);
        ++stats_.rejected_invalid;
        LOG_EVERY_T(WARNING, 5) << "Rejected invalid IMU sample";
        return InputResult::InvalidData;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (!started_ || stop_requested_) {
        return InputResult::NotRunning;
    }
    if (faulted_) {
        ++stats_.rejected_queue_full;
        return InputResult::QueueFull;
    }
    if (last_accepted_imu_time_ >= 0 &&
        imu->timestamp < last_accepted_imu_time_) {
        ++stats_.rejected_time;
        LOG_EVERY_T(WARNING, 5) << "Rejected IMU sample, timestamp moved back by "
                                << (last_accepted_imu_time_ - imu->timestamp) * 1000.0 << " ms";
        return InputResult::TimeDiscontinuity;
    }

    if (imu_queue_.size() >= options_.max_imu_queue_size) {
        faulted_ = true;
        ++stats_.rejected_queue_full;
        LOG(ERROR) << "IMU queue full (" << imu_queue_.size()
                   << " samples). IMU continuity lost, rejecting new IMU and LiDAR input.";
        return InputResult::QueueFull;
    }
    last_accepted_imu_time_ = imu->timestamp;
    imu_queue_.emplace_back(std::move(imu));
    ++stats_.accepted_imu;
    stats_.peak_imu_queue_size = std::max(stats_.peak_imu_queue_size, imu_queue_.size());
    condition_.notify_one();
    return InputResult::Accepted;
}

InputResult SensorDispatcher::AddPointCloud(CloudPtr scan, double end_time) {
    if (!IsValidScan(scan)) {
        std::lock_guard<std::mutex> lock(mutex_);
        ++stats_.rejected_invalid;
        LOG_EVERY_T(WARNING, 5) << "Rejected invalid LiDAR scan";
        return InputResult::InvalidData;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (!started_ || stop_requested_) {
        return InputResult::NotRunning;
    }
    if (faulted_) {
        ++stats_.rejected_queue_full;
        return InputResult::QueueFull;
    }

    const double timestamp = math::ToSec(scan->header.stamp);
    if (last_accepted_scan_time_ >= 0 && timestamp < last_accepted_scan_time_) {
        ++stats_.rejected_time;
        LOG_EVERY_T(WARNING, 5) << "Rejected LiDAR scan, timestamp moved back by "
                                << (last_accepted_scan_time_ - timestamp) * 1000.0 << " ms";
        return InputResult::TimeDiscontinuity;
    }

    const auto record_drop = [&](const char* reason) {
        if (scan_drops_since_drain_ == 0) {
            LOG(WARNING) << "LiDAR queue overload (" << reason
                         << "): queued_scans=" << scan_queue_.size() << "/" << options_.max_scan_queue_size
                         << ", queued_bytes=" << queued_point_cloud_bytes_ << "/" << options_.max_point_cloud_bytes
                         << ", oldest_wait_s=" << OldestScanWaitSecondsLocked()
                         << ", incoming_capacity_points=" << scan->points.capacity();
        }
        ++scan_drops_since_drain_;
    };
    // Check whether the new scan fits by itself before evicting anything.
    if (options_.max_scan_queue_size == 0 ||
        scan->points.capacity() > options_.max_point_cloud_bytes / sizeof(PointType)) {
        record_drop(options_.max_scan_queue_size == 0 ? "zero scan capacity"
                                                      : "single scan exceeds byte limit");
        ++stats_.rejected_queue_full;
        return InputResult::QueueFull;
    }
    const std::size_t bytes = scan->points.capacity() * sizeof(PointType);
    while (scan_queue_.size() >= options_.max_scan_queue_size ||
           bytes > options_.max_point_cloud_bytes - queued_point_cloud_bytes_) {
        record_drop(scan_queue_.size() >= options_.max_scan_queue_size ? "scan count limit"
                                                                       : "queued byte limit");
        PopScanLocked();
        ++stats_.dropped_scans;
    }

    scan_queue_.push_back({std::move(scan), end_time, bytes, std::chrono::steady_clock::now()});
    last_accepted_scan_time_ = timestamp;
    queued_point_cloud_bytes_ += bytes;
    ++stats_.accepted_scans;
    stats_.peak_scan_queue_size = std::max(stats_.peak_scan_queue_size, scan_queue_.size());
    stats_.peak_point_cloud_bytes = std::max(stats_.peak_point_cloud_bytes, queued_point_cloud_bytes_);
    condition_.notify_one();
    return InputResult::Accepted;
}

InputResult SensorDispatcher::AddWheelOdometry(OdomPtr data) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!started_ || stop_requested_) return InputResult::NotRunning;
  if (!options_.wheel_fusion_enabled || !data ||
      !std::isfinite(data->timestamp) || data->timestamp <= 0 ||
      !data->linear_velocity.allFinite() || !data->angular_velocity.allFinite() ||
      options_.max_wheel_queue_size == 0) {
    ++stats_.invalid_wheel;
    return InputResult::InvalidData;
  }
  const double time = data->timestamp;
  if (time < last_accepted_wheel_time_) {
    ++stats_.time_rejected_wheel;
    return InputResult::TimeDiscontinuity;
  }
  if (time == last_accepted_wheel_time_) {
    ++stats_.duplicate_wheel;
    return InputResult::TimeDiscontinuity;
  }
  if (wheel_queue_.size() >= options_.max_wheel_queue_size) {
    wheel_queue_.pop_front();
    ++stats_.dropped_wheel;
  }
  wheel_queue_.push_back(std::move(data));
  last_accepted_wheel_time_ = time;
  ++stats_.accepted_wheel;
  condition_.notify_one();
  return InputResult::Accepted;
}

void SensorDispatcher::Stop(StopMode mode) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!started_) {
            return;
        }
        stop_requested_ = true;
        drain_on_stop_ = mode == StopMode::kDrain;
        if (!drain_on_stop_) {
            CancelQueuedWorkLocked();
        }
    }
    condition_.notify_one();

    if (worker_.joinable()) {
        worker_.join();
    }

    std::lock_guard<std::mutex> lock(mutex_);
    started_ = false;
}

bool SensorDispatcher::IsRunning() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return started_ && !stop_requested_;
}

bool SensorDispatcher::IsFaulted() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return faulted_;
}

SensorDispatcher::Stats SensorDispatcher::GetStats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

bool SensorDispatcher::IsValidImu(const IMUPtr& imu) {
    if (!imu || !std::isfinite(imu->timestamp) || imu->timestamp < 0.0) {
        return false;
    }
    return imu->angular_velocity.allFinite() && imu->linear_acceleration.allFinite();
}

bool SensorDispatcher::IsValidScan(const CloudPtr& scan) {
  if (!scan || scan->header.stamp == 0 || scan->empty()) return false;
  for (const auto& point : *scan) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z) || !std::isfinite(point.intensity) ||
        !std::isfinite(point.time)) return false;
  }
  return true;
}

bool SensorDispatcher::SelectTaskLocked(Task& task) {
    task = Task();

    if (!wheel_queue_.empty()) {
        task.type = TaskType::kWheel;
        task.wheel = std::move(wheel_queue_.front());
        wheel_queue_.pop_front();
        return true;
    }

    if (!imu_queue_.empty() &&
        (scan_queue_.empty() || imu_queue_.front()->timestamp <=
                                    math::ToSec(scan_queue_.front().data->header.stamp) ||
         last_processed_imu_time_ < math::ToSec(scan_queue_.front().data->header.stamp))) {
        task.type = TaskType::kImu;
        task.imu = std::move(imu_queue_.front());
        imu_queue_.pop_front();
        last_processed_imu_time_ = task.imu->timestamp;
        return true;
    }

    if (!scan_queue_.empty() && last_processed_imu_time_ >=
                                    math::ToSec(scan_queue_.front().data->header.stamp)) {
        task.type = TaskType::kScan;
        task.scan = PopScanLocked();
        return true;
    }

    return false;
}

double SensorDispatcher::OldestScanWaitSecondsLocked() const {
    if (scan_queue_.empty()) return 0.0;
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now() - scan_queue_.front().queued_at).count();
}

LidarScan SensorDispatcher::PopScanLocked() {
    stats_.max_scan_queue_wait_seconds =
        std::max(stats_.max_scan_queue_wait_seconds, OldestScanWaitSecondsLocked());
    auto& oldest = scan_queue_.front();
    LidarScan scan{std::move(oldest.data), oldest.end_time};
    queued_point_cloud_bytes_ -= oldest.bytes;
    scan_queue_.pop_front();
    return scan;
}

void SensorDispatcher::CancelQueuedWorkLocked() {
    stats_.cancelled_wheel += wheel_queue_.size();
    wheel_queue_.clear();
    stats_.cancelled_imu += imu_queue_.size();
    stats_.cancelled_scans += scan_queue_.size();
    imu_queue_.clear();
    scan_queue_.clear();
    queued_point_cloud_bytes_ = 0;
}

void SensorDispatcher::Run() {
    while (true) {
        Task task;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            condition_.wait(lock, [this]() {
              return stop_requested_ || !imu_queue_.empty() ||
                     !wheel_queue_.empty() ||
                     (!scan_queue_.empty() && last_processed_imu_time_ >=
                                                 math::ToSec(scan_queue_.front().data->header.stamp));
            });

            if (stop_requested_ && !drain_on_stop_) {
                break;
            }

            if (!SelectTaskLocked(task)) {
                if (stop_requested_) {
                    CancelQueuedWorkLocked();
                    break;
                }
                continue;
            }
        }

        try {
            if (task.type == TaskType::kImu) {
                if (imu_callback_) {
                    imu_callback_(task.imu);
                }
                std::lock_guard<std::mutex> lock(mutex_);
                ++stats_.processed_imu;
            } else if (task.type == TaskType::kWheel) {
              if (wheel_callback_) wheel_callback_(task.wheel);
              std::lock_guard<std::mutex> lock(mutex_);
              ++stats_.processed_wheel;
            } else if (task.type == TaskType::kScan) {
              if (scan_callback_) {
                scan_callback_(task.scan.cloud, task.scan.end_time);
              }
              std::lock_guard<std::mutex> lock(mutex_);
              ++stats_.processed_scans;
              if (scan_drops_since_drain_ > 0 && scan_queue_.empty() &&
                  !faulted_ && !stop_requested_) {
                  LOG(INFO) << "LiDAR queue drained after overload: discarded_scans="
                            << scan_drops_since_drain_;
                  scan_drops_since_drain_ = 0;
              }
            }
        } catch (const std::exception& exception) {
            LOG(ERROR) << "sensor dispatcher callback failed: " << exception.what();
            std::lock_guard<std::mutex> lock(mutex_);
            ++stats_.callback_failures;
            faulted_ = true;
            stop_requested_ = true;
            drain_on_stop_ = false;
            CancelQueuedWorkLocked();
        } catch (...) {
            LOG(ERROR) << "sensor dispatcher callback failed with an unknown exception";
            std::lock_guard<std::mutex> lock(mutex_);
            ++stats_.callback_failures;
            faulted_ = true;
            stop_requested_ = true;
            drain_on_stop_ = false;
            CancelQueuedWorkLocked();
        }
    }
}

}  // namespace lightning::sys
