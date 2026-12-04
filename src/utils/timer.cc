//
// Created by gx on 23-11-23.
//

#include "utils/timer.h"

#include <algorithm>
#include <fstream>
#include <numeric>

namespace lightning {

std::mutex Timer::records_mutex_;
std::map<std::string, Timer::TimerRecord> Timer::records_;

void Timer::RecordTime(const std::string& name, double time_ms) {
    std::lock_guard<std::mutex> lock(records_mutex_);
    auto [record, inserted] = records_.try_emplace(name, name, time_ms);
    if (!inserted) {
        auto& times = record->second.time_usage_in_ms_;
        times.push_back(time_ms);
        if (times.size() > 2000) {
            times.pop_front();
        }
    }
}

std::map<std::string, Timer::TimerRecord> Timer::CopyRecords() {
    std::lock_guard<std::mutex> lock(records_mutex_);
    return records_;
}

void Timer::Clear() {
    std::lock_guard<std::mutex> lock(records_mutex_);
    records_.clear();
}

void Timer::PrintAll() {
    LOG(INFO) << (">>> ===== Printing run time =====");
    auto records = CopyRecords();
    for (auto& r : records) {
        auto& rec = r.second.time_usage_in_ms_;
        std::sort(rec.begin(), rec.end());

        LOG(INFO) << "> [" << r.first
                  << "] average time usage: " << std::accumulate(rec.begin(), rec.end(), 0.0) / double(rec.size())
                  << " ms, med: " << rec[rec.size() * 0.5] << " 95%: " << rec[rec.size() * 0.95]
                  << ", called times : " << r.second.time_usage_in_ms_.size();
    }
    LOG(INFO) << ">>> ===== Printing run time end =====";
}

void Timer::DumpIntoFile(const std::string& file_name) {
    std::ofstream ofs(file_name, std::ios::out);
    if (!ofs.is_open()) {
        LOG(ERROR) << "Failed to open file: " << file_name;
        return;
    } else {
        LOG(INFO) << "Dump Time Records into file: " << file_name;
    }

    const auto records = CopyRecords();
    size_t max_length = 0;
    for (const auto& iter : records) {
        ofs << iter.first << ", ";
        if (iter.second.time_usage_in_ms_.size() > max_length) {
            max_length = iter.second.time_usage_in_ms_.size();
        }
    }
    ofs << std::endl;

    for (size_t i = 0; i < max_length; ++i) {
        for (const auto& iter : records) {
            if (i < iter.second.time_usage_in_ms_.size()) {
                ofs << iter.second.time_usage_in_ms_[i] << ",";
            } else {
                ofs << ",";
            }
        }
        ofs << std::endl;
    }
    ofs.close();
}

double Timer::GetMeanTime(const std::string& func_name) {
    std::lock_guard<std::mutex> lock(records_mutex_);
    const auto record = records_.find(func_name);
    if (record == records_.end()) {
        return 0.0;
    }

    const auto& times = record->second.time_usage_in_ms_;
    return std::accumulate(times.begin(), times.end(), 0.0) / double(times.size());
}
}  // namespace lightning
