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

void Timer::PrintAll() {
    LOG(INFO) << (">>> ===== Printing run time =====");
    for (auto& r : Snapshot()) {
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

    const auto snapshot = Snapshot();
    size_t max_length = 0;
    for (const auto& iter : snapshot) {
        ofs << iter.first << ", ";
        if (iter.second.time_usage_in_ms_.size() > max_length) {
            max_length = iter.second.time_usage_in_ms_.size();
        }
    }
    ofs << std::endl;

    for (size_t i = 0; i < max_length; ++i) {
        for (const auto& iter : snapshot) {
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
    const auto it = records_.find(func_name);
    if (it == records_.end()) {
        return 0.0;
    }

    const auto& r = it->second;
    return std::accumulate(r.time_usage_in_ms_.begin(), r.time_usage_in_ms_.end(), 0.0) /
           double(r.time_usage_in_ms_.size());
}
}  // namespace lightning
