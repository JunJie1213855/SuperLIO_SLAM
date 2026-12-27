#ifndef TIMER_H_
#define TIMER_H_

#include <glog/logging.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <map>
#include <numeric>
#include <string>
#include <vector>

class Timer {
 public:
  struct TimerRecord {
    TimerRecord() = default;
    TimerRecord(const std::string& name, double time_usage) {
      func_name_ = name;
      time_usage_in_ms_.emplace_back(time_usage);
    }
    std::string func_name_;
    std::vector<double> time_usage_in_ms_;
  };

  template <class F>
  void Evaluate(F&& func, const std::string& func_name) {
    auto t1 = std::chrono::steady_clock::now();
    std::forward<F>(func)();
    auto t2 = std::chrono::steady_clock::now();
    auto time_used =
        std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1)
            .count() *
        1000;
    AddSample(func_name, time_used);
  }

  void AddSample(const std::string& func_name, double time_used) {
    if (records_.find(func_name) != records_.end()) {
      records_[func_name].time_usage_in_ms_.emplace_back(time_used);
    } else {
      records_.insert({func_name, TimerRecord(func_name, time_used)});
    }
  }

  void PrintAll() {
    LOG(INFO) << ">>> ===== Printing run time =====";
    for (const auto& r : records_) {
      const auto& samples = r.second.time_usage_in_ms_;
      if (samples.empty())
        continue;
      const double total = std::accumulate(samples.begin(), samples.end(), 0.0);
      auto sorted = samples;
      std::sort(sorted.begin(), sorted.end());
      const double median = sorted.size() % 2
                                ? sorted[sorted.size() / 2]
                                : 0.5 * (sorted[sorted.size() / 2 - 1] +
                                         sorted[sorted.size() / 2]);
      const auto p95_index = std::min(
          sorted.size() - 1,
          static_cast<std::size_t>(std::ceil(0.95 * sorted.size())) - 1);
      LOG(INFO) << "> [ " << r.first << " ] average time usage: "
                << total / double(samples.size())
                << " ms , called times: " << samples.size();
      LOG(INFO) << "> [ " << r.first << " ] median: " << median
                << " ms, p95: " << sorted[p95_index]
                << " ms, max: " << sorted.back()
                << " ms, total: " << total << " ms";
    }
  }

  /// clean the records
  void Clear() { records_.clear(); }

 private:
  std::map<std::string, TimerRecord> records_;
};

#endif
