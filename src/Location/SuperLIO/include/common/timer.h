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
#include <string_view>
#include <utility>
#include <vector>

/**
 * @brief 拥有阶段名称和耗时样本的运行时统计容器。
 *
 * @par 核心 API / 数据
 * - AddSample() 接受毫秒样本，阶段名按需复制为拥有存储的 map 键。
 * - Evaluate() 计时同步调用；PrintAll() 输出均值、中位数、P95 和最大值。
 * - Clear() 清空全部统计。
 *
 * @par 职责与约定
 * 单线程顺序使用；持续保留样本以计算分位数，统计内存随样本数增长。
 * string_view 只用于当次名称查找，持久键拥有字符串；数值计算流程由调用方组织。
 *
 * @par 使用示例
 * @code{.cpp}
 * Timer timer;
 * timer.AddSample("[observe]", 2.0);
 * timer.PrintAll();
 * @endcode
 */
class Timer {
 public:
  /**
   * @brief 一个阶段拥有的毫秒耗时样本序列。
   *
   * @par 核心 API / 数据
   * time_usage_in_ms_ 由 Timer::AddSample() 追加，供 PrintAll() 计算分位数。
   *
   * @par 职责与约定
   * 容器由所属 Timer 的阶段 map 管理；记录名称在 map 键中拥有存储。
   *
   * @par 使用示例
   * @code{.cpp}
   * Timer timer;
   * timer.AddSample("[frame_total]", 5.0);
   * @endcode
   */
  struct TimerRecord {
    TimerRecord() = default;
    std::vector<double> time_usage_in_ms_;
  };

  template <class F>
  void Evaluate(F&& func, std::string_view func_name) {
    auto t1 = std::chrono::steady_clock::now();
    std::forward<F>(func)();
    auto t2 = std::chrono::steady_clock::now();
    auto time_used =
        std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1).count() * 1000;
    AddSample(func_name, time_used);
  }

  void AddSample(std::string_view func_name, double time_used) {
    auto record = records_.find(func_name);
    if (record == records_.end())
      record = records_.emplace(std::string(func_name), TimerRecord{}).first;
    record->second.time_usage_in_ms_.emplace_back(time_used);
  }

  void PrintAll() {
    LOG(INFO) << ">>> ===== Printing run time =====";
    for (const auto& [name, record] : records_) {
      const auto& samples = record.time_usage_in_ms_;
      if (samples.empty())
        continue;
      const double total = std::accumulate(samples.begin(), samples.end(), 0.0);
      auto sorted = samples;
      std::sort(sorted.begin(), sorted.end());
      const double median = sorted.size() % 2
                                ? sorted[sorted.size() / 2]
                                : 0.5 * (sorted[sorted.size() / 2 - 1] + sorted[sorted.size() / 2]);
      const auto p95_index = std::min(
          sorted.size() - 1, static_cast<std::size_t>(std::ceil(0.95 * sorted.size())) - 1);
      LOG(INFO) << "> [ " << name << " ] average time usage: " << total / double(samples.size())
                << " ms , called times: " << samples.size();
      LOG(INFO) << "> [ " << name << " ] median: " << median << " ms, p95: " << sorted[p95_index]
                << " ms, max: " << sorted.back() << " ms, total: " << total << " ms";
    }
  }

  /// clean the records
  void Clear() { records_.clear(); }

 private:
  // Keys own their storage; lookups can borrow names without allocating.
  std::map<std::string, TimerRecord, std::less<>> records_;
};

/**
 * @brief 按作用域自动记录耗时，使开启和关闭计时共用同一流程。
 *
 * @par 核心 API / 数据
 * 构造时选择 enabled，析构时把毫秒耗时追加到 Timer。
 *
 * @par 职责与约定
 * 借用的阶段名和 Timer 必须长寿于该作用域，前端统一使用字符串字面量。
 * 对象不可复制；析构不抛异常，统计失败不会打断原有异常展开。
 *
 * @par 使用示例
 * @code{.cpp}
 * Timer timer;
 * {
 *   ScopedTimer scope(timer, "[undistort]", true);
 *   // 执行被测阶段
 * }
 * @endcode
 */
class ScopedTimer {
 public:
  // The label must outlive this scope. All pipeline labels are string literals.
  ScopedTimer(Timer& timer, std::string_view name, bool enabled)
      : timer_(timer), name_(name), enabled_(enabled) {
    if (enabled_)
      started_ = std::chrono::steady_clock::now();
  }
  ~ScopedTimer() noexcept {
    if (!enabled_)
      return;
    try {
      timer_.AddSample(name_, std::chrono::duration<double, std::milli>(
                                  std::chrono::steady_clock::now() - started_)
                                  .count());
    } catch (...) { /* Profiling must not terminate the estimator during unwinding. */
    }
  }
  ScopedTimer(const ScopedTimer&) = delete;
  ScopedTimer& operator=(const ScopedTimer&) = delete;

 private:
  Timer& timer_;
  std::string_view name_;
  bool enabled_;
  std::chrono::steady_clock::time_point started_;
};
#endif
