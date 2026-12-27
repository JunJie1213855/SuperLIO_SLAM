#include "StageTiming.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <numeric>
#include <stdexcept>

namespace rpgo {

StageTiming::StageTiming(const std::filesystem::path &directory)
    : directory_(std::filesystem::absolute(directory)) {
  std::filesystem::create_directories(directory_.parent_path());
  if (!std::filesystem::create_directory(directory_))
    throw std::runtime_error("RPGO timing directory already exists: " + directory_.string());

  records_.open(directory_ / "timing.csv");
  records_.imbue(std::locale::classic());
  records_ << "sequence_id,timestamp_ns,duration_ms,stage,historical_id,loop_count,active_loop_count\n"
           << std::fixed << std::setprecision(6);
  records_.flush();
  if (!records_)
    throw std::runtime_error("Cannot open RPGO timing.csv in " + directory_.string());
}

void StageTiming::add(std::string_view stage, std::size_t sequence, std::int64_t stamp_ns,
                      double duration_ms, std::optional<std::size_t> historical,
                      std::optional<std::size_t> loop_count,
                      std::optional<std::size_t> active_loop_count) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto entry = durations_.lower_bound(stage);
  if (entry == durations_.end() || entry->first != stage)
    entry = durations_.emplace_hint(entry, std::string(stage), std::vector<double>{});
  entry->second.push_back(duration_ms);

  records_ << sequence << ',' << stamp_ns << ',' << duration_ms << ',' << stage;
  for (const auto &value : {historical, loop_count, active_loop_count}) {
    records_ << ',';
    if (value)
      records_ << *value;
  }
  records_ << '\n';
  if (++unflushed_ == 64) {
    records_.flush();
    unflushed_ = 0;
  }
}

void StageTiming::finish() {
  std::lock_guard<std::mutex> lock(mutex_);
  records_.close();
  if (!records_)
    throw std::runtime_error("Cannot write RPGO timing.csv in " + directory_.string());

  std::ofstream summary(directory_ / "timing_summary.csv");
  summary.imbue(std::locale::classic());
  summary << "stage,count,total_ms,mean_ms,min_ms,p50_ms,p95_ms,max_ms\n"
          << std::fixed << std::setprecision(6);
  for (auto &[stage, values] : durations_) {
    std::sort(values.begin(), values.end());
    const auto count = values.size();
    const double total = std::accumulate(values.begin(), values.end(), 0.0);
    const auto percentile = [&](double fraction) {
      const double index = (count - 1) * fraction;
      const auto low = static_cast<std::size_t>(index);
      const auto high = static_cast<std::size_t>(std::ceil(index));
      return std::lerp(values[low], values[high], index - low);
    };
    summary << stage << ',' << count << ',' << total << ',' << total / count << ','
            << values.front() << ',' << percentile(.5) << ',' << percentile(.95) << ','
            << values.back() << '\n';
  }
  summary.close();
  if (!summary)
    throw std::runtime_error("Cannot write RPGO timing_summary.csv in " + directory_.string());
}

} // namespace rpgo
