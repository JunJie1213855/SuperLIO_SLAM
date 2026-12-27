#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace rpgo {

// A run owns a new output directory. Both the ingest and worker threads may
// append rows. Finish is called after producers have stopped.
class StageTiming {
public:
  explicit StageTiming(const std::filesystem::path &directory);

  void add(std::string_view stage, std::size_t sequence, std::int64_t stamp_ns, double duration_ms,
           std::optional<std::size_t> historical = {}, std::optional<std::size_t> loop_count = {},
           std::optional<std::size_t> active_loop_count = {});
  void finish();

private:
  std::filesystem::path directory_;
  std::ofstream records_;
  std::map<std::string, std::vector<double>, std::less<>> durations_;
  std::mutex mutex_;
  std::size_t unflushed_ = 0;
};

} // namespace rpgo
