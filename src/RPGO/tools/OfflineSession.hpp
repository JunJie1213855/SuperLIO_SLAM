#pragma once

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace rpgo {

std::string offlineCapabilities();

// One owner per loaded GUI Session. Run, commit and discard must be serialized.
class OfflineSession {
public:
  using Log = std::function<void(const std::string &)>;
  using Cancel = std::function<bool()>;
  OfflineSession();
  ~OfflineSession();

  // Returns row-major KITTI poses. The caller publishes the staged result and
  // commits its path, or discards the in-memory graph if publication fails.
  std::vector<double> run(const std::map<std::string, std::string> &args,
                          bool save_map, bool incremental, const Log &log,
                          const Cancel &cancel = {});
  void commit(const std::string &result);
  void discard();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace rpgo
