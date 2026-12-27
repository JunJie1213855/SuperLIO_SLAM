#pragma once

#include "rpgo/core/Backend.hpp"
#include <gtsam/nonlinear/Values.h>
#include <memory>

namespace rpgo {
// Internal graph adapter. The backend serializes all calls under graph_mutex_.
class GraphOptimizer {
 public:
  enum class UpdateMode { Batch, Incremental };
  explicit GraphOptimizer(const Settings& settings, UpdateMode mode = UpdateMode::Batch);
  ~GraphOptimizer();
  struct SavedEdge {
    std::size_t from, to;
    Eigen::Matrix4d transform;
    PoseCovariance information;
    bool odometry;
  };
  // Offline initialization: measurements are read from the saved graph, never
  // inferred across independent source-session coordinate systems.
  void restoreSavedGraph(const std::vector<Eigen::Isometry3d>& initial,
                         const std::vector<SavedEdge>& edges,
                         const std::vector<std::size_t>& tracks);

  // 添加里程计前后节点和对应的里程计边
  // Returns the covariance of the newly added edge when using pose marginals.
  std::optional<PoseCovariance> addNode(
      std::size_t index, const Eigen::Isometry3d& raw,
      const Eigen::Isometry3d& previous_raw,
      const Eigen::Isometry3d& previous_optimized,
      const std::optional<PoseCovariance>& raw_covariance = std::nullopt);
  // 添加回环节点和边
  void addLoop(std::size_t historical, std::size_t current,
               const Eigen::Matrix4d& transform);
  // 估计
  Eigen::Isometry3d pose(std::size_t index) const;
  gtsam::Values estimate() const;
  std::vector<std::pair<std::size_t, std::size_t>> activeLoops() const;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace rpgo
