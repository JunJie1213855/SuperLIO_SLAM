#include "rpgo/core/GraphOptimizer.hpp"
#include <cmath>
#include <algorithm>
#include <gtsam/geometry/Pose3.h>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}
Eigen::Isometry3d translation(double x) {
  auto t = Eigen::Isometry3d::Identity();
  t.translation().x() = x;
  return t;
}
bool contains(const rpgo::GraphOptimizer& graph, std::size_t h, std::size_t i) {
  const auto loops = graph.activeLoops();
  return std::find(loops.begin(), loops.end(), std::pair{h, i}) != loops.end();
}
void chain(rpgo::GraphOptimizer& graph, std::size_t count) {
  for (std::size_t i = 0; i < count; ++i) {
    const auto previous = i ? graph.pose(i - 1) : translation(0);
    graph.addNode(i, translation(i), translation(i ? i - 1 : 0), previous);
  }
}

void checkPcm(rpgo::GraphOptimizer::UpdateMode mode) {
  rpgo::Settings settings;
  settings.graph_solver = "kimera_pcm";
  settings.pcm_odom_threshold = -1;
  settings.pcm_lc_threshold = 3;
  rpgo::GraphOptimizer graph(settings, mode);
  chain(graph, 12);
  // An isolated wrong hypothesis may initially be selected. Two mutually
  // consistent correct loops must replace it, rather than merely append.
  graph.addLoop(0, 9, translation(40).matrix());
  check(contains(graph, 0, 9), "First hypothesis was not tracked");
  check(graph.pose(9).translation().x() > 10.0, "Selected loop did not affect the estimate");
  graph.addLoop(1, 10, translation(9).matrix());
  graph.addLoop(2, 11, translation(9).matrix());
  check(!contains(graph, 0, 9), "PCM failed to remove previously selected wrong loop");
  check(contains(graph, 1, 10) && contains(graph, 2, 11), "Consistent clique not selected");
  check(std::abs(graph.pose(11).translation().x() - 11) < 1e-3,
        "Rejected loop still deforms trajectory");
  // Propagation after correction must use the latest optimized previous pose.
  const auto last = graph.pose(11);
  graph.addNode(12, translation(12), translation(11), last);
  check(std::abs(graph.pose(12).translation().x() - 12) < 1e-3,
        "Odometry after PCM update is discontinuous");
  settings.pcm_odom_threshold = 1;
  rpgo::GraphOptimizer gated(settings, mode);
  chain(gated, 12);
  const auto before_reject = gated.pose(9);
  gated.addLoop(0, 9, translation(40).matrix());
  check(gated.activeLoops().empty(), "Odometry consistency gate ignored");
  check(gated.pose(9).isApprox(before_reject, 1e-8), "Rejected edge changed the pose");
}
}

int main() {
  try {
    using Mode = rpgo::GraphOptimizer::UpdateMode;
    checkPcm(Mode::Batch);
    checkPcm(Mode::Incremental);
    rpgo::Settings settings;
    settings.graph_solver = "isam2";
    for (const auto mode : {Mode::Batch, Mode::Incremental}) {
      rpgo::GraphOptimizer graph(settings, mode);
      chain(graph, 4);
      graph.addLoop(0, 3, translation(2.8).matrix());
      check(contains(graph, 0, 3), "iSAM2 loop path broken");
      graph.addNode(4, translation(4), translation(3), graph.pose(3));
      graph.addLoop(1, 4, translation(2.8).matrix());
      check(contains(graph, 0, 3) && contains(graph, 1, 4), "New loop lost an existing factor");
    }
    settings.graph_solver = "typo";
    bool rejected = false;
    try { rpgo::GraphOptimizer invalid(settings); }
    catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "Unknown optimizer silently accepted");
    std::cout << "PASS batch and incremental PCM clique reselection, odometry, and iSAM2\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
