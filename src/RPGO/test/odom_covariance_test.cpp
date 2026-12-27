#include "rpgo/core/GraphOptimizer.hpp"
#include <gtsam/geometry/Pose3.h>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
using rpgo::PoseCovariance;

void check(bool okay, const char* message) {
  if (!okay) throw std::runtime_error(message);
}

void checkPropagationAndFallback() {
  rpgo::Settings settings;
  settings.odom_covariance_mode = "pose_marginals";
  rpgo::GraphOptimizer graph(settings);
  const gtsam::Pose3 relative(gtsam::Rot3::RzRyRx(0.2, -0.4, 0.6),
                              gtsam::Point3(1.0, 2.0, -0.4));
  const Eigen::Isometry3d a = Eigen::Isometry3d::Identity();
  const Eigen::Isometry3d b(relative.matrix());
  PoseCovariance pa = PoseCovariance::Zero();
  pa.diagonal() << 0.01, 0.02, 0.03, 0.04, 0.05, 0.06;
  pa(0, 4) = pa(4, 0) = 0.005;
  const PoseCovariance pb = PoseCovariance::Identity() * 0.02;

  // Independently differentiate the relative measurement in its right chart.
  PoseCovariance J;
  const double step = 1e-6;
  for (int axis = 0; axis < 6; ++axis) {
    gtsam::Vector6 dx = gtsam::Vector6::Zero();
    dx(axis) = step;
    const auto perturbed = gtsam::Pose3::Expmap(dx).between(relative);
    J.col(axis) = gtsam::Pose3::Logmap(relative.between(perturbed)) / step;
  }
  const PoseCovariance expected = pb + J * pa * J.transpose();
  check(!graph.addNode(0, a, a, a, pa), "A prior is not an odometry edge");
  const auto edge = graph.addNode(1, b, a, a, pb);
  check(edge && edge->isApprox(expected, 1e-7), "Wrong relative covariance or tangent order");

  check(!graph.addNode(2, b, b, b), "Missing marginal did not fall back");
  check(!graph.addNode(3, b, b, b, pb), "A missing endpoint reused a stale covariance");
  for (int index = 4; index <= 8; index += 2) {
    PoseCovariance invalid = pb;
    if (index == 4) invalid.setZero();
    if (index == 6) invalid(0, 0) = -1.0;
    if (index == 8) invalid(0, 0) = std::numeric_limits<double>::quiet_NaN();
    check(!graph.addNode(index, b, b, b, invalid), "Invalid marginal did not fall back");
    check(!graph.addNode(index + 1, b, b, b, pb), "Invalid endpoint was reused");
  }
  check(graph.addNode(10, b, b, b, pb).has_value(), "Valid inputs did not restore dynamic weights");
}

double solve(const std::string& solver, const std::string& mode) {
  rpgo::Settings settings;
  settings.graph_solver = solver;
  settings.odom_covariance_mode = mode;
  settings.loop_translation_sigma = 0.1;
  rpgo::GraphOptimizer graph(settings);
  const PoseCovariance cov = PoseCovariance::Identity() * 0.25;
  Eigen::Isometry3d prev = Eigen::Isometry3d::Identity();
  for (std::size_t i = 0; i < 3; ++i) {
    Eigen::Isometry3d next = Eigen::Isometry3d::Identity();
    next.translation().x() = i;
    const auto edge = graph.addNode(i, next, prev, prev, cov);
    if (i != 0) check(edge.has_value() == (mode == "pose_marginals"), "Wrong odometry covariance mode");
    prev = next;
  }
  Eigen::Matrix4d loop = Eigen::Matrix4d::Identity();
  loop(0, 3) = 1.9;
  graph.addLoop(0, 2, loop);
  return graph.estimate().at<gtsam::Pose3>(2).x();
}
}  // namespace

int main() {
  try {
    checkPropagationAndFallback();
    for (const auto* solver : {"kimera_pcm", "isam2"}) {
      const double fixed = solve(solver, "fixed");
      const double dynamic = solve(solver, "pose_marginals");
      check(dynamic < fixed - 0.01 && dynamic > 1.89,
            "Odometry covariance did not change the solution's compromise with the loop");
    }
    std::cout << "Odometry covariance propagation, fallback and graph weighting passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
