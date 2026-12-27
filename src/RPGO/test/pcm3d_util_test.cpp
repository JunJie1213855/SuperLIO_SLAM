#include "rpgo/core/GenericSolver.h"
#include "rpgo/core/RobustSolver.h"
#include "rpgo/utils/GeometryUtils.h"
#include "rpgo/utils/Logger.h"

#include <gtsam/inference/Symbol.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <unistd.h>

namespace {
void check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
void checkSimplePcm() {
  rpgo::detail::RobustSolverParams params;
  params.setPcmSimple3DParams(.5, .1, rpgo::detail::Verbosity::QUIET);
  rpgo::detail::RobustSolver solver(params);
  const auto noise = gtsam::noiseModel::Isotropic::Sigma(6, .1);
  const auto step = gtsam::Pose3(gtsam::Rot3::RzRyRx(.03, -.02, .04),
                               gtsam::Point3(1, .1, .2));
  gtsam::Pose3 current;
  for (std::size_t i = 0; i < 4; ++i) {
    gtsam::NonlinearFactorGraph factors;
    gtsam::Values initial;
    if (!i) factors.add(gtsam::PriorFactor<gtsam::Pose3>(0, current, noise));
    else {
      current = current.compose(step);
      factors.add(gtsam::BetweenFactor<gtsam::Pose3>(i - 1, i, step, noise));
    }
    initial.insert(i, current);
    solver.update(factors, initial, false);
  }
  gtsam::NonlinearFactorGraph loop;
  loop.add(gtsam::BetweenFactor<gtsam::Pose3>(0, 3, current, noise));
  solver.update(loop);
  check(solver.getNumLCInliers() == 1, "Simple PCM did not select the consistent spatial loop");
  check(solver.calculateEstimate().at<gtsam::Pose3>(3).equals(current, 1e-8),
        "Simple PCM altered exact spatial measurements");
}
void checkPriorRemoval() {
  const auto noise = gtsam::noiseModel::Isotropic::Sigma(6, .1);
  const gtsam::Symbol a('a', 0), b('b', 0);
  gtsam::NonlinearFactorGraph graph;
  graph.add(gtsam::PriorFactor<gtsam::Pose3>(a, gtsam::Pose3(), noise));
  graph.add(gtsam::PriorFactor<gtsam::Pose3>(b, gtsam::Pose3(), noise));
  gtsam::Values values;
  values.insert(a, gtsam::Pose3());
  values.insert(b, gtsam::Pose3());
  rpgo::detail::GenericSolver solver;
  solver.setQuiet();
  solver.update(graph, values);
  solver.removePriorsWithPrefix('a');
  const auto factors = solver.getFactorsUnsafe();
  check(factors.size() == 1 && factors[0]->front() == b,
        "Spatial prior removal retained the wrong prefix");
}
void checkExport(const std::filesystem::path& file) {
  const auto pose = gtsam::Pose3(gtsam::Rot3::RzRyRx(.2, -.15, .3),
                               gtsam::Point3(1, 2, 3));
  gtsam::Vector6 sigmas;
  sigmas << .1, .2, .3, .4, .5, .6;
  const auto noise = gtsam::noiseModel::Diagonal::Sigmas(sigmas);
  gtsam::NonlinearFactorGraph graph;
  graph.add(gtsam::BetweenFactor<gtsam::Pose3>(0, 1, pose, noise));
  gtsam::Values values;
  values.insert(0, gtsam::Pose3());
  values.insert(1, pose);
  values.insert(2, gtsam::Point3(7, 8, 9));
  rpgo::detail::writeG2o(graph, values, file.string());
  std::ifstream input(file);
  int vertices = 0, landmarks = 0, edges = 0;
  std::string line;
  while (std::getline(input, line)) {
    std::istringstream row(line);
    std::string tag;
    row >> tag;
    if (tag == "VERTEX_SE3:QUAT") {
      ++vertices;
      std::size_t key;
      row >> key;
      std::vector<double> data;
      for (double value; row >> value;) data.push_back(value);
      check(data.size() == 7, "Pose export lost a spatial coordinate or quaternion component");
      if (key == 1) {
        check(std::abs(data[2] - 3) < 1e-8, "Pose export lost altitude");
        const gtsam::Pose3 recovered(gtsam::Rot3::Quaternion(data[6], data[3], data[4], data[5]),
                                    gtsam::Point3(data[0], data[1], data[2]));
        check(recovered.equals(pose, 1e-5), "Export changed roll, pitch or yaw");
      }
    } else if (tag == "VERTEX_TRACKXYZ") {
      ++landmarks;
    } else if (tag == "EDGE_SE3:QUAT") {
      ++edges;
      std::size_t from, to;
      row >> from >> to;
      std::vector<double> data;
      for (double value; row >> value;) data.push_back(value);
      check(from == 0 && to == 1 && data.size() == 28,
            "Edge export lost the six-dimensional information matrix");
      check(std::abs(data[7] - 6.25) < 1e-4 && std::abs(data[22] - 100) < 1e-4,
            "Information matrix translation/rotation order changed");
    } else throw std::runtime_error("Unexpected exported record");
  }
  check(vertices == 2 && landmarks == 1 && edges == 1, "Spatial export record counts differ");
  rpgo::detail::PoseWithCovariance<gtsam::Pose3> covariance;
  check(covariance.covariance_matrix.rows() == 6, "Pose covariance is not six-dimensional");
}
}  // namespace
int main() {
  const auto file = std::filesystem::temp_directory_path() /
                    ("rpgo-spatial-" + std::to_string(getpid()) + ".g2o");
  try {
    checkSimplePcm();
    checkPriorRemoval();
    checkExport(file);
    std::filesystem::remove(file);
    std::cout << "PASS spatial Simple PCM, prior removal and SE3 G2O export\n";
    return 0;
  } catch (const std::exception& e) {
    std::filesystem::remove(file);
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
