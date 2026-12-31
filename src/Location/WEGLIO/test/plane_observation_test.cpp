#include <Eigen/Eigenvalues>
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>

#include "lio/weg_lio.h"

using namespace BASIC;
using namespace weg_lio;
namespace {
void require(bool ok, const char* message) {
  if (!ok)
    throw std::runtime_error(message);
}

struct Result {
  SE3 pose;
  ESKF::COV before, after;
  std::size_t planes;
};
class Harness {
 public:
  explicit Harness(ROSWrapper::Ptr wrapper) : runtime_(std::move(wrapper)) {}
  LioFrontend& front() { return runtime_.frontend(); }
  const LioFrontend& front() const { return runtime_.frontend(); }
  void DownSample() { front().downsample(); }
  void Observe() {
    front().observe(runtime_.diagnosticsWanted());
    runtime_.publishObservationDiagnostics();
  }
  void UpdateMap() { front().updateMap(); }
  WEGLIO runtime_;
#ifdef WEG_LIO_TEST_WEG
  void checkDenseFallback() {
    front().frame().mapping.reset(new PointCloudType(*front().frame().estimation));
    front().frame().estimation->resize(4);
    Observe();
    require(front().observations().workspace().plane_count > 4,
            "WEG did not replace exhausted coarse pool with dense points");
    require(front().filter().GetCov().allFinite(), "dense fallback corrupted covariance");
    const auto before_pose = front().filter().GetSE3();
    const auto before_cov = front().filter().GetCov();
    WegConfig weak_config = front().config().weg;
    weak_config.min_eigenvalue = 1e12;
    PlaneObservationModel weak_model(weak_config);
    weak_model.update(front().filter(), *front().map(), front().frame().estimation,
                      front().frame().mapping, front().frame().stamp, false, false,
                      front().timer());
    require((front().filter().GetSE3().matrix() - before_pose.matrix()).norm() < 1e-5,
            "all-weak measurements moved the state");
    require((front().filter().GetCov() - before_cov).norm() < 1e-5,
            "all-weak measurements falsely reduced covariance");
  }
#endif
  Result run(const VV3& map, const VV3& scan, const V3& initial, bool all_iterations) {
    ESKF::Options options;
    options.num_iterations_ = 5;
    options.quit_eps_ = all_iterations ? 0.0 : 1e-6;
    front().filter().SetInitialConditions(options, V3::Zero(), V3::Zero(), 1, V3(0, 0, -9.81));
    const M3 identity = M3::Identity();
    front().filter().SetX(SysState(100, SE3(identity, initial)));
    front().filter().SetObsTime(100);
    front().filter().SetCov(.05f * ESKF::COV::Identity());
    front().map()->insert(map);
    front().frame().estimation->clear();
    for (const V3& p : scan) {
      PointType pt;
      pt.getVector3fMap() = p;
      pt.intensity = 1;
      front().frame().estimation->push_back(pt);
    }
    front().frame().stamp = 100;
    const auto before = front().filter().GetCov();
    Observe();
    return {front().filter().GetSE3(), before, front().filter().GetCov(),
            front().observations().workspace().plane_count};
  }
};
Result run(const VV3& map, const VV3& scan, const V3& initial, bool all_iterations = false) {
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);
  options.parameter_overrides({
#ifdef WEG_LIO_TEST_WEG
      {"lio.weg.enable", true},
#endif
      {"lio.sensor.voxel_fliter_size", .25},
      {"lio.hash_map.vox_resolution", .5},
      {"lio.hash_map.hash_capacity", 10000},
      {"lio.output.pub_step", 1},
      {"slam.keyframe.enable", false},
      {"lio.extrinsic.lidar_imu", std::vector<double>{0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1}},
  });
  auto wrapper = std::make_shared<ROSWrapper>(options);
  Harness lio(wrapper);
  sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud;
  std_msgs::msg::Float64MultiArray::ConstSharedPtr metrics;
  std::vector<weg_lio::msg::ObservationCount> counts;
  auto count_sub = wrapper->create_subscription<weg_lio::msg::ObservationCount>(
      "/lio/observation/count", rclcpp::QoS(100),
      [&](weg_lio::msg::ObservationCount::ConstSharedPtr msg) { counts.push_back(*msg); });
  auto cloud_sub = wrapper->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/lio/observation/points", rclcpp::SensorDataQoS(),
      [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { cloud = msg; });
  auto metrics_sub = wrapper->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/lio/observation/metrics", rclcpp::SensorDataQoS(),
      [&](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) { metrics = msg; });
  auto result = lio.run(map, scan, initial, all_iterations);
  // spin_some may take only one sample per ready subscription in a pass.
  // Drain all five possible iteration messages, not just the last-frame diagnostics.
  for (int i = 0; i < 8; ++i) rclcpp::spin_some(wrapper);
  if (scan.empty()) {
    require(counts.empty(), "empty scan published an increment that was never computed");
  } else {
    require(counts.size() >= 2 && counts.size() <= 5, "increment messages missing or duplicated");
    if (all_iterations)
      require(counts.size() == 5, "convergence branch lost iteration 4 or 5");
    for (std::size_t i = 0; i < counts.size(); ++i) {
      const auto& count = counts[i];
      require(count.scan_id == 1 && count.iteration == i + 1, "incorrect scan/iteration indices");
      require(count.header.stamp.sec == 100 && count.header.stamp.nanosec == 0 &&
                  count.header.frame_id == "world",
              "increment count lost scan time/frame");
      require(count.input_points == scan.size() && count.observation_count <= scan.size(),
              "incorrect input/effective observation count");
#ifdef WEG_LIO_TEST_WEG
      require(std::isfinite(count.min_eigenvalue),
              "WEG increment lost its minimum pose-information eigenvalue");
#else
      require(std::isnan(count.min_eigenvalue), "regular Observe() published a WEG eigenvalue");
#endif
      if (result.planes == 0)
        require(count.observation_count == 0, "rejected points counted as observations");
    }
    require(counts.back().observation_count == result.planes,
            "last iteration count differs from accumulated residuals");
    if (map.empty())
      require(counts.size() == 2, "early convergence published nonexistent iterations");
  }

  require(cloud && metrics, "observation diagnostics were not published");
  require(cloud->width * cloud->height == result.planes,
          "diagnostic plane count differs from ESKF");
  require(metrics->data.size() == 17 && metrics->data[2] == result.planes && metrics->data[3] == 0,
          "diagnostic protocol reports removed point observations");
  int kind_offset = -1;
  int intensity_offset = -1;
  bool has_rgb = false;
  for (const auto& field : cloud->fields) {
    if (field.name == "kind") kind_offset = static_cast<int>(field.offset);
    if (field.name == "intensity") intensity_offset = static_cast<int>(field.offset);
    if (field.name == "rgb") has_rgb = true;
  }
  require(kind_offset >= 0 && intensity_offset >= 0 && !has_rgb,
          "diagnostic cloud must expose intensity and not a precomputed rgb field");
  for (std::size_t i = 0; i < cloud->width * cloud->height; ++i) {
    uint32_t kind;
    float intensity;
    std::memcpy(&kind, cloud->data.data() + i * cloud->point_step + kind_offset, sizeof(kind));
    std::memcpy(&intensity,
                cloud->data.data() + i * cloud->point_step + intensity_offset,
                sizeof(intensity));
    require(kind == 1 && std::isfinite(intensity),
            "diagnostics contain non-plane points or invalid intensity");
  }
  require(result.after.allFinite() && result.pose.matrix().allFinite(), "ESKF became non-finite");
  require((result.after - result.after.transpose()).norm() < 1e-6, "covariance lost symmetry");
  Eigen::SelfAdjointEigenSolver<ESKF::COV> eig(result.after);
  require(eig.info() == Eigen::Success && eig.eigenvalues().minCoeff() > -1e-6,
          "covariance lost positive semidefiniteness");
#ifdef WEG_LIO_TEST_WEG
  if (all_iterations && result.planes > 0)
    lio.checkDenseFallback();
#endif
  return result;
}

void productionTest() {
  // 分散的孤立体素各自仅存一个地图点：原实现 (<4 近邻) 无法产生任何平面。
  VV3 sparse;
  for (int x = -1; x <= 1; ++x)
    for (int y = -1; y <= 1; ++y) sparse.emplace_back(4 * x + .3f, 4 * y + .3f, 1.3f);
  const V3 offset(.08f, -.06f, .04f);
  const auto plane = run(sparse, sparse, offset);
  require(plane.planes == 0, "sparse test unexpectedly fitted a plane");
  require((plane.pose.t_ - offset).norm() < 1e-6,
          "isolated nearest points incorrectly moved state");
  require((plane.after - plane.before).norm() < 1e-6,
          "isolated points incorrectly added observation information");
  const auto empty = run({}, sparse, offset);
  require(empty.planes == 0 && (empty.pose.t_ - offset).norm() < 1e-6,
          "empty map produced observations");

  VV3 surface;
  for (int x = -8; x <= 8; ++x)
    for (int y = -8; y <= 8; ++y) surface.emplace_back(x * .18f + .03f, y * .18f + .04f, 2.0f);
  const auto ordinary = run(surface, surface, V3(0, 0, .03f));
  require(ordinary.planes > 0, "valid surface produced no plane observations");
  require(std::abs(ordinary.pose.t_.z()) < .01f,
          "plane observation did not correct normal displacement");
  require(ordinary.after.trace() < ordinary.before.trace(),
          "plane information did not update covariance");
  run(surface, surface, V3(0, 0, .03f), true);
  run(surface, {}, V3::Zero());
}
}  // namespace
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    productionTest();
    std::cout << "PASS: sparse points rejected, plane pose correction, covariance and blue-only "
                 "diagnostics\n";
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
