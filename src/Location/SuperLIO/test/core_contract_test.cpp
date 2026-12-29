#include <pcl/io/pcd_io.h>

#include <chrono>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory_resource>
#include <stdexcept>
#include <string_view>

#include "lio/LioFrontend.h"
#include "lio/MapRecorder.h"
#include "lio/MeasurementSynchronizer.h"

using namespace LI2Sup;
using namespace BASIC;

namespace {
void require(bool ok, std::string_view message) {
  if (!ok)
    throw std::runtime_error(std::string(message));
}

template <class Function>
void rejects(Function&& function, std::string_view message) {
  bool rejected = false;
  try {
    function();
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  require(rejected, message);
}

CloudPtr surface() {
  auto cloud = std::make_shared<PointCloudType>();
  for (int x = -8; x <= 8; ++x)
    for (int y = -8; y <= 8; ++y) {
      PointType point;
      point.x = x * .18f + .03f;
      point.y = y * .18f + .04f;
      point.z = 2.0f;
      point.intensity = 1;
      cloud->push_back(point);
    }
  return cloud;
}

MeasureGroup measurements(int frame, float gyro = 0.0f) {
  MeasureGroup group;
  group.lidar.start_time = 100.0 + frame * .1;
  group.lidar.end_time = 100.0 + (frame + 1) * .1;
  group.lidar.pc = std::make_shared<pcl::PointCloud<PointXTZIT>>();
  for (const auto& point : *surface())
    group.lidar.pc->emplace_back(point.x, point.y, point.z, point.intensity, .1f);
  for (int i = 1; i <= 10; ++i) {
    IMUData sample;
    sample.secs = group.lidar.start_time + i * .01;
    sample.acc = V3(0, 0, 9.81f);
    sample.gyr = V3(0, 0, gyro);
    group.imu.push_back(sample);
  }
  return group;
}

void configurationContracts() {
  rejects(
      [] {
        DalioConfig invalid;
        invalid.batch_size = 0;
        PlaneObservationModel model(invalid);
      },
      "zero DALIO batch would prevent selection progress");
  LioConfig config;
  config.validate();
  config.sensor.filter_rate = 0;
  rejects([&] { config.validate(); }, "zero sensor stride accepted");
  config = {};
  config.filter.num_iterations_ = 0;
  rejects([&] { config.validate(); }, "zero filter iterations accepted");
  rejects([&] { ESKF invalid(config.filter); },
          "direct ESKF construction accepted zero iterations");
  config = {};
  config.extrinsic.imu_from_lidar.R_.setZero();
  rejects([&] { config.validate(); }, "invalid extrinsic rotation accepted");
  config = {};
  config.output.publish_step = 0;
  rejects([&] { config.validate(); }, "zero publish step accepted");
  config = {};
  config.recorder.enabled = true;
  config.recorder.directory = "/tmp";
  config.recorder.filename = "../outside.pcd";
  rejects([&] { config.validate(); }, "map filename escaped its directory");
}

void instanceAndResetContracts() {
  LioFrontend first({}), second({});
  for (int i = 0; i < 4; ++i)
    require(!first.processFrame(measurements(i, .02f), false),
            "initialization published a tracking frame");
  require(!second.processFrame(measurements(0, -.03f), false),
          "initialization state leaked across instances");
  require(second.stage() == LioFrontend::Stage::InitializingImu,
          "second instance reused first IMU statistics");
  require(!first.processFrame(measurements(4, .02f), false),
          "initialization transition published a frame");
  require(first.stage() == LioFrontend::Stage::SeedingMap, "first instance did not initialize");
  require(std::abs(first.filter().GetSysState().bg.z() - .02f) < 1e-6,
          "gyro initialization is incorrect");
  for (int i = 5; i < 9; ++i)
    require(!first.processFrame(measurements(i, .02f), false),
            "map bootstrap published a tracking frame");
  require(first.stage() == LioFrontend::Stage::Tracking, "four-scan map bootstrap changed");
  require(first.processFrame(measurements(9, .02f), false), "tracking did not advance");
  require(first.frameIndex() == 10, "frame counter advanced more than once per scan");
  require(first.filter().GetCov().allFinite(), "tracking corrupted covariance");
  first.reset();
  require(first.stage() == LioFrontend::Stage::InitializingImu && first.frameIndex() == 0,
          "reset retained stage or frame count");
  require(first.frame().deskewed->empty() && first.worldPoints().empty(),
          "reset retained cloud data");
  require(first.observations().workspace().plane_count == 0, "reset retained observation state");
  require(!first.processFrame(measurements(0), false),
          "reset retained initialization sample count");
  require(first.stage() == LioFrontend::Stage::InitializingImu,
          "reset did not reset IMU statistics");

  LioConfig timed_config;
  timed_config.timing = true;
  LioFrontend timed(timed_config), plain({});
  for (int i = 0; i < 11; ++i) {
    const bool timed_result = timed.processFrame(measurements(i), false);
    const bool plain_result = plain.processFrame(measurements(i), false);
    require(timed_result == plain_result, "timing changed state transitions");
  }
  require((timed.filter().GetSE3().matrix() - plain.filter().GetSE3().matrix()).norm() < 1e-5,
          "timing changed the frame pipeline");
  require((timed.filter().GetCov() - plain.filter().GetCov()).norm() < 1e-5,
          "timing changed covariance");
}

void synchronizationContracts() {
  MeasurementSynchronizer sync;
  auto scan = measurements(0).lidar;
  scan.start_time = 1.0;
  scan.end_time = 1.1;
  require(sync.pushLidar(scan), "valid scan rejected");
  MeasureGroup output;
  require(!sync.tryPop(output), "scan advanced without IMU coverage");
  IMUData imu;
  imu.acc = V3(0, 0, 9.81f);
  imu.secs = 1.05;
  require(sync.pushImu(imu) == MeasurementSynchronizer::InputStatus::Accepted,
          "valid IMU rejected");
  require(!sync.tryPop(output), "incomplete scan advanced");
  imu.secs = 1.1;
  require(sync.pushImu(imu) == MeasurementSynchronizer::InputStatus::Accepted,
          "endpoint IMU rejected");
  imu.secs = 1.2;
  require(sync.pushImu(imu) == MeasurementSynchronizer::InputStatus::Accepted,
          "future IMU rejected");
  require(sync.tryPop(output) && output.imu.size() == 2 && output.imu.back().secs == 1.1,
          "synchronization did not include the scan endpoint");
  require(sync.imuCount() == 1, "synchronization consumed the next scan's IMU sample");
  imu.secs = 0.5;
  require(sync.pushImu(imu) == MeasurementSynchronizer::InputStatus::TimeRollback &&
              sync.imuCount() == 1,
          "rollback did not clear the IMU queue");
  imu.secs = std::numeric_limits<double>::quiet_NaN();
  require(sync.pushImu(imu) == MeasurementSynchronizer::InputStatus::Invalid,
          "nonfinite IMU time accepted");
  sync.reset();
  require(sync.imuCount() == 0 && sync.lidarCount() == 0, "synchronizer reset left buffered data");
}

void failedUpdateContract() {
  ESKF filter;
  filter.SetInitialConditions({}, V3::Zero(), V3::Zero(), 1, V3(0, 0, -9.81f));
  filter.SetX(SysState(100));
  filter.SetObsTime(100);
  const auto pose = filter.GetSE3();
  const auto covariance = filter.GetCov();
  int calls = 0;
  const bool updated =
      filter.UpdateObserve([&](const ESKF::KFState&, M6& information, V6& gradient) {
        information = M6::Identity();
        gradient = V6::Ones();
        if (++calls == 2)
          gradient[0] = std::numeric_limits<float>::quiet_NaN();
      });
  require(!updated && calls == 2, "nonfinite observation update was accepted");
  require((filter.GetSE3().matrix() - pose.matrix()).norm() == 0 &&
              (filter.GetCov() - covariance).norm() == 0,
          "failed update retained a partial state injection");
}

class CountingResource final : public std::pmr::memory_resource {
 public:
  std::size_t allocations = 0;

 private:
  void* do_allocate(std::size_t size, std::size_t alignment) override {
    ++allocations;
    return std::pmr::new_delete_resource()->allocate(size, alignment);
  }
  void do_deallocate(void* address, std::size_t size, std::size_t alignment) override {
    std::pmr::new_delete_resource()->deallocate(address, size, alignment);
  }
  bool do_is_equal(const std::pmr::memory_resource& other) const noexcept override {
    return this == &other;
  }
};

void pmrWorkspaceContract() {
  CountingResource memory;
  DalioConfig config;
  config.enabled = true;
  PlaneObservationModel model(config, &memory);
  LocalVoxelMap map(LocalVoxelMap::Options{.5f, 10000});
  const auto cloud = surface();
  VV3 points;
  for (const auto& point : *cloud) points.push_back(point.getVector3fMap());
  map.insert(points);
  ESKF filter;
  Timer timer;
  const auto run = [&] {
    filter.SetInitialConditions({}, V3::Zero(), V3::Zero(), 1, V3(0, 0, -9.81f));
    filter.SetX(SysState(100));
    filter.SetObsTime(100);
    model.update(filter, map, cloud, cloud, 100, false, false, timer);
    require(filter.GetCov().allFinite(), "pmr workspace corrupted the filter");
  };
  run();
  const auto warm_allocations = memory.allocations;
  for (int i = 0; i < 5; ++i) run();
  require(memory.allocations == warm_allocations, "DALIO scratch allocated upstream after warmup");
  std::cout << "DALIO scratch upstream allocations: warmup=" << warm_allocations
            << ", next five frames=0\n";
}

void weakGainContracts() {
  LioConfig invalid;
  invalid.dalio.stop_on_plateau = true;
  rejects([&] { invalid.validate(); }, "early stop requires monitoring");
  invalid.dalio.enabled = invalid.dalio.monitor_gain = true;
  invalid.dalio.min_gain = 1;
  rejects([&] { invalid.validate(); }, "invalid weak gain threshold accepted");

  LocalVoxelMap map(LocalVoxelMap::Options{.5f, 10000});
  const auto cloud = surface();
  VV3 points;
  for (const auto& point : *cloud) points.push_back(point.getVector3fMap());
  map.insert(points);
  for (bool stop : {false, true}) {
    DalioConfig options;
    options.enabled = options.monitor_gain = true;
    options.stop_on_plateau = stop;
    options.batch_size = 64;
    options.min_gain = .99;
    PlaneObservationModel model(options);
    ESKF filter;
    filter.SetInitialConditions({}, V3::Zero(), V3::Zero(), 1, V3(0, 0, -9.81f));
    filter.SetX(SysState(100));
    filter.SetObsTime(100);
    Timer timer;
    model.update(filter, map, cloud, cloud, 100, false, false, timer);
    const auto& w = model.workspace();
    require(w.plateau == stop && w.weak_dimensions >= 3, "planar gain stop or projection failed");
    require(w.selected_points == (stop ? 192 : cloud->size()), "unexpected plateau batch count");
    require(w.last_gain >= 0 && w.last_gain <= 1, "invalid variance gain");
  }
}

void recorderContracts() {
  const auto directory =
      std::filesystem::temp_directory_path() /
      ("superlio recorder " +
       std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::create_directories(directory / "PCD");
  std::ofstream(directory / "PCD" / "keep.txt") << "previous session";
  MapRecorderConfig config;
  config.enabled = true;
  config.directory = directory;
  config.filename = "map.pcd";
  config.save_interval = 1;
  FrameData frame;
  frame.deskewed = surface();
  frame.mapping = frame.deskewed;
  MapRecorder recorder(config);
  require(static_cast<bool>(recorder.record(frame, NavState(100))), "map fragment write failed");
  require(static_cast<bool>(recorder.finish()), "map finalization failed");
  require(static_cast<bool>(recorder.finish()), "map finalization is not idempotent");
  require(!recorder.record(frame, NavState(101)), "recorder accepted data after finalization");
  require(std::filesystem::is_regular_file(directory / "PCD" / "keep.txt"),
          "recorder removed another session's data");
  PointCloudType saved;
  require(pcl::io::loadPCDFile<PointType>((directory / "map.pcd").string(), saved) == 0 &&
              saved.size() == frame.deskewed->size(),
          "final map differs from recorded cloud");
  std::ofstream(directory / "blocked") << "file";
  config.directory = directory / "blocked";
  MapRecorder blocked(config);
  require(!blocked.record(frame, NavState(100)), "map I/O failure was reported as success");
  // This exact path was created by the test and is never derived from configuration.
  std::filesystem::remove_all(directory);
}
}  // namespace

int main() {
  try {
    configurationContracts();
    instanceAndResetContracts();
    synchronizationContracts();
    failedUpdateContract();
    pmrWorkspaceContract();
    weakGainContracts();
    recorderContracts();
    std::cout << "PASS: configuration, instance isolation, reset, pipeline, synchronization, pmr "
                 "and map I/O\n";
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
