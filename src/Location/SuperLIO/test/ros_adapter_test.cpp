#include <algorithm>
#include <array>
#include <cstring>
#include <filesystem>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string_view>

#include "lio/super_lio.h"

using namespace LI2Sup;

namespace {
void require(bool valid, std::string_view message) {
  if (!valid)
    throw std::runtime_error(std::string(message));
}

// Exercise decoding and synchronization through the actual ROS subscriptions.
void checkVelodyneTimes(int lidar_type) {
  const std::string prefix = "/velodyne_time_test_" + std::to_string(lidar_type);
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"lio.sensor.lidar_type", lidar_type},
                               {"lio.sensor.filter_rate", 3},
                               {"lio.ros.lidar_topic", prefix + "/points"},
                               {"lio.ros.imu_topic", prefix + "/imu"}});
  auto adapter = std::make_shared<ROSWrapper>(options);
  auto source = std::make_shared<rclcpp::Node>("velodyne_time_source_" + std::to_string(lidar_type));
  auto points = source->create_publisher<sensor_msgs::msg::PointCloud2>(
      prefix + "/points", rclcpp::SensorDataQoS());
  auto imu = source->create_publisher<sensor_msgs::msg::Imu>(prefix + "/imu",
                                                           rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(adapter);
  executor.add_node(source);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (points->get_subscription_count() == 0 || imu->get_subscription_count() == 0) {
    require(std::chrono::steady_clock::now() < deadline, "sensor subscriptions not discovered");
    executor.spin_once(std::chrono::milliseconds(10));
  }
  int stamp = 100;
  auto decode = [&](sensor_msgs::msg::PointCloud2 message,
                    const std::vector<sensor_msgs::msg::PointCloud2>& rejected = {}) {
    message.header.stamp.sec = stamp;
    for (auto invalid : rejected) {
      invalid.header.stamp.sec = stamp - 1;
      points->publish(invalid);
    }
    points->publish(message);
    sensor_msgs::msg::Imu sample;
    sample.header.stamp.sec = stamp + 1;
    sample.linear_acceleration.z = 9.81;
    imu->publish(sample);
    MeasureGroup measurements;
    const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (!adapter->sync_measure(measurements)) {
      require(std::chrono::steady_clock::now() < limit, "valid Velodyne scan was not synchronized");
      executor.spin_once(std::chrono::milliseconds(10));
    }
    stamp += 10;
    return measurements.lidar;
  };
  auto cloud = [](std::initializer_list<float> times) {
    pcl::PointCloud<velodyne_ros::Point> input;
    for (const float time : times) {
      velodyne_ros::Point point{};
      point.x = 1;
      point.time = time;
      input.push_back(point);
    }
    sensor_msgs::msg::PointCloud2 message;
    pcl::toROSMsg(input, message);
    return message;
  };
  const auto close = [](double a, double b) { return std::abs(a - b) < 1e-7; };
  for (const auto times : {std::array<float, 4>{-.04f, -.10f, -.01f, -.08f},
                           std::array<float, 4>{.04f, .01f, .10f, .02f},
                           std::array<float, 4>{0.f, -.05f, .05f, -.02f}}) {
    const double header = stamp;
    auto scan = decode(cloud({times[0], times[1], times[2], times[3]}));
    require(close(scan.start_time, header + *std::min_element(times.begin(), times.end())) &&
                close(scan.end_time, header + *std::max_element(times.begin(), times.end())),
            "scan bounds must include unsampled extrema and support signed/unsorted times");
    require(scan.pc->size() == 2, "Velodyne thinning changed");
    for (std::size_t i = 0; i < scan.pc->size(); ++i) {
      const auto& point = (*scan.pc)[i];
      require(point.offset_time >= 0 &&
                  close(scan.start_time + point.offset_time, header + times[i * 3]),
              "time normalization changed absolute point time");
    }
  }
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  // Nonfinite times and invalid geometry must not define the scan interval.
  auto mixed = cloud({nan, -.1f, .02f, -.03f, inf, -10.f});
  const float invalid_x = nan;
  const auto x = std::find_if(mixed.fields.begin(), mixed.fields.end(),
                             [](const auto& f) { return f.name == "x"; });
  std::memcpy(mixed.data.data() + 5 * mixed.point_step + x->offset, &invalid_x, sizeof(float));
  double header = stamp;
  auto scan = decode(mixed);
  require(scan.pc->size() == 1 && close(scan.start_time, header - .1f) &&
              close(scan.end_time, header + .02f) &&
              close(scan.start_time + scan.pc->front().offset_time, header - .03f),
          "invalid point coordinates/times contaminated Velodyne scan");

  // Empty, all-invalid and no-retained-point scans must not enter the queue.
  header = stamp;
  scan = decode(cloud({0.f}), {cloud({}), cloud({nan, inf}), cloud({nan, .01f, .02f})});
  require(close(scan.start_time, header), "empty/invalid scan entered synchronizer");

  pcl::PointCloud<pcl::PointXYZI> untimed;
  pcl::PointXYZI point{};
  point.x = 1;
  untimed.push_back(point);
  sensor_msgs::msg::PointCloud2 message;
  pcl::toROSMsg(untimed, message);
  header = stamp;
  scan = decode(message);
  require(close(scan.start_time, header) && close(scan.end_time, header) &&
              scan.pc->size() == 1 && scan.pc->front().offset_time == 0,
          "missing-time compatibility path changed");
}
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    checkVelodyneTimes(LID_TYPE::VELO16);
    checkVelodyneTimes(LID_TYPE::VELO32);
    rclcpp::NodeOptions first_options;
    std::string topic = "/first/imu";
    first_options.parameter_overrides(
        {{"lio.sensor.voxel_fliter_size", .25}, {"lio.ros.imu_topic", topic}});
    auto first = std::make_shared<ROSWrapper>(first_options);
    SuperLIO first_runtime(first);
    topic.assign("/changed/imu");
    rclcpp::NodeOptions second_options;
    second_options.parameter_overrides(
        {{"lio.sensor.voxel_fliter_size", .75}, {"lio.ros.imu_topic", "/second/imu"}});
    auto second = std::make_shared<ROSWrapper>(second_options);
    SuperLIO second_runtime(second);
    require(first_runtime.frontend().config().downsample.voxel_size_m == .25f &&
                second_runtime.frontend().config().downsample.voxel_size_m == .75f,
            "ROS configuration leaked across runtimes");
    require(first->config().imu_topic == "/first/imu", "stored topic borrowed temporary storage");
    require(first_runtime.frontend().map() != second_runtime.frontend().map(),
            "runtimes share mutable map state");
    for (const auto length : {0, 11, 13}) {
      rclcpp::NodeOptions invalid;
      invalid.parameter_overrides({{"lio.extrinsic.lidar_imu", std::vector<double>(length, 0.0)}});
      bool rejected = false;
      try {
        auto adapter = std::make_shared<ROSWrapper>(invalid);
      } catch (const std::invalid_argument&) {
        rejected = true;
      }
      require(rejected, "invalid extrinsic length reached unchecked array indexing");
    }
    require(argc > 1, "sensor configuration directory missing");
    std::size_t configurations = 0;
    for (const auto& entry : std::filesystem::directory_iterator(argv[1])) {
      if (entry.path().extension() != ".yaml")
        continue;
      rclcpp::NodeOptions options;
      options.arguments({"--ros-args", "--params-file", entry.path().string()});
      auto adapter = std::make_shared<ROSWrapper>(options);
      adapter->config().validate();
      ++configurations;
    }
    require(configurations > 0, "no sensor profiles were validated");
    std::cout << "PASS: ROS ownership, parameter bounds and " << configurations
              << " sensor YAML profiles\n";
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
