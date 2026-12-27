#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string_view>

#include "lio/super_lio.h"

using namespace LI2Sup;

namespace {
void require(bool valid, std::string_view message) {
  if (!valid)
    throw std::runtime_error(std::string(message));
}
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try {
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
