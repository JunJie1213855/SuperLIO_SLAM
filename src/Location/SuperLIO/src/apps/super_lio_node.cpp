#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "lio/super_lio.h"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto adapter = std::make_shared<LI2Sup::ROSWrapper>();
    auto lio = std::make_shared<LI2Sup::SuperLIO>(adapter);
    auto timer = adapter->create_wall_timer(
        std::chrono::milliseconds(2), [lio] { lio->process(); }, adapter->getSensorCallbackGroup());
    rclcpp::spin(adapter);
    timer->cancel();
    timer.reset();
    if (!lio->saveMap())
      result = 1;
    lio->printTimeRecord();
  } catch (const std::exception& error) {
    RCLCPP_ERROR(rclcpp::get_logger("super_lio_node"), "LIO failed: %s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
