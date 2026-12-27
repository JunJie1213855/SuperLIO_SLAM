#include "rpgo_ros/LoopBackendNode.hpp"
#include <memory>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try
  {
    auto node = std::make_shared<rpgo_ros::LoopBackendNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),
                                                      2);
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
    node->finishSession();
    node.reset(); // Drain registration and optional map export while callbacks
                  // still live.
  }
  catch (const std::exception &error)
  {
    RCLCPP_ERROR(rclcpp::get_logger("rpgo_backend_node"), "RPGO failed: %s",
                 error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
