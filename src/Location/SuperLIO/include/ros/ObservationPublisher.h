#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "lio/LioFrontend.h"
#include "super_lio_slam/msg/observation_count.hpp"

namespace LI2Sup {
/**
 * @brief 将前端的数值观测结果编码为 ROS 诊断话题。
 *
 * @par 核心 API / 数据
 * - wanted()：检查残差点云或指标订阅，供前端按需采集重型样本。
 * - publishIteration()：发布每轮标量计数和 DALIO 最小特征值。
 * - publish()：发布点云字段、残差与姿态修正等指标。
 *
 * @par 职责与约定
 * 对象持有 publisher，数值状态由调用方提供，调用期间前端状态须稳定。
 * 仅订阅计数话题不会要求采集完整残差点云。消息时间采用扫描结束传感器时间。
 * world 标签沿用节点协议；重定位前后的坐标数值由控制器阶段决定。
 *
 * @par 使用示例
 * @code{.cpp}
 * LI2Sup::ObservationPublisher output(*node);
 * if (output.wanted()) output.publish(frontend);
 * @endcode
 */
class ObservationPublisher {
 public:
  explicit ObservationPublisher(rclcpp::Node& node);
  [[nodiscard]] bool wanted() const;
  void publishIteration(const ObservationIteration& event);
  void publish(const LioFrontend& frontend);

 private:
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr metrics_;
  rclcpp::Publisher<super_lio_slam::msg::ObservationCount>::SharedPtr counts_;
};
}  // namespace LI2Sup
