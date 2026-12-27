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
  // ==================== 核心 API ====================
  /*! 在节点上创建观测诊断的 ROS 发布器。
   * @param node 用于创建发布器的 ROS 2 节点
   */
  explicit ObservationPublisher(rclcpp::Node& node);
  /*! 返回是否有点云残差或标量指标订阅者，用于决定是否采集重型诊断样本。 */
  [[nodiscard]] bool wanted() const;
  /*! 发布一次 ESKF 增量求解前的有效观测计数及 DALIO 最小特征值。
   * @param event 本轮迭代的传感器时间、扫描/迭代序号、输入点数、关联数和特征值
   */
  void publishIteration(const ObservationIteration& event);
  /*! 将当前前端工作区编码为残差点云与标量指标消息。
   * @param frontend 其工作区、观测前位姿和当前滤波状态在调用期间保持稳定
   * @note 仅当 wanted() 为 true 时调用；残差样本来自最后一次线性化。
   */
  void publish(const LioFrontend& frontend);

 private:
  // ==================== 核心成员 ====================
  // 点级残差诊断点云发布器 /lio/observation/points
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_;
  // 标量观测指标发布器 /lio/observation/metrics
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr metrics_;
  // 每轮迭代计数与最小特征值发布器 /lio/observation/count
  rclcpp::Publisher<super_lio_slam::msg::ObservationCount>::SharedPtr counts_;
};
}  // namespace LI2Sup
