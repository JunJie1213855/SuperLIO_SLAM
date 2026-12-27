#pragma once
#include "lio/LioFrontend.h"
#include "lio/MapRecorder.h"
#include "ros/ObservationPublisher.h"
#include "ros/ROSWrapper.h"

namespace LI2Sup {
// ROS orchestration only. Numerical state and workspaces live in LioFrontend.
/**
 * @brief 普通建图节点的运行编排器，连接 ROS 适配器、数值前端、诊断和地图记录。
 *
 * @par 核心 API / 数据
 * - 构造函数注入 ROSWrapper，并建立拥有明确生命周期的前端和发布器。
 * - process()：同步一帧，推进前端，发布诊断和输出，并调用地图记录器。
 * - frontend()：提供数值前端入口；saveMap() 返回必须检查的保存结果。
 * - printTimeRecord()：输出帧计数和各阶段耗时。
 *
 * @par 职责与约定
 * 调用 process() 的定时器必须使用 adapter 的传感器互斥回调组。
 * 预测、诊断回调使用 weak_ptr，适配器可以安全长寿于运行器。
 * 数值模型位于 LioFrontend；重定位通过组合此运行器复用连接和诊断。
 *
 * @par 使用示例
 * @code{.cpp}
 * auto adapter = std::make_shared<LI2Sup::ROSWrapper>();
 * LI2Sup::SuperLIO runtime(adapter);
 * runtime.process();
 * if (auto saved = runtime.saveMap(); !saved) { } // 处理 saved.error
 * @endcode
 */
class SuperLIO final {
 public:
  // ==================== 核心 API ====================
  /*! 绑定 ROS 适配器并建立前端、观测发布器和地图记录器。
   * @param adapter 非空 ROS 适配器；本对象共享其所有权并安装 IMU 预测回调
   * @throws std::invalid_argument adapter 为空时抛出
   */
  explicit SuperLIO(ROSWrapper::Ptr adapter);
  /*! 取出一组同步测量并推进一次普通建图处理；跟踪完成后再发布与记录。
   * @note 必须在 adapter 的传感器互斥回调组内调用；未同步到新测量时直接返回。
   */
  void process();
  /*! 结束地图会话并保存地图。
   * @return 必须检查的保存结果；失败时记录 ROS 错误并原样返回
   */
  SaveResult saveMap();
  /*! 输出前端帧数、观测次数及已启用的阶段耗时统计。 */
  void printTimeRecord();
  /*! 返回数值前端的可修改引用。 */
  LioFrontend& frontend() { return *frontend_; }
  /*! 返回数值前端的只读引用。 */
  const LioFrontend& frontend() const { return *frontend_; }
  /*! 返回绑定的 ROS 适配器指针。 */
  const ROSWrapper::Ptr& adapter() const { return adapter_; }
  /*! 当前是否有点云残差或指标订阅者需要完整诊断数据。 */
  bool diagnosticsWanted() const { return diagnostics_->wanted(); }
  /*! 有订阅者时发布点级残差与指标，DALIO 模式下周期输出摘要日志。 */
  void publishObservationDiagnostics();
  /*! 自适应采样模式下按传感器时间限频输出采样器控制统计。 */
  void reportDownsample();

 private:
  // ==================== 核心 API ====================
  /*! 将最新位姿、局部地图（按订阅触发）、扫描和可选密集点云编码发布。 */
  void publishOutput();

 private:
  // ==================== 核心成员 ====================
  // ROS 2 适配器：提供配置、同步测量、消息发布和 TF
  ROSWrapper::Ptr adapter_;

  // 不依赖 ROS 的数值前端，拥有滤波器、地图和当前帧数据
  std::shared_ptr<LioFrontend> frontend_;

  // 观测残差、指标与迭代计数诊断的 ROS 发布器
  std::shared_ptr<ObservationPublisher> diagnostics_;

  // 点云地图磁盘记录器（负责分片与 PCD 保存，并非 OctVox 内存地图）
  MapRecorder recorder_;

  // 最近一次发布局部地图的传感器时间，用于约 1 Hz 限频
  double last_local_map_stamp_ = -1.0;
  // 最近一次输出自适应采样日志的传感器时间，用于 5 秒限频
  double last_adaptive_log_time_ = -1.0;
  // world 点云发布步进计数器，-1 起算以保证首帧即发布
  int output_count_ = -1;
};
}  // namespace LI2Sup
