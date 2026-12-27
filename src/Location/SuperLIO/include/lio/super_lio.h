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
  explicit SuperLIO(ROSWrapper::Ptr adapter);
  void process();
  SaveResult saveMap();
  void printTimeRecord();
  LioFrontend& frontend() { return *frontend_; }
  const LioFrontend& frontend() const { return *frontend_; }
  const ROSWrapper::Ptr& adapter() const { return adapter_; }
  bool diagnosticsWanted() const { return diagnostics_->wanted(); }
  void publishObservationDiagnostics();
  void reportDownsample();

 private:
  void publishOutput();
  ROSWrapper::Ptr adapter_;
  std::shared_ptr<LioFrontend> frontend_;
  std::shared_ptr<ObservationPublisher> diagnostics_;
  MapRecorder recorder_;
  double last_local_map_stamp_ = -1.0;
  double last_adaptive_log_time_ = -1.0;
  int output_count_ = -1;
};
}  // namespace LI2Sup
