#pragma once
#include <cstdint>

#include "OctVoxMap/VoxelGridFilter.h"
#include "lio/LioConfig.h"
#include "lio/PlaneObservationModel.h"

namespace LI2Sup {

// All clouds are expressed in the IMU frame at scan end. Fixed downsampling
// deliberately shares estimation/mapping storage. Contents are valid until the next frame.
/**
 * @brief 当前扫描结束时刻的 IMU 系点云集合，区分去畸变、观测和入图用途。
 *
 * @par 核心 API / 数据
 * - stamp：扫描结束的传感器时间，单位秒。
 * - deskewed：完整去畸变扫描；estimation：观测计算使用的采样点。
 * - mapping：地图插入点，固定模式与 estimation 共享，自适应模式使用 d/2 尺度。
 *
 * @par 职责与约定
 * 容器持有点云智能指针，前端可在下一帧复用或替换其内容。
 * 对外读取时遵循本帧生命周期；后台任务通过深拷贝取得不可变快照。
 *
 * @par 使用示例
 * @code{.cpp}
 * const auto& frame = frontend.frame();
 * auto frozen = std::make_shared<BASIC::PointCloudType>(*frame.mapping);
 * @endcode
 */
struct FrameData {
  double stamp = 0.0;
  BASIC::CloudPtr deskewed = std::make_shared<BASIC::PointCloudType>();
  BASIC::CloudPtr estimation = std::make_shared<BASIC::PointCloudType>();
  BASIC::CloudPtr mapping = estimation;
};

/**
 * @brief 不依赖 ROS 的 LIO 数值前端，拥有滤波器、地图、帧数据、采样器和观测工作区。
 *
 * @par 核心 API / 数据
 * - processFrame()：执行静止初始化、四帧地图播种或正常跟踪，跟踪完成才返回 true。
 * - acceptMeasurements()/propagateAndDeskew()/downsample()/observe()/updateMap()：
 *   为重定位控制器提供分阶段调用入口。
 * - changeReferenceFrame()/setMap()：完成状态重表达和跟踪地图切换。
 * - reset()：重建数值状态，清空初始化、时间、采样历史和工作区。
 *
 * @par 职责与约定
 * 同一实例的修改操作由同一线程串行调用；正常帧先匹配旧地图，再插入当前帧。
 * 每帧选择 processFrame() 或分阶段调用，两种入口均通过 acceptMeasurements() 计数。
 * 输入点云须有效，IMU 按传感器时间排列；frame()/workspace() 为借用视图。
 * 跨线程冻结点云应复制内容，单独复制 shared_ptr 不能保证后续内容不变。
 *
 * @par 使用示例
 * @code{.cpp}
 * LI2Sup::LioFrontend frontend(LI2Sup::LioConfig{});
 * if (frontend.processFrame(std::move(measurements), false)) {
 *   const auto pose = frontend.filter().GetSE3();
 * }
 * @endcode
 */
class LioFrontend {
 public:
  enum class Stage { InitializingImu, SeedingMap, Tracking };
  explicit LioFrontend(LioConfig config);
  void reset();
  void acceptMeasurements(MeasureGroup measurements);
  [[nodiscard("Only tracked frames should be published")]] bool processFrame(
      MeasureGroup measurements, bool capture_diagnostics);
  void propagateAndDeskew();
  void downsample();
  void observe(bool capture_diagnostics);
  void updateMap();
  void limitEstimationPoints(std::size_t maximum);
  void changeReferenceFrame(const BASIC::SE3& transform, double position_variance,
                            double rotation_variance);
  void setMap(LocalVoxelMap::Ptr map);
  bool predictImu(const IMUData& sample, DynamicState& imu, DynamicState& robot);

  const LioConfig& config() const { return config_; }
  const MeasureGroup& measurements() const { return measurements_; }
  FrameData& frame() { return frame_; }
  const FrameData& frame() const { return frame_; }
  ESKF& filter() { return filter_; }
  const ESKF& filter() const { return filter_; }
  const LocalVoxelMap::Ptr& map() const { return map_; }
  PlaneObservationModel& observations() { return observations_; }
  const PlaneObservationModel& observations() const { return observations_; }
  const AdaptiveVoxelStats& adaptiveStats() const { return adaptive_stats_; }
  const BASIC::SE3& observationPrior() const { return observation_prior_; }
  const BASIC::VV3& worldPoints() const { return world_points_; }
  Timer& timer() { return timer_; }
  Stage stage() const { return stage_; }
  std::uint64_t frameIndex() const { return frame_index_; }

 private:
  [[nodiscard]] bool initializeStationary();
  [[nodiscard]] bool seedMap();
  const LioConfig config_;
  ESKF filter_;
  LocalVoxelMap::Ptr map_;
  PlaneObservationModel observations_;
  FrameData frame_;
  MeasureGroup measurements_;
  std::vector<DynamicState> propagation_states_;
  BASIC::VV3 world_points_;
  BASIC::SE3 initial_pose_, observation_prior_;
  VoxelGridClosest<BASIC::PointType> voxel_filter_;
  std::unique_ptr<AdaptiveVoxelFilter> adaptive_filter_;
  AdaptiveVoxelStats adaptive_stats_;
  Stage stage_ = Stage::InitializingImu;
  std::uint64_t frame_index_ = 0;
  std::size_t seed_frames_ = 0;
  int initialization_samples_ = 0;
  BASIC::V3 initialization_gyro_ = BASIC::V3::Zero();
  BASIC::V3 initialization_accel_ = BASIC::V3::Zero();
  Timer timer_;
};
}  // namespace LI2Sup
