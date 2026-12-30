#pragma once
#include <cstdint>

#include "OctVoxMap/VoxelGridFilter.h"
#include "lio/LioConfig.h"
#include "lio/PlaneObservationModel.h"

namespace weg_lio {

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
 * weg_lio::LioFrontend frontend(weg_lio::LioConfig{});
 * if (frontend.processFrame(std::move(measurements), false)) {
 *   const auto pose = frontend.filter().GetSE3();
 * }
 * @endcode
 */
class LioFrontend {
 public:
  // 前端生命周期：等待 IMU 初始化、播种局部地图、正常跟踪。
  enum class Stage { InitializingImu, SeedingMap, Tracking };
  // ==================== 核心 API ====================
  /*! 以完整启动配置构造数值前端。
   * @param config 启动配置，校验后由实例只读持有
   * @throws std::invalid_argument 配置参数无效时抛出
   */
  explicit LioFrontend(LioConfig config);
  /*! 重建滤波器、局部地图、帧和采样工作区，清空初始化统计与计时。 */
  void reset();
  /*! 接收一组已同步测量作为当前帧，更新帧时间和帧序号，不执行数值处理。 */
  void acceptMeasurements(MeasureGroup measurements);
  /*! 处理一组同步测量，是正常建图流程的总入口。
   * @param measurements 已同步的 LiDAR/IMU 数据
   * @param capture_diagnostics 是否采集点级残差诊断样本
   * @return 仅当已进入跟踪阶段并完成传播、采样、观测、入图时返回 true；
   *         初始化和地图播种阶段返回 false
   * @note 内部依次调用 propagateAndDeskew()、downsample()、observe()、updateMap()。
   */
  [[nodiscard("Only tracked frames should be published")]] bool processFrame(
      MeasureGroup measurements, bool capture_diagnostics);
  /*! 用本帧 IMU 传播 ESKF，保存每个采样时刻的状态，并把点云去畸变到帧末 IMU 系。 */
  void propagateAndDeskew();
  /*! 对去畸变扫描降采样。
   * @note 固定体素模式下 estimation 与 mapping 共享点云；自适应模式下分别生成
   *       尺度 d 的估计点云和尺度 d/2 的入图点云。
   */
  void downsample();
  /*! 用当前帧末位姿查询地图并执行点到面 ESKF 观测更新。
   * @param capture_diagnostics 是否保存最后线性化的点级样本
   * @note 更新前位姿保存在 observationPrior()；更新失败由观测模型抛出异常。
   */
  void observe(bool capture_diagnostics);
  /*! 用观测更新后的当前位姿把 mapping 点云转入参考系并插入局部地图。 */
  void updateMap();
  /*! 限制固定采样估计点云的点数，超限时等间隔抽稀并保持 mapping 与 estimation 共享。
   * @param maximum 估计点云的最大点数，必须大于 0
   * @throws std::invalid_argument maximum 为 0 时抛出
   * @note 自适应采样模式不使用此上限。
   */
  void limitEstimationPoints(std::size_t maximum);

  /*! 重定位后的参考帧转换
   * @param transform 旧参考系到新参考系的刚体变换 T_new_old，例如 T_W_S
   * @param position_variance 配准引入的位置不确定度，单位 m²
   * @param rotation_variance 配准引入的旋转不确定度，单位 rad²
   * @note 同步变换 ESKF 状态、协方差、高频外推缓存和播种初始位姿，并清空本帧传播/入图缓存。
   */
  void changeReferenceFrame(const BASIC::SE3& transform, double position_variance,
                            double rotation_variance);
  /*! 切换后续观测与入图使用的局部地图，重定位成功时传入参考地图。
   * @param map 非空地图指针，实例与其共享所有权
   * @throws std::invalid_argument map 为空时抛出
   */
  void setMap(LocalVoxelMap::Ptr map);
  /*! 使用 IMU 样本驱动 ESKF 的高频外推分支，生成 IMU 位姿和机器人位姿。
   * @param sample 当前 IMU 样本
   * @param imu 输出 IMU 系高频运动状态
   * @param robot 输出机器人系高频位姿
   * @return 是否完成本次外推
   */
  bool predictImu(const IMUData& sample, DynamicState& imu, DynamicState& robot);

  // ==================== 状态访问 API ====================
  /*! 返回实例持有的只读启动配置。 */
  const LioConfig& config() const { return config_; }
  /*! 返回当前帧的同步测量，借用视图在下次 acceptMeasurements() 前有效。 */
  const MeasureGroup& measurements() const { return measurements_; }
  /*! 返回当前帧点云集合的可修改视图。 */
  FrameData& frame() { return frame_; }
  /*! 返回当前帧点云集合的只读视图。 */
  const FrameData& frame() const { return frame_; }
  /*! 返回滤波器的可修改引用。 */
  ESKF& filter() { return filter_; }
  /*! 返回滤波器的只读引用。 */
  const ESKF& filter() const { return filter_; }
  /*! 返回当前用于观测与入图的地图，可能是局部地图或接管后的参考地图。 */
  const LocalVoxelMap::Ptr& map() const { return map_; }
  /*! 返回观测模型的可修改引用。 */
  PlaneObservationModel& observations() { return observations_; }
  /*! 返回观测模型的只读引用。 */
  const PlaneObservationModel& observations() const { return observations_; }
  /*! 返回最近一次自适应采样的统计快照。 */
  const AdaptiveVoxelStats& adaptiveStats() const { return adaptive_stats_; }
  /*! 返回当前帧观测更新前的位姿，供残差和位姿修正量诊断使用。 */
  const BASIC::SE3& observationPrior() const { return observation_prior_; }
  /*! 返回最近一次入图使用的参考系点云工作区。 */
  const BASIC::VV3& worldPoints() const { return world_points_; }
  /*! 返回前端的阶段计时器。 */
  Timer& timer() { return timer_; }
  /*! 返回当前生命周期阶段。 */
  Stage stage() const { return stage_; }
  /*! 返回已接收的同步测量组数量，包含初始化和地图播种帧。 */
  std::uint64_t frameIndex() const { return frame_index_; }

 private:
  // ==================== 核心 API ====================
  /*! 累积静止 IMU 样本并初始化姿态、零偏和时间锚点。
   * @return 样本数达到 50 且完成重力对齐时返回 true
   */
  [[nodiscard]] bool initializeStationary();
  /*! 用初始位姿和 LiDAR→IMU 外参把当前扫描插入局部地图。
   * @return 连续完成四帧地图播种后返回 true，否则返回 false
   */
  [[nodiscard]] bool seedMap();

 private:
  // ==================== 核心成员 ====================
  // 实例持有的已校验启动配置（只读）
  const LioConfig config_;

  // 误差状态卡尔曼滤波器
  ESKF filter_;

  // 当前跟踪地图：初始为局部地图，重定位接管后为参考地图
  LocalVoxelMap::Ptr map_; //  LocalVoxelMap 是 OctVoxMap 的别名

  // 点到面观测模型，持有本帧观测工作区
  PlaneObservationModel observations_;

  // 单帧数据
  FrameData frame_;

  // 当前帧同步后的 LiDAR/IMU 测量
  MeasureGroup measurements_;

  // 当前扫描内按 IMU 时刻排列的传播状态，用于逐点去畸变插值
  std::vector<DynamicState> propagation_states_;
  // 参考系点云临时工作区，供地图种子和入图插入复用
  BASIC::VV3 world_points_;
  // 初始重力对齐位姿，也是地图播种的基准位姿
  BASIC::SE3 initial_pose_;
  // 观测更新前的位姿，用于诊断本次更新带来的修正量
  BASIC::SE3 observation_prior_;
  // 固定尺度体素降采样器
  VoxelGridClosest<BASIC::PointType> voxel_filter_;
  // 自适应降采样器；仅自适应模式构造，否则为空
  std::unique_ptr<AdaptiveVoxelFilter> adaptive_filter_;
  // 最近一次自适应降采样的统计量
  AdaptiveVoxelStats adaptive_stats_;
  // 当前生命周期阶段
  Stage stage_ = Stage::InitializingImu;
  // 已接收的同步测量组数量（含初始化和地图播种帧）
  std::uint64_t frame_index_ = 0;
  // 已用于地图播种的帧数，第四帧后完成播种
  std::size_t seed_frames_ = 0;
  // 静止初始化累计的 IMU 样本数
  int initialization_samples_ = 0;
  // 静止初始化阶段 IMU 陀螺仪的滑动均值
  BASIC::V3 initialization_gyro_ = BASIC::V3::Zero();
  // 静止初始化阶段 IMU 加速度的滑动均值
  BASIC::V3 initialization_accel_ = BASIC::V3::Zero();
  // 前端各阶段耗时计时器
  Timer timer_;
};
}  // namespace weg_lio
