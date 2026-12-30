#pragma once

#include <cstdint>
#include <deque>
#include <optional>

#include "OctVoxMap/tsl/robin_hood.h"
#include "basic/Manifold.h"

namespace weg_lio {
// 按 GenZ-LIO Algorithm 1 实现扫描采样；地图根体素大小不由本控制器修改。
/**
 * @brief 自适应采样的统计窗口、软点数目标和 PD 参数。
 *
 * @par 核心 API / 数据
 * window_size 定义历史窗口；min_points/max_points 为目标范围。
 * min_leaf_size_m/max_leaf_size_m 是硬尺度边界；其他字段描述设定点和增益范围。
 *
 * @par 职责与约定
 * 构造 AdaptiveVoxelFilter 时校验，参数在该控制器会话中保持稳定。
 * 米制尺度与传感器量程保持一致，点数目标不保证每帧都严格落入区间。
 *
 * @par 使用示例
 * @code{.cpp}
 * weg_lio::AdaptiveVoxelConfig config;
 * config.min_points = 1000;
 * config.max_points = 4000;
 * @endcode
 */
struct AdaptiveVoxelConfig {
  int window_size = 5;
  int min_points = 1000, max_points = 4000;
  double scale_threshold_m = 30.0;
  int setpoint_exponent = 2;
  double error_sensitivity = 0.1, error_rate_sensitivity = 0.2;
  double p_gain_min = 5e-6, p_gain_max = 5e-5;
  double d_gain_min = 5e-8, d_gain_max = 5e-7;
  double min_leaf_size_m = 0.02, max_leaf_size_m = 1.0;
};

/**
 * @brief 一次自适应采样的计数、控制量和时间诊断快照。
 *
 * @par 核心 API / 数据
 * input/probe/estimation/mapping 记录点数；leaf/previous_leaf 是米制尺度。
 * target/error/p_gain/d_gain 描述控制更新；filter_ms 为本次采样耗时。
 * updated/clamped/time_reset/invalid_time 指明控制与时间状态。
 *
 * @par 职责与约定
 * 按值附在输出中，既可记录，也可交给 ROS 发布层；诊断读取不修改控制器。
 *
 * @par 使用示例
 * @code{.cpp}
 * const auto& stats = output.stats;
 * const double voxel_m = stats.leaf;
 * @endcode
 */
struct AdaptiveVoxelStats {
  std::size_t input = 0, probe = 0, estimation = 0, mapping = 0, skipped = 0;
  double dt = 0.1, median = 0, scale = 0, target = 0, error = 0;
  double p_gain = 0, d_gain = 0, previous_leaf = 0, leaf = 0, filter_ms = 0;
  bool updated = false, clamped = false, time_reset = false, invalid_time = false;
};

/**
 * @brief 拥有估计和入图点云的自适应采样返回值。
 *
 * @par 核心 API / 数据
 * estimation 使用 d；mapping 使用 d/2；stats 保存本次调用的统计快照。
 *
 * @par 职责与约定
 * 坐标均保持帧末 IMU 系；前端可移动这些智能指针至 FrameData。
 *
 * @par 使用示例
 * @code{.cpp}
 * auto output = sampler.process(cloud, stamp, imu_from_lidar);
 * frame.estimation = std::move(output.estimation);
 * frame.mapping = std::move(output.mapping);
 * @endcode
 */
struct AdaptiveVoxelOutput {
  BASIC::CloudPtr estimation;
  BASIC::CloudPtr mapping;
  AdaptiveVoxelStats stats;
};

/**
 * @brief 用量程统计和 PD 调节扫描体素尺度的自适应采样器。
 *
 * @par 核心 API / 数据
 * - process()：接收帧末 IMU 系去畸变点云，输出估计 d 和入图 d/2 两套采样。
 * - reset()：恢复初始尺度，清除时间锚点、统计窗口和控制误差。
 * - AdaptiveVoxelOutput::stats：提供软点数目标、尺度变化与实际采样数量。
 *
 * @par 职责与约定
 * 按 imu_from_lidar 在 LiDAR 局部系分箱和统计量程，输出坐标仍为帧末 IMU 系。
 * 点数目标为软约束，地图根体素分辨率由 LocalMapConfig 独立控制。
 * 对象保存跨帧历史，单线程顺序调用；无效或回退时间会重置相应控制历史。
 *
 * @par 使用示例
 * @code{.cpp}
 * weg_lio::AdaptiveVoxelFilter sampler({}, .25);
 * auto result = sampler.process(deskewed, scan_end, imu_from_lidar);
 * const auto mapping = result.mapping;
 * @endcode
 */
class AdaptiveVoxelFilter {
 public:
  // ==================== 核心 API ====================
  /*! 校验自适应参数并建立初始尺度。
   * @param config 统计窗口、点数目标、PD 增益和尺度边界
   * @param initial_leaf 初始米制体素边长，会被限制在配置边界内
   * @throws std::invalid_argument 配置或初始尺度无效时抛出
   */
  explicit AdaptiveVoxelFilter(const AdaptiveVoxelConfig& config = {}, double initial_leaf = 0.5);
  /*! 对一帧去畸变点云执行尺度估计和双尺度体素采样。
   * @param deskewed_imu 帧末 IMU 系去畸变扫描
   * @param scan_end_time 本扫描结束的传感器时间，秒；非有限或回退时间会重置控制历史
   * @param imu_from_lidar IMU 到 LiDAR 的外参，用于在 LiDAR 局部系统计量程
   * @return 尺度 d 的估计点云、尺度 d/2 的入图点云及本次统计量
   */
  AdaptiveVoxelOutput process(const BASIC::CloudPtr& deskewed_imu, double scan_end_time,
                              const BASIC::SE3& imu_from_lidar);
  /*! 恢复初始尺度并清空时间锚点、中位数窗口和控制误差，保留配置。 */
  void reset();

 private:
  // 三个完整的有符号索引共同定义体素身份，避免小体素/负坐标下位打包发生碰撞。
  /**
   * @brief 自适应体素的完整有符号三维索引。
   *
   * @par 核心 API / 数据
   * x/y/z 使用 int64_t；operator== 比较完整体素身份。
   *
   * @par 职责与约定
   * 内部哈希键支持负坐标和小尺度，哈希碰撞通过完整坐标比较区分。
   *
   * @par 使用示例
   * @code{.cpp}
   * const Key key{ix, iy, iz};
   * @endcode
   */
  struct Key {
    int64_t x, y, z;
    bool operator==(const Key& other) const { return x == other.x && y == other.y && z == other.z; }
  };
  /**
   * @brief 完整体素 Key 的内部组合哈希器。
   *
   * @par 核心 API / 数据
   * operator()(Key) 合并三个有符号坐标的哈希值。
   *
   * @par 职责与约定
   * 只提供查表分桶，真实键身份由 Key::operator== 决定。
   *
   * @par 使用示例
   * @code{.cpp}
   * const auto hash = Hash{}(Key{1, -2, 3});
   * @endcode
   */
  struct Hash {
    std::size_t operator()(const Key& key) const;
  };
  /**
   * @brief 单个自适应体素的质心与强度累计状态。
   *
   * @par 核心 API / 数据
   * sum/intensity/count 累计坐标、强度和点数，voxelize() 统一计算平均值。
   *
   * @par 职责与约定
   * 私有工作数据，由单次 voxelize() 建立，下一次分箱前清空所属网格。
   *
   * @par 使用示例
   * @code{.cpp}
   * Accumulator cell;
   * cell.sum += point.cast<double>();
   * ++cell.count;
   * @endcode
   */
  struct Accumulator {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    double intensity = 0;
    std::size_t count = 0;
  };
  // ==================== 核心 API ====================
  /*! 按给定体素边长将输入点分箱为均值点云。
   * @param input 待采样点云（IMU 系）
   * @param leaf 体素边长，米
   * @param lidar_from_imu_rotation IMU→LiDAR 旋转，用于分箱坐标变换
   * @param imu_from_lidar_translation LiDAR→IMU 平移，用于分箱坐标变换
   * @param output 输出的体素均值点云（仍为 IMU 系）
   * @return 因坐标非有限或索引溢出而跳过的点数
   */
  std::size_t voxelize(const BASIC::PointCloudType& input, double leaf,
                       const Eigen::Matrix3d& lidar_from_imu_rotation,
                       const Eigen::Vector3d& imu_from_lidar_translation,
                       BASIC::PointCloudType& output);

 private:
  // ==================== 核心成员 ====================
  // 构造时校验并保持稳定的自适应控制参数
  AdaptiveVoxelConfig config_;
  // 配置的初始体素尺度和当前体素尺度，当前值由 PD 控制器逐帧调整
  double initial_leaf_, leaf_;
  // 上一次采样的点数误差，用于 PD 微分项
  double previous_error_ = 0;
  // 上一次有效扫描时间，用于计算 dt 和检测时间回退
  std::optional<double> previous_stamp_;
  // 最近 window_size 帧的量程中位数窗口及其累加和
  std::deque<double> median_window_;
  double median_sum_ = 0;
  // 按完整三维索引聚合的体素累加器，每轮 voxelize() 前清空
  robin_hood::unordered_flat_map<Key, Accumulator, Hash> grid_;
  // 初始尺度 d 下的探测点云，仅用于点数、量程统计
  BASIC::PointCloudType probe_;
  // 量程统计临时缓冲区，保存探测点到 LiDAR 原点的距离平方
  std::vector<double> squared_ranges_;
};
}  // namespace weg_lio
