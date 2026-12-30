#pragma once
#include <cstddef>

#include "common/ds.h"

namespace weg_lio {
// Owned by the sensor callback group. No internal worker threads or ROS clocks.
/**
 * @brief 基于原始传感器时间的 LiDAR/IMU 缓冲与扫描出队器。
 *
 * @par 核心 API / 数据
 * - pushImu()：校验时间和数值，返回接收、回退或无效状态。
 * - pushLidar()：接收有效扫描及其起止时间。
 * - tryPop()：等待 IMU 时间覆盖扫描末端，再取出不晚于末端的样本。
 * - reset()/imuCount()/lidarCount()：清空缓存与读取队列规模。
 *
 * @par 职责与约定
 * 由传感器回调组串行使用，内部无工作线程或锁；时间单位为秒。
 * IMU 时间回退时清空旧 IMU 队列并保留新样本，滤波会话策略由上层处理。
 * 成功出队包含可用的帧末端样本，后续样本保留给下一扫描；ROS 时钟不参与覆盖判断。
 *
 * @par 使用示例
 * @code{.cpp}
 * weg_lio::MeasurementSynchronizer sync;
 * if (sync.pushLidar(scan)) {
 *   const auto status = sync.pushImu(imu);
 *   if (sync.tryPop(group)) { } // 处理 group
 * }
 * @endcode
 */
class MeasurementSynchronizer {
 public:
  // IMU 入队结果：正常接收、时间回退或无效样本。
  enum class InputStatus { Accepted, TimeRollback, Invalid };
  // ==================== 核心 API ====================
  /*! 校验并追加一个 IMU 样本。
   * @param sample 原始 IMU 样本，时间须有限且非负，加速度和角速度须有限
   * @return Accepted 表示接收；TimeRollback 表示时间回退，已清空旧 IMU 队列并接收新样本；
   *         Invalid 表示样本无效且未入队
   */
  [[nodiscard]] InputStatus pushImu(IMUData sample);
  /*! 校验并追加一帧 LiDAR 扫描。
   * @param scan 拥有点云的扫描，起止时间须有限、非负且 end_time >= start_time
   * @return 扫描是否成功入队
   */
  [[nodiscard]] bool pushLidar(LidarData scan);
  /*! 尝试取出队首扫描和覆盖其结束时刻的 IMU 样本。
   * @param measurements 输出同步测量组；仅当 IMU 已覆盖扫描末端时填充
   * @return 是否成功出队一组测量；扫描时间回退时丢弃该扫描并返回 false
   * @note 取出所有 secs <= scan.end_time 的 IMU，晚于扫描末端的样本留给下一扫描。
   */
  [[nodiscard]] bool tryPop(MeasureGroup& measurements);
  /*! 清空 IMU/扫描队列并重置两侧时间戳，开始新的同步会话。 */
  void reset();
  /*! 返回当前缓冲的 IMU 样本数。 */
  std::size_t imuCount() const { return imu_.size(); }
  /*! 返回当前缓冲的 LiDAR 扫描数。 */
  std::size_t lidarCount() const { return lidar_.size(); }

 private:
  // ==================== 核心成员 ====================
  // 尚未被扫描消费的 IMU 样本，按传感器时间递增排列
  std::deque<IMUData> imu_;
  // 等待 IMU 覆盖其结束时刻的 LiDAR 扫描队列
  std::deque<LidarData> lidar_;
  // 最近接收的 IMU 时间，用于检测时间回退
  double last_imu_time_ = -1.0;
  // 最近成功出队的扫描结束时间，用于丢弃回退扫描
  double last_lidar_time_ = -1.0;
};
}  // namespace weg_lio
