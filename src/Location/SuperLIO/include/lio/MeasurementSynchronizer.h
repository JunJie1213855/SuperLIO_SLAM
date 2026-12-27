#pragma once
#include <cstddef>

#include "common/ds.h"

namespace LI2Sup {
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
 * LI2Sup::MeasurementSynchronizer sync;
 * if (sync.pushLidar(scan)) {
 *   const auto status = sync.pushImu(imu);
 *   if (sync.tryPop(group)) { } // 处理 group
 * }
 * @endcode
 */
class MeasurementSynchronizer {
 public:
  enum class InputStatus { Accepted, TimeRollback, Invalid };
  [[nodiscard]] InputStatus pushImu(IMUData sample);
  [[nodiscard]] bool pushLidar(LidarData scan);
  [[nodiscard]] bool tryPop(MeasureGroup& measurements);
  void reset();
  std::size_t imuCount() const { return imu_.size(); }
  std::size_t lidarCount() const { return lidar_.size(); }

 private:
  std::deque<IMUData> imu_;
  std::deque<LidarData> lidar_;
  double last_imu_time_ = -1.0;
  double last_lidar_time_ = -1.0;
};
}  // namespace LI2Sup
