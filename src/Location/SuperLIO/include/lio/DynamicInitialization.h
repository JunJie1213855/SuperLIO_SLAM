#pragma once
#include <Eigen/Geometry>
#include <deque>
#include <string>

#include "common/ds.h"

namespace LI2Sup {
// Metric LiDAR odometry defines a free local frame. IMU factors estimate the
// velocities, gravity and biases in that frame, with an explicit accel-bias prior.
/**
 * @brief 动态初始化的验收状态、估计量和拟合残差。
 *
 * @par 核心 API / 数据
 * ready/reason 描述验收结果；rotation/velocity 属于末帧局部状态。
 * gyro_bias/accel_bias 为 IMU 系零偏；*_rms 为相应联合拟合残差。
 *
 * @par 职责与约定
 * 按值返回，reason 拥有文本存储；ready=false 时调用方继续收集窗口。
 * 读取估计值前检查 ready，加速度零偏先验对不可充分观测的分量有影响。
 *
 * @par 使用示例
 * @code{.cpp}
 * if (result.ready) {
 *   const auto initial_velocity = result.velocity;
 * }
 * @endcode
 */
struct DynamicInitializationResult {
  bool ready = false;
  std::string reason;
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
  Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();
  double position_rms = 0, velocity_rms = 0, rotation_rms = 0;
};
/**
 * @brief 动态对齐测试和求解器使用的带时间局部运动观测。
 *
 * @par 核心 API / 数据
 * stamp 为秒制传感器时间，pose 为共同局部系中的机体系位姿。
 *
 * @par 职责与约定
 * 按时间排列后交给 alignDynamicInitialization()，与 IMU 序列共享时钟。
 *
 * @par 使用示例
 * @code{.cpp}
 * LI2Sup::DynamicInitializationFrame frame{stamp, local_from_body};
 * @endcode
 */
struct DynamicInitializationFrame {
  double stamp;
  Eigen::Isometry3d pose;
};
// Also exposed independently for deterministic inertial-alignment tests.
DynamicInitializationResult alignDynamicInitialization(
    const std::deque<DynamicInitializationFrame>& frames, const std::deque<IMUData>& imu,
    double gravity, const Eigen::Vector3d& accel_bias_prior);

/**
 * @brief 用短时扫描运动和原始 IMU 联合估计局部初始状态。
 *
 * @par 核心 API / 数据
 * - add()：累积扫描、执行短时配准，并在窗口充分时求初始化结果。
 * - bodyCloud()/frames()：读取最新机体系扫描与窗口帧数。
 * - min_duration/min_frames/voxel：在开始收集前设置初始化窗口和采样尺度。
 *
 * @par 职责与约定
 * 输入 body_from_sensor 为 T_I_L；IMU 和扫描使用同一传感器时间轴。
 * 结果属于自由局部系，重力方向、速度和零偏带有加速度零偏先验的影响。
 * ready 表示初始化验收通过，全局地点验收由重定位控制器完成。
 * 每个会话持有独立实例；跨会话通过重建对象清空历史。
 *
 * @par 使用示例
 * @code{.cpp}
 * LI2Sup::DynamicInitialization initializer;
 * auto result = initializer.add(group, imu_from_lidar, 9.81, accel_bias_prior);
 * if (result.ready) { } // 用结果初始化 ESKF 和时间锚点
 * @endcode
 */
class DynamicInitialization {
 public:
  double min_duration = 3.0;
  int min_frames = 12;
  double voxel = 0.5;
  DynamicInitializationResult add(const MeasureGroup& measures,
                                  const Eigen::Isometry3d& body_from_sensor, double gravity,
                                  const Eigen::Vector3d& accel_bias_prior);
  BASIC::CloudPtr bodyCloud() const { return previous_; }
  std::size_t frames() const { return frames_.size(); }

 private:
  std::deque<DynamicInitializationFrame> frames_;
  std::deque<IMUData> imu_;
  BASIC::CloudPtr previous_;
  Eigen::Vector3d last_velocity_ = Eigen::Vector3d::Zero();
};
}  // namespace LI2Sup
