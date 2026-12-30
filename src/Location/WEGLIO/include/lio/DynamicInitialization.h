#pragma once
#include <Eigen/Geometry>
#include <deque>
#include <string>

#include "common/ds.h"

namespace weg_lio {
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
 * weg_lio::DynamicInitializationFrame frame{stamp, local_from_body};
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
 * weg_lio::DynamicInitialization initializer;
 * auto result = initializer.add(group, imu_from_lidar, 9.81, accel_bias_prior);
 * if (result.ready) { } // 用结果初始化 ESKF 和时间锚点
 * @endcode
 */
class DynamicInitialization {
 public:
  // ==================== 核心成员 ====================
  // 联合对齐所需的最短扫描时间跨度，单位秒（默认 3.0）
  double min_duration = 3.0;
  // 联合对齐所需的最少扫描帧数（默认 12）
  int min_frames = 12;
  // 扫描降采样及短时 GICP 使用的体素边长，单位米
  double voxel = 0.5;

  // ==================== 核心 API ====================
  /*! 追加一组同步测量，执行短时扫描配准并在窗口充分时求解 IMU/点云联合初始化。
   * @param measures 本帧同步 LiDAR/IMU 数据
   * @param body_from_sensor 传感器系到机体系的变换 T_B_L（即 T_I_L），用于把扫描点变到 IMU 系
   * @param gravity 当地重力模长，单位 m/s²
   * @param accel_bias_prior 加速度计零偏先验均值，约束不可观方向
   * @return 当前验收结果；ready=false 时调用方应继续收集窗口
   * @note 配准失败会清空已累积的运动窗口并重新收集。
   */
  DynamicInitializationResult add(const MeasureGroup& measures,
                                  const Eigen::Isometry3d& body_from_sensor, double gravity,
                                  const Eigen::Vector3d& accel_bias_prior);
  /*! 返回最新一帧机体系降采样扫描，用于初始化完成后的首帧建图。 */
  BASIC::CloudPtr bodyCloud() const { return previous_; }
  /*! 返回当前运动窗口内的扫描帧数。 */
  std::size_t frames() const { return frames_.size(); }

 private:
  // ==================== 核心成员 ====================
  // 机体系短时里程计窗口：时间戳与相对局部系的位姿
  std::deque<DynamicInitializationFrame> frames_;
  // 与本窗口扫描时钟对齐的连续 IMU 样本
  std::deque<IMUData> imu_;
  // 最近一帧机体系降采样扫描，也是下次短时 GICP 的配准目标
  BASIC::CloudPtr previous_;
  // 上一对扫描的机体系线速度，用作下一次配准初值及扫描运动补偿
  Eigen::Vector3d last_velocity_ = Eigen::Vector3d::Zero();
};
}  // namespace weg_lio
