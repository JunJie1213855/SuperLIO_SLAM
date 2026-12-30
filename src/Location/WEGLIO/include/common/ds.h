
#ifndef weg_lio_DS_COMMON_H
#define weg_lio_DS_COMMON_H

#include <array>
#include <deque>
#include <optional>
#include <queue>
#include <string>
#include <string_view>

#include "basic/Manifold.h"
#include "basic/alias.h"

namespace weg_lio {

enum LID_TYPE {
  LIVOX = 1,
  HESAI16 = 2,
  VELO16 = 3,
  VELO32 = 4,
  VEL_NCLT = 5,
  LS16 = 6,
  OUSTER = 7,
  RS_AIRY = 8,
  UNITREE = 9
};

inline constexpr std::array<std::string_view, 10> LID_TYPE_NAMES = {
    "INVALID",  "LIVOX", "HESAI16", "VELO16",  "VELO32",
    "VEL_NCLT", "LS16",  "OUSTER",  "RS_AIRY", "UNITREE"};

/**
 * @brief 带传感器时间的 IMU 名义状态值，保存姿态、位置、速度和零偏。
 *
 * @par 核心 API / 数据
 * R/p/v/bg/ba 分别为姿态、参考系位置/速度及 IMU 系零偏；GetSE3() 返回位姿。
 * timestamp 为秒制传感器时间，重力和协方差通过 ESKF 单独读取。
 *
 * @par 职责与约定
 * 按值拥有 Eigen 数据；SetX() 设置这些分量，完整预测锚定使用 InitializePrediction()。
 * 坐标系接管应使用 ChangeReferenceFrame()，以保持重力和交叉协方差一致。
 *
 * @par 使用示例
 * @code{.cpp}
 * const auto state = filter.GetSysState();
 * const auto pose = state.GetSE3();
 * @endcode
 */
struct SysState {
  SysState() = default;

  explicit SysState(double time, const BASIC::SO3& R = BASIC::SO3(),
                    const BASIC::V3& t = BASIC::V3::Zero(), const BASIC::V3& v = BASIC::V3::Zero(),
                    const BASIC::V3& bg = BASIC::V3::Zero(),
                    const BASIC::V3& ba = BASIC::V3::Zero())
      : timestamp(time), R(R), p(t), v(v), bg(bg), ba(ba) {}

  SysState(double time, const BASIC::SE3& pose, const BASIC::V3& vel = BASIC::V3::Zero())
      : timestamp(time), R(pose.R()), p(pose.t()), v(vel) {}

  BASIC::SE3 GetSE3() const { return BASIC::SE3(R, p); }

  friend std::ostream& operator<<(std::ostream& os, const SysState& s) {
    os << "p: " << s.p.transpose() << ", v: " << s.v.transpose()
       << ", q: " << s.R.coeffs().transpose() << ", bg: " << s.bg.transpose()
       << ", ba: " << s.ba.transpose();
    return os;
  }

  double timestamp = 0;
  BASIC::SO3 R;
  BASIC::V3 p = BASIC::V3::Zero();
  BASIC::V3 v = BASIC::V3::Zero();
  BASIC::V3 bg = BASIC::V3::Zero();
  BASIC::V3 ba = BASIC::V3::Zero();
};

/**
 * @brief 扫描输出所需的带时间位姿与参考系速度。
 *
 * @par 核心 API / 数据
 * timestamp/R/p/v 是传感器时间、IMU 姿态、位置及速度；GetSE3() 生成位姿。
 *
 * @par 职责与约定
 * 由 GetNavState() 按值返回，消息编码由 ROSWrapper 完成。
 * 参考系随前端阶段确定，机器人位姿另按配置外参转换。
 *
 * @par 使用示例
 * @code{.cpp}
 * const weg_lio::NavState state = filter.GetNavState();
 * const auto pose = state.GetSE3();
 * @endcode
 */
struct NavState {
  NavState() = default;
  explicit NavState(double time, const BASIC::SO3& R = BASIC::SO3(),
                    const BASIC::V3& t = BASIC::V3::Zero(), const BASIC::V3& v = BASIC::V3::Zero())
      : timestamp(time), R(R), p(t), v(v) {}

  BASIC::SE3 GetSE3() const { return BASIC::SE3(R, p); }
  double timestamp = 0;
  BASIC::SO3 R = BASIC::Eye3;
  BASIC::V3 p = BASIC::V3::Zero();
  BASIC::V3 v = BASIC::V3::Zero();
};

/**
 * @brief 传播插值或高频预测使用的带运动量状态。
 *
 * @par 核心 API / 数据
 * time/R/p/v 为时刻和运动状态，w/a 为该输出路径约定的角速度与加速度。
 * GetDynamicState() 的 w 在机体系、a 在参考系，供扫描去畸变插值。
 *
 * @par 职责与约定
 * 高频 Predict() 的 IMU 输出 a 为扣偏置的机体系比力。
 * 机器人高频输出当前仅保证 time/R/p，其余运动分量由调用方按来源解释。
 *
 * @par 使用示例
 * @code{.cpp}
 * const auto propagated = filter.GetDynamicState();
 * const double stamp = propagated.time;
 * @endcode
 */
struct DynamicState {
  DynamicState() = default;
  explicit DynamicState(double __time, const BASIC::M3& __R, const BASIC::V3& __p,
                        const BASIC::V3& __v, const BASIC::V3& __w, const BASIC::V3& __a)
      : time(__time), R(__R), p(__p), v(__v), w(__w), a(__a) {}

  double time = 0;
  BASIC::M3 R = BASIC::M3::Identity();
  BASIC::V3 p = BASIC::V3::Zero();
  BASIC::V3 v = BASIC::V3::Zero();
  BASIC::V3 w = BASIC::V3::Zero();
  BASIC::V3 a = BASIC::V3::Zero();
};

/**
 * @brief 只包含传感器时间、姿态和位置的轻量位姿值。
 *
 * @par 核心 API / 数据
 * timestamp/R/p 存储位姿；GetSE3() 返回统一变换类型。
 *
 * @par 职责与约定
 * 参考系由提供此位姿的前端决定；需要速度和零偏时使用更完整的状态类型。
 *
 * @par 使用示例
 * @code{.cpp}
 * const weg_lio::Pose_t pose = filter.GetPoseT();
 * @endcode
 */
struct Pose_t {
  Pose_t() = default;
  explicit Pose_t(double time, const BASIC::SO3& R = BASIC::SO3(),
                  const BASIC::V3& t = BASIC::V3::Zero())
      : timestamp(time), R(R), p(t) {}

  BASIC::SE3 GetSE3() const { return BASIC::SE3(R, p); }
  double timestamp = 0;
  BASIC::SO3 R = BASIC::Eye3;
  BASIC::V3 p = BASIC::V3::Zero();
};

/**
 * @brief 与 ROS 消息解耦的原始 IMU 样本。
 *
 * @par 核心 API / 数据
 * secs/acc/gyr 保存秒制时间、原始加速度和角速度。
 * orientation 为可选的 IMU 到 Z 向上参考系姿态，供姿态输入初始化使用。
 *
 * @par 职责与约定
 * ROS 读取器校验时间、数值和可选四元数；原始加速度尺度由初始化处理。
 * 样本按时间排列，机体系零偏由 ESKF 扣除。
 *
 * @par 使用示例
 * @code{.cpp}
 * weg_lio::IMUData sample;
 * sample.secs = stamp;
 * sample.acc = measured_acc;
 * sample.gyr = measured_gyro;
 * @endcode
 */
struct IMUData {
  double secs = 0.0;
  BASIC::V3 acc = BASIC::V3::Zero();
  BASIC::V3 gyr = BASIC::V3::Zero();
  std::optional<Eigen::Quaternionf> orientation;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

/**
 * @brief 统一 LiDAR 原始点云及其扫描起止时间。
 *
 * @par 核心 API / 数据
 * pc 保存 LiDAR 系 PointXTZIT 点；offset_time 为相对 start_time 的秒数。
 * start_time/end_time 使用原始传感器时间。
 *
 * @par 职责与约定
 * pc 应有效，end_time 应覆盖有效点的采样时间；传感器专用时间解释在 ROS 读取器完成。
 * 去畸变后点进入 FrameData 的帧末 IMU 系，二者坐标约定不同。
 *
 * @par 使用示例
 * @code{.cpp}
 * const double point_time = scan.start_time + scan.pc->front().offset_time;
 * @endcode
 */
struct LidarData {
  double start_time = 0.0;
  double end_time = 0.0;
  pcl::PointCloud<weg_lio::PointXTZIT>::Ptr pc{nullptr};
};

/**
 * @brief 一次扫描处理所需的 LiDAR 与按时间排列的 IMU 测量组。
 *
 * @par 核心 API / 数据
 * lidar 为原始扫描，imu 为同步器取出的不晚于该扫描结束时刻的样本。
 *
 * @par 职责与约定
 * 由 MeasurementSynchronizer 出队，前端通过移动接收本组数据。
 * 同一组数据选择完整 processFrame() 或分阶段处理入口，避免重复推进状态。
 *
 * @par 使用示例
 * @code{.cpp}
 * weg_lio::MeasureGroup group;
 * if (sync.tryPop(group)) {
 *   const bool tracked = frontend.processFrame(std::move(group), false);
 * }
 * @endcode
 */
struct MeasureGroup {
  LidarData lidar;
  std::deque<IMUData> imu;
};

}  // namespace weg_lio

#endif
