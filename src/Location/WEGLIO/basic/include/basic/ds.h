#ifndef DATA_STRUCTURE_H_H_
#define DATA_STRUCTURE_H_H_

#include "Manifold.h"
#include "alias.h"

namespace BASIC {

enum LID_TYPE { MID360 = 1, HESAI16, VELO16, VELO32, VEL_NCLT, LS16 };

/**
 * @brief 基础库中的机器人运动状态和接收标记。
 *
 * @par 核心 API / 数据
 * p/v/a/j、yaw/q 保存运动量；rcv_time/rcv 保存接收时间及有效标记。
 *
 * @par 职责与约定
 * 运动量和接收时间在读取前由上层赋值；rcv 默认 false。
 * 该基础类型与 weg_lio 前端导出的 NavState 分别使用。
 *
 * @par 使用示例
 * @code{.cpp}
 * BASIC::RobotState state;
 * state.p = state.v = state.a = state.j = BASIC::V3::Zero();
 * state.yaw = 0;
 * state.rcv_time = stamp;
 * state.rcv = true;
 * @endcode
 */
struct RobotState {
  V3 p, v, a, j;
  scalar yaw;
  double rcv_time;
  bool rcv{false};
  SO3 q;
};

/**
 * @brief 基础库保留的带时间位姿与速度值。
 *
 * @par 核心 API / 数据
 * timestamp/R/p/v 保存状态，GetSE3() 构造位姿。
 *
 * @par 职责与约定
 * 属于 BASIC 命名空间；当前前端公开状态位于 weg_lio，使用时保持类型命名明确。
 *
 * @par 使用示例
 * @code{.cpp}
 * BASIC::NavState state(stamp, rotation, position, velocity);
 * @endcode
 */
struct NavState {
  NavState() = default;
  explicit NavState(double time, const SO3& R = SO3(), const V3& t = V3::Zero(),
                    const V3& v = V3::Zero())
      : timestamp(time), R(R), p(t), v(v) {}

  SE3 GetSE3() const { return SE3(R, p); }
  double timestamp = 0;
  SO3 R = Eye3;
  V3 p = V3::Zero();
  V3 v = V3::Zero();
};

/**
 * @brief 基础库的带时间轻量位姿值。
 *
 * @par 核心 API / 数据
 * timestamp/R/p 保存时间、旋转和平移，GetSE3() 返回变换。
 *
 * @par 职责与约定
 * 坐标系及时间单位由调用方约定，当前前端对应类型为 weg_lio::Pose_t。
 *
 * @par 使用示例
 * @code{.cpp}
 * BASIC::Pose_t pose(stamp, rotation, position);
 * @endcode
 */
struct Pose_t {
  Pose_t() = default;
  explicit Pose_t(double time, const SO3& R = SO3(), const V3& t = V3::Zero())
      : timestamp(time), R(R), p(t) {}

  SE3 GetSE3() const { return SE3(R, p); }
  double timestamp = 0;
  SO3 R = Eye3;
  V3 p = V3::Zero();
};

/**
 * @brief 基础库中按值持有点云、位姿和时间的观测容器。
 *
 * @par 核心 API / 数据
 * cloud 为 Eigen 点集合，pose 为关联位姿，timestamp 为观测时间。
 *
 * @par 职责与约定
 * 调用方保证点云、位姿和时间的坐标约定一致；复制会复制点集合。
 *
 * @par 使用示例
 * @code{.cpp}
 * BASIC::ObsData observation;
 * observation.timestamp = stamp;
 * observation.pose = pose;
 * @endcode
 */
struct ObsData {
  VV3 cloud;
  SE3 pose;
  double timestamp = 0;
};

}  // namespace BASIC

#endif  // DATA_STRUCTURE_H_H_