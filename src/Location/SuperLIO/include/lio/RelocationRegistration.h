#pragma once

#include <cstdint>

#include "lio/Registration.h"

namespace super_lio_slam {
// 坐标约定：T_A_B 将 B 系点变换到 A 系；S 是本次启动后固定的局部 LIO 系，W 是先验地图系。
// Prepare the shared reference used by display, tracking and registration.
// Keep coordinates in W; remove invalid XYZ, then voxel-filter (0 disables).
RegistrationCloud::Ptr prepareRelocationReference(const RegistrationCloud::ConstPtr& input,
                                                  double voxel_size);

// Immutable frame-window LIO map in the fixed session frame S. The scan and
// S<-I_M pose are captured at the same sensor time, independently of map size.
/**
 * @brief 后台配准使用的固定局部系地图与同刻扫描快照。
 *
 * @par 核心 API / 数据
 * local_map 属于 S；current_cloud 属于帧末 IMU 系 I_M；local_from_current 为 T_S_IM。
 * reference/coarse_reference 属于 W；world_from_local_guess 为 T_W_S 初值。
 * generation/stamp/frame_count 标识任务所属阶段、时间和窗口规模。
 *
 * @par 职责与约定
 * 前台冻结扫描及局部图，后台只读 ConstPtr；输入在求解期间保持内容稳定。
 * 地图中保留帧数与扫描位姿的时间对应，配准返回局部系到参考系的变换。
 *
 * @par 使用示例
 * @code{.cpp}
 * super_lio_slam::RelocationSnapshot snapshot;
 * snapshot.stamp = scan_end;
 * snapshot.local_from_current = local_from_imu;
 * @endcode
 */
struct RelocationSnapshot {
  // generation 标识跟踪阶段，避免旧任务接管已切换参考系的状态。
  std::uint64_t generation = 0;
  double stamp = 0.0;
  RegistrationCloud::ConstPtr local_map;  // S 系累积体素地图；与前端正在更新的地图存储分离
  RegistrationCloud::ConstPtr current_cloud;  // snapshot scan in I_M
  Eigen::Isometry3d local_from_current =
      Eigen::Isometry3d::Identity();  // T_S_IM：与快照扫描同一时刻
  std::size_t frame_count = 0;
  RegistrationCloud::ConstPtr reference;
  RegistrationCloud::ConstPtr coarse_reference;  // retrieved keyframe in W
  Eigen::Matrix4d world_from_local_guess = Eigen::Matrix4d::Identity();
  Eigen::Vector3d local_gravity = Eigen::Vector3d(0, 0, -9.81);
};

/**
 * @brief 带阶段和快照时间标识的参考地图配准结果。
 *
 * @par 核心 API / 数据
 * registration.transform 表示 T_W_S；generation/stamp 用于结果与前台状态核对。
 *
 * @par 职责与约定
 * 配准 accepted 后，控制器仍须验证 generation 与最新扫描质量，再作用于最新状态。
 * 接管时无需把滤波器时间回退到快照时刻。
 *
 * @par 使用示例
 * @code{.cpp}
 * auto result = super_lio_slam::registerRelocation(snapshot, settings, radius, angle_deg);
 * if (result.registration.accepted) { } // 交给前台复查并提交
 * @endcode
 */
struct RelocationResult {
  // 返回的是 T_W_S，因此快照 M 配准成功后仍可作用于最新 N 帧：T_W_IN = T_W_S * T_S_IN。
  std::uint64_t generation = 0;
  double stamp = 0.0;
  RegistrationResult registration;  // complete W <- S, never W <- I_K
};

RelocationResult registerRelocation(const RelocationSnapshot& snapshot,
                                    const RegistrationSettings& settings, double crop_radius,
                                    double max_gravity_angle_deg);
}  // namespace super_lio_slam
