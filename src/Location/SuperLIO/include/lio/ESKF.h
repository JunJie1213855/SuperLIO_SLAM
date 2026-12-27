#ifndef ESKF_HPP_
#define ESKF_HPP_

#include <functional>
#include <memory>
#include <optional>

#include "basic/Manifold.h"
#include "basic/alias.h"
#include "common/ds.h"

namespace LI2Sup {

/**
 * @brief 18 维迭代误差状态滤波器，维护 IMU 传播、LiDAR 更新和独立的高频外推缓存。
 *
 * @par 核心 API / 数据
 * - SetInitialConditions()/InitializePrediction()：依次设置噪声、初值和时间锚点。
 * - Predict(imu)：传播扫描滤波状态与协方差；多输出重载仅作高频外推。
 * - UpdateObserve()：每轮接收 6 维位姿信息矩阵和负梯度，求解完整 18 维增量。
 * - ChangeReferenceFrame()：同时变换位姿、速度、重力、协方差及外推缓存。
 * - GetSysState()/GetCov()/GetGravity()：读取状态、协方差和独立重力分量。
 *
 * @par 职责与约定
 * 误差排列为 [dtheta, dp, dv, dbg, dba, dg]，姿态采用右扰动。
 * 整帧迭代共享同一传播先验；重力模长由本实例拥有，可显式传入配置的 double 值。
 * UpdateObserve() 的 true 表示数值更新完成，零观测也可返回 true；匹配质量另读观测摘要。
 * 非有限更新返回 false 并恢复内部状态；回调异常在恢复状态后继续向上传播。
 * 外部回调副作用由调用方管理，滤波器修改操作须由单一 owner 线程串行执行。
 *
 * @par 使用示例
 * @code{.cpp}
 * LI2Sup::ESKF filter;
 * filter.SetInitialConditions({}, BASIC::V3::Zero(), BASIC::V3::Zero(),
 *                             1.0f, BASIC::V3(0, 0, -9.81f), 9.81);
 * filter.InitializePrediction(initial_state, last_imu);
 * const auto covariance = filter.GetCov();
 * @endcode
 */
class ESKF {
 public:
  static inline constexpr int kErrorStateDim = 18;
  static inline constexpr int kPoseDim = 6;
  static inline constexpr double kDefaultGravity = 9.81;
  using Ptr = std::shared_ptr<ESKF>;
  //         0 3 6 9 12 15
  using STATE = Eigen::Matrix<BASIC::scalar, kErrorStateDim, 1>;  // Flatten: R p v bg ba g.
  using STATE_DOF = Eigen::Matrix<BASIC::scalar, 17, 1>;          // Flatten: R p v bg ba g_2.
  using NOISE = Eigen::Matrix<BASIC::scalar, 12, 12>;
  using COV = Eigen::Matrix<BASIC::scalar, kErrorStateDim, kErrorStateDim>;
  using F_X = Eigen::Matrix<BASIC::scalar, kErrorStateDim, kErrorStateDim>;
  using F_W = Eigen::Matrix<BASIC::scalar, kErrorStateDim, 12>;

  /**
   * @brief ESKF 迭代终止条件和 IMU 噪声协方差系数。
   *
   * @par 核心 API / 数据
   * - num_iterations_ 必须大于零；quit_eps_ 为非负的增量无穷范数门限。
   * - gyro_var_/acce_var_/bias_*_var_ 原样填入 Q 对角线，内部不再平方。
   *
   * @par 职责与约定
   * 参数在滤波初始化前配置；离散时间缩放由传播矩阵 F_W 处理。
   * 物理单位和传感器噪声标定由调用方保持一致。
   *
   * @par 使用示例
   * @code{.cpp}
   * LI2Sup::ESKF::Options options;
   * options.num_iterations_ = 4;
   * options.quit_eps_ = 1e-3;
   * @endcode
   */
  struct Options {
    Options() {}
    int num_iterations_ = 3;
    double quit_eps_ = 1e-6;

    double gyro_var_ = 1e-5;
    double acce_var_ = 1e-2;
    double bias_gyro_var_ = 1e-6;
    double bias_acce_var_ = 1e-4;
  };

  /**
   * @brief 单次观测线性化回调所需的当前位姿和关联复用提示。
   *
   * @par 核心 API / 数据
   * - pose：当前迭代的 IMU 位姿。
   * - reuse_correspondences：普通观测路径从第四轮起复用已建立的平面候选。
   *
   * @par 职责与约定
   * 通过 GetKFState() 按值返回。观测模型仍需用当前 pose 重算残差和门限。
   * 该类型仅描述线性化上下文，完整状态和协方差仍由 ESKF 管理。
   *
   * @par 使用示例
   * @code{.cpp}
   * const auto linearization = filter.GetKFState();
   * const auto current_pose = linearization.pose;
   * @endcode
   */
  struct KFState {
    bool reuse_correspondences = true;
    BASIC::SE3 pose;
  };

  ESKF(Options option = Options()) : options_(option) { BuildNoise(option); }

  ESKF(Options options, const BASIC::V3& init_bg, const BASIC::V3& init_ba,
       const BASIC::V3& gravity = BASIC::V3(0, 0, -9.8))
      : options_(options) {
    BuildNoise(options);
    bg_ = init_bg;
    ba_ = init_ba;
    g_ = gravity;
    gravity_norm_ = gravity.norm();
  }

  void SetInitialConditions(Options options, const BASIC::V3& init_bg, const BASIC::V3& init_ba,
                            const float imu_scale = 1.0,
                            const BASIC::V3& gravity = BASIC::V3(0, 0, -9.8),
                            std::optional<double> gravity_magnitude = std::nullopt);

  bool Predict(const IMUData& imu);

  using ObsFunc =
      std::function<void(const KFState& kf_state, BASIC::M6& HT_Vinv_H, BASIC::V6& HT_Vinv_r)>;
  [[nodiscard("Check whether the filter update succeeded")]] bool UpdateObserve(ObsFunc obs);

  double GetTime() const { return current_time_; }

  SysState GetSysState() const { return SysState(current_time_, R_, p_, v_, bg_, ba_); }

  NavState GetNavState() const { return NavState(current_time_, R_, p_, v_); }

  DynamicState GetDynamicState() const {
    return DynamicState(current_time_, R_.R_, p_, v_, body_omega_, global_acc_);
  }

  KFState GetKFState() const { return KFState{reuse_correspondences_, GetSE3()}; }

  Pose_t GetPoseT() const { return Pose_t(current_time_, R_, p_); }

  COV GetCov() const { return P_; }

  BASIC::SE3 GetSE3() const { return BASIC::SE3(R_, p_); }

  void SetObsTime(const double obs_time) { current_obs_time_ = obs_time; }
  void SetLastObsTime(const double obs_time) { last_obs_time_ = obs_time; }

  void SetX(const SysState& x);
  void InitializePrediction(const SysState& state, const IMUData& last_imu);
  void ChangeReferenceFrame(const BASIC::SE3& transform, double position_variance = 0.0,
                            double rotation_variance = 0.0);

  void SetCov(const COV& cov) { P_ = cov; }

  BASIC::V3 GetGravity() const { return g_; }

  void setPredictionEnabled(bool enabled) { prediction_enabled_ = enabled; }
  [[nodiscard]] bool predictionEnabled() const { return prediction_enabled_; }
  bool Predict(const IMUData& imu, DynamicState& state_imu, DynamicState& state_robot,
               const BASIC::SE3& odom_from_robot = BASIC::SE3());

 private:
  void BuildNoise(const Options& options);
  void Update();

  bool prediction_enabled_ = false;
  bool reuse_correspondences_ = true;
  float imu_scale_ = 1.0;
  IMUData last_imu_;
  double current_time_ = 0.0;
  double last_imu_time_ = -1.0;
  double last_obs_time_ = 0.0;
  double current_obs_time_ = 0.0;

  // nominal state
  BASIC::SO3 R_;
  BASIC::V3 p_ = BASIC::V3::Zero();
  BASIC::V3 v_ = BASIC::V3::Zero();
  BASIC::V3 bg_ = BASIC::V3::Zero();
  BASIC::V3 ba_ = BASIC::V3::Zero();
  BASIC::V3 g_{0, 0, -static_cast<BASIC::scalar>(kDefaultGravity)};
  double gravity_norm_ = kDefaultGravity;
  BASIC::V3 global_acc_ = BASIC::V3::Zero();
  BASIC::V3 body_omega_ = BASIC::V3::Zero();

  STATE dx_ = STATE::Zero();

  COV P_ = COV::Identity();

  NOISE Q_ = NOISE::Zero();

  Options options_;

  double forward_time_ = -1;
  IMUData forward_last_imu_;
  BASIC::SO3 fw_R_;
  BASIC::V3 fw_p_ = BASIC::V3::Zero();
  BASIC::V3 fw_v_ = BASIC::V3::Zero();
};

}  // namespace LI2Sup

#endif
