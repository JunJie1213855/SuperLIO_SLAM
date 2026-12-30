#ifndef ESKF_HPP_
#define ESKF_HPP_

#include <functional>
#include <memory>
#include <optional>

#include "basic/Manifold.h"
#include "basic/alias.h"
#include "common/ds.h"

namespace weg_lio {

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
 * weg_lio::ESKF filter;
 * filter.SetInitialConditions({}, BASIC::V3::Zero(), BASIC::V3::Zero(),
 *                             1.0f, BASIC::V3(0, 0, -9.81f), 9.81);
 * filter.InitializePrediction(initial_state, last_imu);
 * const auto covariance = filter.GetCov();
 * @endcode
 */
class ESKF {
 public:
  // ==================== 基础类型与常量 ====================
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
   * weg_lio::ESKF::Options options;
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

  // ==================== 核心 API ====================
  /*! 构造尚未初始化的 ESKF。
   * @param option 迭代终止条件和 IMU 噪声参数
   * @note 仅保存选项并建立噪声阵，还需调用 SetInitialConditions() 与
   *       InitializePrediction() 才能开始滤波。
   */
  ESKF(Options option = Options()) : options_(option) { BuildNoise(option); }

  /*! 以指定零偏和重力构造滤波器。
   * @param options 迭代终止条件和 IMU 噪声参数
   * @param init_bg 陀螺仪零偏初值
   * @param init_ba 加速度计零偏初值
   * @param gravity 参考系中的重力矢量，默认约为 -Z 方向
   */
  ESKF(Options options, const BASIC::V3& init_bg, const BASIC::V3& init_ba,
       const BASIC::V3& gravity = BASIC::V3(0, 0, -9.8))
      : options_(options) {
    BuildNoise(options);
    bg_ = init_bg;
    ba_ = init_ba;
    g_ = gravity;
    gravity_norm_ = gravity.norm();
  }

  /*! 设置零偏、重力、尺度校正、初始协方差和噪声，不设置姿态/位置/速度与时间锚点。
   * @param options 迭代次数、收敛门限及四项 IMU 噪声方差
   * @param init_bg 陀螺仪零偏初值
   * @param init_ba 加速度计零偏初值
   * @param imu_scale 加速度计原始值的尺度校正系数，必须为正
   * @param gravity 参考系中的初始重力矢量
   * @param gravity_magnitude 重力模长；缺省使用 gravity.norm()
   * @throws std::invalid_argument 输入非有限或超出有效范围时抛出
   */
  void SetInitialConditions(Options options, const BASIC::V3& init_bg, const BASIC::V3& init_ba,
                            const float imu_scale = 1.0,
                            const BASIC::V3& gravity = BASIC::V3(0, 0, -9.8),
                            std::optional<double> gravity_magnitude = std::nullopt);

  /*! 用当前 IMU 样本传播扫描滤波分支的名义状态与 18 维协方差。
   * @param imu 当前 IMU 样本，秒制时间应不早于上一帧
   * @return 是否实际完成了本次传播；尚无上一 IMU 锚点或样本不晚于最近观测时间时返回 false
   * @note 首帧只建立 IMU 时间锚点；相邻 IMU 间采用中点积分。
   */
  bool Predict(const IMUData& imu);

  using ObsFunc =
      std::function<void(const KFState& kf_state, BASIC::M6& HT_Vinv_H, BASIC::V6& HT_Vinv_r)>;
  /*! 通过回调取得当前位姿处的观测信息并执行迭代误差状态更新。
   * @param obs 观测回调；输出 6x6 位姿信息矩阵 HT_Vinv_H 与 6 维负梯度 HT_Vinv_r
   * @return 是否成功完成更新；零观测也可返回 true，非有限结果返回 false
   * @throws 回调抛出的异常：恢复更新前的滤波器状态后继续抛出
   * @note 每轮重新线性化观测但共享同一传播先验；任一轮数值失败都会回滚全部状态。
   */
  [[nodiscard("Check whether the filter update succeeded")]] bool UpdateObserve(ObsFunc obs);

  /*! 返回当前扫描滤波状态的时间。
   * @return 秒制传感器时间
   */
  double GetTime() const { return current_time_; }

  /*! 返回包含姿态、位置、速度、零偏及时间的完整状态。
   * @return 按值返回的 15 维名义状态
   */
  SysState GetSysState() const { return SysState(current_time_, R_, p_, v_, bg_, ba_); }

  /*! 返回仅含时间、姿态、位置和速度的导航状态。
   * @return 供位姿发布使用的轻量状态
   */
  NavState GetNavState() const { return NavState(current_time_, R_, p_, v_); }

  /*! 返回扫描时刻的角速度、参考系加速度和运动状态。
   * @return w 为机体系角速度，a 为参考系加速度，用于去畸变阶段插值
   */
  DynamicState GetDynamicState() const {
    return DynamicState(current_time_, R_.R_, p_, v_, body_omega_, global_acc_);
  }

  /*! 返回当前 ESKF 迭代线性化所需的位姿及关联复用提示。 */
  KFState GetKFState() const { return KFState{reuse_correspondences_, GetSE3()}; }

  /*! 返回带时间的当前位姿。 */
  Pose_t GetPoseT() const { return Pose_t(current_time_, R_, p_); }

  /*! 返回当前 18x18 误差状态协方差矩阵。 */
  COV GetCov() const { return P_; }

  /*! 返回当前名义位姿。 */
  BASIC::SE3 GetSE3() const { return BASIC::SE3(R_, p_); }

  /*! 设置当前扫描期望到达的观测时间，用于裁剪 IMU 传播区间。 */
  void SetObsTime(const double obs_time) { current_obs_time_ = obs_time; }
  /*! 设置最近一次已完成观测的时间。 */
  void SetLastObsTime(const double obs_time) { last_obs_time_ = obs_time; }

  /*! 直接设置名义状态，并同步高频外推的状态与姿态；不修改协方差。 */
  void SetX(const SysState& x);
  /*! 用给定状态和末帧 IMU 重置扫描状态、时间锚点及高频外推缓存。 */
  void InitializePrediction(const SysState& state, const IMUData& last_imu);
  /*! 将状态从当前参考系重表达至新参考系，并传播协方差和配准不确定度。
   * @param transform 旧参考系到新参考系的刚体变换 T_new_old，例如 T_W_S
   * @param position_variance 配准位置不确定度，单位为 m²
   * @param rotation_variance 配准旋转不确定度，单位为 rad²
   * @throws std::invalid_argument 变换非刚体或方差非有限、为负时抛出
   * @note 姿态、位置、速度、重力、高频外推缓存和完整协方差一起变换；IMU
   *       零偏仍在机体系定义，所有时间锚点保持不变。
   */
  void ChangeReferenceFrame(const BASIC::SE3& transform, double position_variance = 0.0,
                            double rotation_variance = 0.0);

  /*! 直接替换 18x18 误差状态协方差。 */
  void SetCov(const COV& cov) { P_ = cov; }

  /*! 返回当前参考系中的重力矢量。 */
  BASIC::V3 GetGravity() const { return g_; }

  /*! 启用或关闭仅用于高频位姿输出的外推分支。 */
  void setPredictionEnabled(bool enabled) { prediction_enabled_ = enabled; }
  /*! 返回高频外推分支是否已启用。 */
  [[nodiscard]] bool predictionEnabled() const { return prediction_enabled_; }
  /*! 独立于扫描滤波传播，使用 IMU 样本高频外推 IMU 位姿和机器人位姿。
   * @param imu 当前 IMU 样本
   * @param state_imu 输出扣偏置后的机体系角速度、比力及 IMU 位姿
   * @param state_robot 输出经 odom_from_robot 外参变换后的机器人位姿
   * @param odom_from_robot IMU 系到机器人里程计系的外参
   * @return 是否完成外推；未启用、首帧或 dt 不在 [0, 0.2] 秒内返回 false
   * @note 该分支只更新 fw_* 外推缓存，不传播 P_；观测更新后由 Update() 重新锚定。
   */
  bool Predict(const IMUData& imu, DynamicState& state_imu, DynamicState& state_robot,
               const BASIC::SE3& odom_from_robot = BASIC::SE3());

 private:
  // ==================== 核心 API ====================
  /*! 校验 Options 并填充 12x12 IMU 过程噪声的对角元素。 */
  void BuildNoise(const Options& options);
  /*! 将误差增量 dx_ 注入名义状态，约束重力模长并重新锚定高频外推缓存。 */
  void Update();

 private:
  // ==================== 核心成员 ====================
  // 是否允许 Predict() 的高频外推分支输出（初始化后开启）
  bool prediction_enabled_ = false;
  // 本轮迭代是否复用已建立的平面关联（普通观测路径从第四轮起开启）
  bool reuse_correspondences_ = true;
  // 加速度计原始比力的尺度校正系数
  float imu_scale_ = 1.0;
  // 上一帧 IMU 样本，用于相邻样本积分
  IMUData last_imu_;
  // 扫描滤波状态的当前时间
  double current_time_ = 0.0;
  // 已参与扫描分支传播的最后一个 IMU 时间，负数表示尚未建立锚点
  double last_imu_time_ = -1.0;
  // 最近一次完成观测更新的时间
  double last_obs_time_ = 0.0;
  // 当前扫描期望到达的观测时间
  double current_obs_time_ = 0.0;

  // 名义状态：IMU 机体到参考系的旋转
  BASIC::SO3 R_;
  // 名义状态：参考系中的位置
  BASIC::V3 p_ = BASIC::V3::Zero();
  // 名义状态：参考系中的速度
  BASIC::V3 v_ = BASIC::V3::Zero();
  // 名义状态：机体系陀螺仪零偏
  BASIC::V3 bg_ = BASIC::V3::Zero();
  // 名义状态：机体系加速度计零偏
  BASIC::V3 ba_ = BASIC::V3::Zero();
  // 名义状态：参考系重力矢量
  BASIC::V3 g_{0, 0, -static_cast<BASIC::scalar>(kDefaultGravity)};
  // 独立保存的重力模长，每次注入后按它约束 g_ 的范数
  double gravity_norm_ = kDefaultGravity;
  // 最近一次传播得到的参考系加速度（用于去畸变插值）
  BASIC::V3 global_acc_ = BASIC::V3::Zero();
  // 最近一次传播得到、扣除零偏后的机体系角速度
  BASIC::V3 body_omega_ = BASIC::V3::Zero();

  // 当前迭代的 18 维误差增量 [dtheta, dp, dv, dbg, dba, dg]
  STATE dx_ = STATE::Zero();

  // 名义状态的 18x18 误差协方差
  COV P_ = COV::Identity();

  // 对角化的 12 维 IMU 过程噪声协方差
  NOISE Q_ = NOISE::Zero();

  // 当前滤波器使用的迭代终止与噪声选项
  Options options_;

  // 高频外推时间锚点，小于 0 表示尚未初始化
  double forward_time_ = -1;
  // 高频外推分支最近一次使用的 IMU 样本
  IMUData forward_last_imu_;
  // 高频外推的独立名义姿态（与扫描滤波名义状态解耦）
  BASIC::SO3 fw_R_;
  // 高频外推的独立名义位置
  BASIC::V3 fw_p_ = BASIC::V3::Zero();
  // 高频外推的独立名义速度
  BASIC::V3 fw_v_ = BASIC::V3::Zero();
};

}  // namespace weg_lio

#endif
