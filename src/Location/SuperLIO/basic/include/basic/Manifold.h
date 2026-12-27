#ifndef Manifold_MATH_H_H_
#define Manifold_MATH_H_H_

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
#include <vector>

#include "alias.h"

namespace BASIC {

template <class scalar>
inline scalar tolerance();

template <typename Derived>
Eigen::Matrix<typename Derived::Scalar, 3, 3> SKEW(const Eigen::MatrixBase<Derived>& v);

template <typename T>
Eigen::Matrix<T, 3, 3> Exp(const Eigen::Matrix<T, 3, 1>&& ang);

// left Jacobian
template <typename T>
Eigen::Matrix<T, 3, 3> Gamma_1(const Eigen::Matrix<T, 3, 1>& ang);

// Second-order differential variable
template <typename T>
Eigen::Matrix<T, 3, 3> Gamma_2(const Eigen::Matrix<T, 3, 1>& ang);

//// SO(3) left Jacobian
M3 A_matrix(const V3& v);

template <typename T, typename Ts>
Eigen::Matrix<T, 3, 3> Exp(const Eigen::Matrix<T, 3, 1>& ang_vel, const Ts& dt);

template <typename T>
Eigen::Matrix<T, 3, 3> Exp(const T& v1, const T& v2, const T& v3);

/* Logrithm of a Rotation Matrix */
template <typename T>
Eigen::Matrix<T, 3, 1> Log(const Eigen::Matrix<T, 3, 3>& R);

template <typename T>
Eigen::Matrix<T, 3, 1> RotMtoEuler(const Eigen::Matrix<T, 3, 3>& rot);

M4 hat6(const V6& xi);

V6 vee6(const M4& xi_hat);

/**
 * SO3 and SE3 ref to https://github.com/hku-mars/BALM/blob/master/src/compare_test/SE3/SE3.hpp
 */
/**
 * @brief 三维旋转的矩阵表示与李群运算工具。
 *
 * @par 核心 API / 数据
 * - Exp()/log_vee() 进行旋转向量与旋转矩阵转换，角度单位弧度。
 * - operator*()/inverse() 表达旋转组合、点旋转和求逆。
 * - update()/updateRhs() 分别使用左乘和右乘增量；hat()/vee() 转换反对称矩阵。
 *
 * @par 职责与约定
 * 对象按值拥有 R_，输入旋转应满足 SO(3) 约束；修改引用时由调用方维护正交性。
 * 滤波器使用右扰动约定，几何工具本身不维护滤波协方差。
 *
 * @par 使用示例
 * @code{.cpp}
 * const auto rotation = BASIC::SO3::Exp(BASIC::V3(0, 0, .1f));
 * const auto rotated = rotation * point;
 * @endcode
 */
class SO3 {
 public:
  SO3(const M3& R = Eye3);

  SO3(const V3& w);

  SO3(const SO3& R);

  template <typename OtherDerived>
  SO3(const Eigen::MatrixBase<OtherDerived>& rhs) : R_(rhs) {}

  static M3 hat(const V3& v);

  static V3 vee(const M3& w_hat);

  static SO3 Exp(const V3& ang);

  static SO3 Exp(const V3& ang_vel, const scalar& dt);

  static M3 Exp_m3(const V3& ang_vel, const scalar& dt);

  SO3& operator=(const SO3& rhs);

  SO3 operator*(const SO3& rhs) const noexcept;

  SO3 operator*(scalar s) const noexcept;

  V3 operator*(const V3& rhs) const noexcept;

  template <typename OtherDerived>
  V3 operator*(const Eigen::MatrixBase<OtherDerived>& rhs) const noexcept {
    return R_ * rhs;
  }

  void update(const V3& dw);

  void updateRhs(const V3& dw);

  void exp(const M3& w_hat);

  V4 coeffs() const noexcept;

  M3 log(double* ro = nullptr) const noexcept;

  V3 log_vee() const noexcept;

  SO3 inverse(void) const noexcept;

  M3 adjoint() const noexcept;

  M3 R() const noexcept;

  Quat quaternion() const noexcept;

  M3 matrix() const noexcept;

  M3& ref2R();

  scalar distance(const SO3& rhs) const noexcept;

  void print(void) const noexcept;

  void print_lie(void) const noexcept;

  scalar yaw() const noexcept;

 public:
  M3 R_;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

/**
 * @brief 三维刚体变换及其六维李代数运算。
 *
 * @par 核心 API / 数据
 * - 构造函数、operator*()/inverse()/transform() 提供位姿组合与点变换。
 * - matrix()/T() 返回矩阵缓存，R()/t() 返回旋转和平移缓存。
 * - log_vee()/updateRhs() 使用 [旋转, 平移] 六维增量。
 *
 * @par 职责与约定
 * T_A_B 将 B 系点变换到 A 系。内部保留 T_/R_/t_ 多份公开缓存，调用方应保持一致。
 * 主前端通过构造和组合运算使用该类型；遗留 update() 仅改变 T_，
 * 调用后读取 R_/t_ 前需同步缓存，直接修改 ref2T()/公开成员也有相同约束。
 *
 * @par 使用示例
 * @code{.cpp}
 * const BASIC::SE3 world_from_lidar = world_from_imu * imu_from_lidar;
 * const BASIC::V3 world_point = world_from_lidar * lidar_point;
 * @endcode
 */
class SE3 {
 public:
  SE3() : T_(M4::Identity()), R_(M3::Identity()), t_(V3::Zero()) {}

  SE3(const M4& T);

  SE3(const V6& xi);

  SE3(const SE3& T);

  SE3(const SO3& R, const V3& t);

  SE3(const M3& R, const V3& t);

  SE3(const Quat& q, const V3& t);

  template <typename OtherDerived>
  SE3(const Eigen::MatrixBase<OtherDerived>& rhs) : SE3(M4(rhs)) {}

  SE3& operator=(const SE3& rhs);

  SE3 operator*(const SE3& rhs) const noexcept;

  V3 operator*(const V3& point) const noexcept;

  V4 operator*(const V4& point) const noexcept;

  void update(const V6& dxi);

  void updateRhs(const V6& dxi);

  void exp(const M4& xi_hat);

  M4 log(void) const noexcept;

  V6 log_vee() const noexcept;

  V3 transform(const V3& p) const noexcept;

  SE3 inverse(void) const noexcept;

  M6 adjoint() const noexcept;

  M4 T() const noexcept;

  M4 matrix() const noexcept;

  M4& ref2T();

  SO3 so3() const noexcept;

  M3 R() const noexcept;

  V3 translation() const noexcept;

  V3 t() const noexcept;

  Quat quaternion() const noexcept;

  double distance(const SE3& rhs) const noexcept;

  void print(void) const noexcept;

  void print_lie(void) const noexcept;

 public:
  M4 T_;
  M3 R_;
  V3 t_;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

/// only can be used for gravity vector.
/**
 * @brief 定模长向量的球面切空间辅助工具，主要用于重力几何表示。
 *
 * @par 核心 API / 数据
 * S2_Bx()/S2_Mx()/S2_Nx_yy() 计算局部基与扰动雅可比，update() 应用二维切空间增量。
 *
 * @par 职责与约定
 * 对象拥有方向和长度；当前 ESKF 使用三维重力误差加模长约束，未改为 S2 滤波维度。
 *
 * @par 使用示例
 * @code{.cpp}
 * BASIC::S2 gravity(9.81f, BASIC::V3(0, 0, -1));
 * BASIC::V2 delta = BASIC::V2::Zero();
 * gravity.update(delta);
 * @endcode
 */
class S2 {
 public:
  V3 vec_ = V3(0, 0, 1);
  scalar length_ = 1;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

 public:
  S2() = default;

  S2(scalar length, V3 = V3(0, 0, 1));

  S2(scalar length, scalar d1, scalar d2, scalar d3);

  /// Construct the local basis matrix on S² (tangent space basis).
  void S2_Bx(M3_2& Bx);

  /// Used to compute Jacobians under perturbations in the tangent space.
  void S2_Mx(M3_2& Mx, const V2& delta);

  void S2_Nx_yy(M2_3& Nx);

  void S2_hat(M3& res);

  void update(const V2& delta);
};

}  // namespace BASIC

#endif
