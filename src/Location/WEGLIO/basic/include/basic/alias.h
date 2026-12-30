/**
 * @file alias.h
 * @author Liansheng Wang (lswang@mail.ecust.edu.cn)
 * @date 2023-10-06
 * @copyright Copyright (c) 2023
 */

#ifndef ALIAS_TYPES_H_H_
#define ALIAS_TYPES_H_H_

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <vector>

namespace velodyne_ros {
/**
 * @brief Velodyne 标准点消息的 PCL 解码布局。
 *
 * @par 核心 API / 数据
 * x/y/z/intensity/time 对应消息字段，time 为相对消息头时间的有符号秒制偏移。
 *
 * @par 职责与约定
 * 该类型服务于 pcl::fromROSMsg() 的字段匹配，保持 PCL 所需内存对齐。
 * 进入前端前，适配器统一转换为 LiDAR 系 PointXTZIT；算法输出使用 PointXYZI。
 *
 * @par 使用示例
 * @code{.cpp}
 * pcl::PointCloud<velodyne_ros::Point> decoded;
 * @endcode
 */
struct EIGEN_ALIGN16 Point {
  PCL_ADD_POINT4D;
  float intensity;
  float time;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
}  // namespace velodyne_ros

POINT_CLOUD_REGISTER_POINT_STRUCT(velodyne_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity,
                                                                          intensity)(float, time,
                                                                                     time))

namespace NCLT {
/**
 * @brief NCLT 点消息的 XYZ 与时间布局。
 *
 * @par 核心 API / 数据
 * x/y/z/time 保留输入字段，强度和时间归一化由适配器按数据集处理。
 *
 * @par 职责与约定
 * 该类型服务于 pcl::fromROSMsg() 的字段匹配，保持 PCL 所需内存对齐。
 * 进入前端前，适配器统一转换为 LiDAR 系 PointXTZIT；算法输出使用 PointXYZI。
 *
 * @par 使用示例
 * @code{.cpp}
 * pcl::PointCloud<NCLT::Point> decoded;
 * @endcode
 */
struct EIGEN_ALIGN16 Point {
  float x;
  float y;
  float z;
  float time;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
}  // namespace NCLT

POINT_CLOUD_REGISTER_POINT_STRUCT(NCLT::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, time, time))

namespace ouster_ros {
/**
 * @brief Ouster 点消息的 PCL 解码布局。
 *
 * @par 核心 API / 数据
 * t 为纳秒偏移，range 为输入量程字段；读取器将 t 转为秒制 offset_time。
 *
 * @par 职责与约定
 * 该类型服务于 pcl::fromROSMsg() 的字段匹配，保持 PCL 所需内存对齐。
 * 进入前端前，适配器统一转换为 LiDAR 系 PointXTZIT；算法输出使用 PointXYZI。
 *
 * @par 使用示例
 * @code{.cpp}
 * pcl::PointCloud<ouster_ros::Point> decoded;
 * @endcode
 */
struct EIGEN_ALIGN16 Point {
  PCL_ADD_POINT4D;
  float intensity;
  uint32_t t;
  uint32_t range;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
}  // namespace ouster_ros

POINT_CLOUD_REGISTER_POINT_STRUCT(ouster_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(
                                      float, intensity, intensity)(std::uint32_t, t,
                                                                   t)(std::uint32_t, range, range))

namespace hesai_ros {
/**
 * @brief Hesai 点消息的 PCL 解码布局。
 *
 * @par 核心 API / 数据
 * XYZ/intensity/timestamp/ring 保留雷达字段，时间语义由对应读取分支解释。
 *
 * @par 职责与约定
 * 该类型服务于 pcl::fromROSMsg() 的字段匹配，保持 PCL 所需内存对齐。
 * 进入前端前，适配器统一转换为 LiDAR 系 PointXTZIT；算法输出使用 PointXYZI。
 *
 * @par 使用示例
 * @code{.cpp}
 * pcl::PointCloud<hesai_ros::Point> decoded;
 * @endcode
 */
struct EIGEN_ALIGN16 Point {
  PCL_ADD_POINT4D
  float intensity;
  double timestamp;
  uint16_t ring;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
}  // namespace hesai_ros

POINT_CLOUD_REGISTER_POINT_STRUCT(hesai_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity,
                                                                          intensity)(
                                      double, timestamp, timestamp)(std::uint16_t, ring, ring))

namespace weg_lio {
/**
 * @brief 前端统一的 LiDAR 原始点，包含坐标、强度和秒制采样偏移。
 *
 * @par 核心 API / 数据
 * x/y/z 为 LiDAR 系坐标；intensity 为强度；offset_time 相对扫描 start_time。
 *
 * @par 职责与约定
 * 用于 LidarData 原始扫描，去畸变后以帧末 IMU 系 PointXYZI 写入 FrameData。
 * PCL 对齐与字段注册由本头文件定义，读取器负责偏移时间单位转换。
 *
 * @par 使用示例
 * @code{.cpp}
 * weg_lio::PointXTZIT point(1.f, 2.f, 3.f, 10.f, .05);
 * const double stamp = scan_start + point.offset_time;
 * @endcode
 */
struct EIGEN_ALIGN16 PointXTZIT {
  PCL_ADD_POINT4D
  float intensity;
  double offset_time;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  PointXTZIT() = default;

  PointXTZIT(float x_, float y_, float z_, float intensity_, double time_) {
    x = x_;
    y = y_;
    z = z_;
    intensity = intensity_;
    offset_time = time_;
  }
};
}  // namespace weg_lio

POINT_CLOUD_REGISTER_POINT_STRUCT(weg_lio::PointXTZIT,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity,
                                                                          intensity)(double,
                                                                                     offset_time,
                                                                                     offset_time))

namespace LivoxSIM {
/**
 * @brief Livox 仿真输入的 XYZ 与强度布局。
 *
 * @par 核心 API / 数据
 * 仅保存仿真点的几何和强度，时间同步由上层测量组织。
 *
 * @par 职责与约定
 * 该类型服务于 pcl::fromROSMsg() 的字段匹配，保持 PCL 所需内存对齐。
 * 进入前端前，适配器统一转换为 LiDAR 系 PointXTZIT；算法输出使用 PointXYZI。
 *
 * @par 使用示例
 * @code{.cpp}
 * pcl::PointCloud<LivoxSIM::Point> decoded;
 * @endcode
 */
struct EIGEN_ALIGN16 Point {
  PCL_ADD_POINT4D
  float intensity;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
}  // namespace LivoxSIM

POINT_CLOUD_REGISTER_POINT_STRUCT(LivoxSIM::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity,
                                                                          intensity))

// Unitree UniLiDAR L1/L2 PointCloud2: time is relative to header.stamp.
namespace unilidar_ros {
/**
 * @brief Unitree UniLiDAR L1/L2 的 PCL 点字段布局。
 *
 * @par 核心 API / 数据
 * time 相对消息头，timestamp_unit 配置决定到秒的转换；ring 保留线号。
 *
 * @par 职责与约定
 * 该类型服务于 pcl::fromROSMsg() 的字段匹配，保持 PCL 所需内存对齐。
 * 进入前端前，适配器统一转换为 LiDAR 系 PointXTZIT；算法输出使用 PointXYZI。
 *
 * @par 使用示例
 * @code{.cpp}
 * pcl::PointCloud<unilidar_ros::Point> decoded;
 * @endcode
 */
struct EIGEN_ALIGN16 Point {
  PCL_ADD_POINT4D
  PCL_ADD_INTENSITY;
  std::uint16_t ring;
  float time;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
}  // namespace unilidar_ros

POINT_CLOUD_REGISTER_POINT_STRUCT(unilidar_ros::Point,
                                  (float, x, x)(float, y, y)(float, z,
                                                             z)(float, intensity,
                                                                intensity)(std::uint16_t, ring,
                                                                           ring)(float, time, time))

// RoboSense M1 / Airy
namespace robosenseM1_ros {
/**
 * @brief RoboSense M1/Airy 的 PCL 点字段布局。
 *
 * @par 核心 API / 数据
 * timestamp 保存输入时间数值，读取器结合单位配置和首点时间构造偏移。
 *
 * @par 职责与约定
 * 该类型服务于 pcl::fromROSMsg() 的字段匹配，保持 PCL 所需内存对齐。
 * 进入前端前，适配器统一转换为 LiDAR 系 PointXTZIT；算法输出使用 PointXYZI。
 *
 * @par 使用示例
 * @code{.cpp}
 * pcl::PointCloud<robosenseM1_ros::Point> decoded;
 * @endcode
 */
struct EIGEN_ALIGN16 Point {
  PCL_ADD_POINT4D
  PCL_ADD_INTENSITY;
  uint16_t ring;
  double timestamp;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
}  // namespace robosenseM1_ros

POINT_CLOUD_REGISTER_POINT_STRUCT(robosenseM1_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(float, intensity,
                                                                          intensity)(
                                      uint16_t, ring, ring)(double, timestamp, timestamp))

// x, y, z, intensity, tag, line, timestamp

namespace BASIC {

// using scalar = double;
using scalar = float;

/* alias for eigen */
using V2 = Eigen::Matrix<scalar, 2, 1>;
using V3 = Eigen::Matrix<scalar, 3, 1>;
using V4 = Eigen::Matrix<scalar, 4, 1>;
using V5 = Eigen::Matrix<scalar, 5, 1>;
using V6 = Eigen::Matrix<scalar, 6, 1>;
using V7 = Eigen::Matrix<scalar, 7, 1>;
using V8 = Eigen::Matrix<scalar, 8, 1>;
using V9 = Eigen::Matrix<scalar, 9, 1>;
using V12 = Eigen::Matrix<scalar, 12, 1>;
using V15 = Eigen::Matrix<scalar, 15, 1>;
using V18 = Eigen::Matrix<scalar, 18, 1>;
using V24 = Eigen::Matrix<scalar, 24, 1>;
using V30 = Eigen::Matrix<scalar, 30, 1>;
using V36 = Eigen::Matrix<scalar, 36, 1>;
using V40 = Eigen::Matrix<scalar, 40, 1>;
using VX = Eigen::Matrix<scalar, -1, 1>;

using VV3 = std::vector<V3, Eigen::aligned_allocator<V3>>;
using VV4 = std::vector<V4, Eigen::aligned_allocator<V4>>;
using VV5 = std::vector<V5, Eigen::aligned_allocator<V5>>;

using M1 = Eigen::Matrix<scalar, 1, 1>;
using M2 = Eigen::Matrix<scalar, 2, 2>;
using M3 = Eigen::Matrix<scalar, 3, 3>;
using M4 = Eigen::Matrix<scalar, 4, 4>;
using M5 = Eigen::Matrix<scalar, 5, 5>;
using M6 = Eigen::Matrix<scalar, 6, 6>;
using M7 = Eigen::Matrix<scalar, 7, 7>;
using M8 = Eigen::Matrix<scalar, 8, 8>;
using M9 = Eigen::Matrix<scalar, 9, 9>;
using M12 = Eigen::Matrix<scalar, 12, 12>;
using M15 = Eigen::Matrix<scalar, 15, 15>;
using M18 = Eigen::Matrix<scalar, 18, 18>;
using M24 = Eigen::Matrix<scalar, 24, 24>;

using M3_2 = Eigen::Matrix<scalar, 3, 2>;
using M2_3 = Eigen::Matrix<scalar, 2, 3>;
using M6_7 = Eigen::Matrix<scalar, 6, 7>;

using MX3 = Eigen::Matrix<scalar, Eigen::Dynamic, 3>;

using Quat = Eigen::Quaternion<scalar>;

///////////////////////////////////////////////////////////
/* alias for eigen */
using V2f = Eigen::Matrix<float, 2, 1>;
using V3f = Eigen::Matrix<float, 3, 1>;
using V4f = Eigen::Matrix<float, 4, 1>;
using V5f = Eigen::Matrix<float, 5, 1>;
using V6f = Eigen::Matrix<float, 6, 1>;
using V7f = Eigen::Matrix<float, 7, 1>;
using V8f = Eigen::Matrix<float, 8, 1>;
using V9f = Eigen::Matrix<float, 9, 1>;
using V12f = Eigen::Matrix<float, 12, 1>;
using V15f = Eigen::Matrix<float, 15, 1>;
using V18f = Eigen::Matrix<float, 18, 1>;
using V24f = Eigen::Matrix<float, 24, 1>;
using V30f = Eigen::Matrix<float, 30, 1>;
using V36f = Eigen::Matrix<float, 36, 1>;
using V40f = Eigen::Matrix<float, 40, 1>;
using VXf = Eigen::Matrix<float, -1, 1>;

using VV3f = std::vector<V3f, Eigen::aligned_allocator<V3f>>;
using VV4f = std::vector<V4f, Eigen::aligned_allocator<V4f>>;
using VV5f = std::vector<V5f, Eigen::aligned_allocator<V5f>>;

using M1f = Eigen::Matrix<float, 1, 1>;
using M2f = Eigen::Matrix<float, 2, 2>;
using M3f = Eigen::Matrix<float, 3, 3>;
using M4f = Eigen::Matrix<float, 4, 4>;
using M5f = Eigen::Matrix<float, 5, 5>;
using M6f = Eigen::Matrix<float, 6, 6>;
using M7f = Eigen::Matrix<float, 7, 7>;
using M8f = Eigen::Matrix<float, 8, 8>;
using M9f = Eigen::Matrix<float, 9, 9>;
using M12f = Eigen::Matrix<float, 12, 12>;
using M15f = Eigen::Matrix<float, 15, 15>;
using M18f = Eigen::Matrix<float, 18, 18>;
using M24f = Eigen::Matrix<float, 24, 24>;

using M3_2f = Eigen::Matrix<float, 3, 2>;
using M2_3f = Eigen::Matrix<float, 2, 3>;

using MX3f = Eigen::Matrix<float, Eigen::Dynamic, 3>;

using Quatf = Eigen::Quaternion<float>;

///////////////////////////////////////////////////////////
using V2d = Eigen::Matrix<double, 2, 1>;
using V3d = Eigen::Matrix<double, 3, 1>;
using V4d = Eigen::Matrix<double, 4, 1>;
using V5d = Eigen::Matrix<double, 5, 1>;
using V6d = Eigen::Matrix<double, 6, 1>;
using V7d = Eigen::Matrix<double, 7, 1>;
using V8d = Eigen::Matrix<double, 8, 1>;
using V9d = Eigen::Matrix<double, 9, 1>;
using V12d = Eigen::Matrix<double, 12, 1>;
using V15d = Eigen::Matrix<double, 15, 1>;
using V18d = Eigen::Matrix<double, 18, 1>;
using V24d = Eigen::Matrix<double, 24, 1>;
using V30d = Eigen::Matrix<double, 30, 1>;
using V36d = Eigen::Matrix<double, 36, 1>;
using V40d = Eigen::Matrix<double, 40, 1>;
using VXd = Eigen::Matrix<double, -1, 1>;

using VV3d = std::vector<V3d, Eigen::aligned_allocator<V3d>>;
using VV4d = std::vector<V4d, Eigen::aligned_allocator<V4d>>;
using VV5d = std::vector<V5d, Eigen::aligned_allocator<V5d>>;

using M1d = Eigen::Matrix<double, 1, 1>;
using M2d = Eigen::Matrix<double, 2, 2>;
using M3d = Eigen::Matrix<double, 3, 3>;
using M4d = Eigen::Matrix<double, 4, 4>;
using M5d = Eigen::Matrix<double, 5, 5>;
using M6d = Eigen::Matrix<double, 6, 6>;
using M7d = Eigen::Matrix<double, 7, 7>;
using M8d = Eigen::Matrix<double, 8, 8>;
using M9d = Eigen::Matrix<double, 9, 9>;
using M12d = Eigen::Matrix<double, 12, 12>;
using M15d = Eigen::Matrix<double, 15, 15>;
using M18d = Eigen::Matrix<double, 18, 18>;
using M24d = Eigen::Matrix<double, 24, 24>;

using M3_2d = Eigen::Matrix<double, 3, 2>;
using M2_3d = Eigen::Matrix<double, 2, 3>;

using MX3d = Eigen::Matrix<double, Eigen::Dynamic, 3>;

using Quatd = Eigen::Quaternion<double>;

///////////////////////////////////////////////////////////
const M3 Eye3 = M3::Identity();
const V3 ZeroV3(0, 0, 0);
const V3 EyeV3(1, 1, 1);

using V2i = Eigen::Vector2i;
using V3i = Eigen::Vector3i;
using VXi = Eigen::VectorXi;
using VV3i = std::vector<V3i, Eigen::aligned_allocator<V3i>>;

/* pcl: using type */
using PointType = pcl::PointXYZI;
using PointCloudType = pcl::PointCloud<PointType>;
using CloudPtr = PointCloudType::Ptr;

/* eigen point_cloud: using type */
const M4 cov4 = M4::Identity() * 0.1;
/**
 * @brief 保留四维点和协方差的基础几何容器。
 *
 * @par 核心 API / 数据
 * point 为四维向量，cov 为 4x4 矩阵，默认协方差来自 cov4。
 *
 * @par 职责与约定
 * 采用 Eigen 对齐分配，PointsCov 提供配套容器。
 * 当前点到面前端使用 PointXYZI，概率点协方差路径的使用由调用方显式组织。
 *
 * @par 使用示例
 * @code{.cpp}
 * BASIC::PointCov point;
 * point.point.head<3>() = BASIC::V3(1, 2, 3);
 * @endcode
 */
struct EIGEN_ALIGN32 PointCov {
  V4 point = V4::Zero();
  M4 cov = cov4;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

using PointsCov = std::vector<PointCov, Eigen::aligned_allocator<PointCov>>;

}  // namespace BASIC
#endif
