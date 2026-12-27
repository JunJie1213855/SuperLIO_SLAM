#pragma once

#include <filesystem>
#include <string>

#include "lio/AdaptiveVoxelFilter.h"
#include "lio/ESKF.h"

namespace LI2Sup {
/**
 * @brief 传感器读取和时间解释配置。
 *
 * @par 核心 API / 数据
 * lidar_type 选择读取器；timestamp_unit 定义支持该选项的逐点时间单位。
 * filter_rate 为正整数采样步长；距离边界使用平方米，gravity 使用 m/s²。
 * ouster_stamp_at_end/scan_period_s 描述 Ouster 扫描头时间语义。
 *
 * @par 职责与约定
 * 由 ROS 边界读取后归实例拥有，在 LioConfig::validate() 中统一校验。
 * 运行器启动后保持配置稳定，实际运行状态由对应组件单独保存。
 *
 * @par 使用示例
 * @code{.cpp}
 * LI2Sup::SensorConfig sensor;
 * sensor.filter_rate = 3;
 * sensor.gravity = 9.81;
 * @endcode
 */
struct SensorConfig {
  int lidar_type = 1;
  int timestamp_unit = 0;
  int filter_rate = 1;
  double blind_squared = 0.0;
  double max_range_squared = 10000.0;
  double gravity = ESKF::kDefaultGravity;
  bool ouster_stamp_at_end = false;
  double scan_period_s = 0.1;
};

/**
 * @brief LiDAR 到 IMU 的外参及历史机器人坐标参数。
 *
 * @par 核心 API / 数据
 * imu_from_lidar 是 T_I_L，直接将 LiDAR 点变换到 IMU 系。
 * odom_from_robot 沿用历史参数存储约定：输入 RPY 的转置配原平移，
 * 机器人输出按 predictImu()/pub_odom() 中的既有公式解释；robot_yaw 用于初始化。
 *
 * @par 职责与约定
 * 由 ROS 边界读取后归实例拥有，在 LioConfig::validate() 中统一校验。
 * 运行器启动后保持配置稳定，实际运行状态由对应组件单独保存。
 *
 * @par 使用示例
 * @code{.cpp}
 * const BASIC::V3 point_imu = config.extrinsic.imu_from_lidar * point_lidar;
 * @endcode
 */
struct ExtrinsicConfig {
  BASIC::SE3 imu_from_lidar;
  BASIC::SE3 odom_from_robot;
  BASIC::M3 robot_yaw = BASIC::M3::Identity();
};

/**
 * @brief 扫描降采样模式、初始体素尺度和自适应控制参数。
 *
 * @par 核心 API / 数据
 * adaptive=false 使用固定尺度最近中心点采样；true 使用 AdaptiveVoxelFilter。
 * voxel_size_m 为米；controller 保存自适应窗口、点数目标及尺度边界。
 *
 * @par 职责与约定
 * 由 ROS 边界读取后归实例拥有，在 LioConfig::validate() 中统一校验。
 * 运行器启动后保持配置稳定，实际运行状态由对应组件单独保存。
 *
 * @par 使用示例
 * @code{.cpp}
 * LI2Sup::DownsampleConfig sampling;
 * sampling.adaptive = true;
 * sampling.voxel_size_m = .25f;
 * @endcode
 */
struct DownsampleConfig {
  bool adaptive = false;
  float voxel_size_m = 0.2f;
  AdaptiveVoxelConfig controller;
};

/**
 * @brief DALIO 批次观测选择和弱方向抑制的启动配置。
 *
 * @par 核心 API / 数据
 * enabled 控制实验路径；batch_size 控制逐批选择；dense_max_points 限制密集回退池。
 * min_eigenvalue 为未乘固定残差权重的几何信息门限，须为有限正数。
 *
 * @par 职责与约定
 * 由 ROS 边界读取后归实例拥有，在 LioConfig::validate() 中统一校验。
 * 运行器启动后保持配置稳定，实际运行状态由对应组件单独保存。
 *
 * @par 使用示例
 * @code{.cpp}
 * LI2Sup::DalioConfig selection;
 * selection.enabled = true;
 * selection.batch_size = 256;
 * @endcode
 */
struct DalioConfig {
  bool enabled = false;
  int batch_size = 256;
  int dense_max_points = 8000;
  double min_eigenvalue = 20.0;
};

/**
 * @brief 局部体素地图的根体素尺度和容量上限。
 *
 * @par 核心 API / 数据
 * resolution_m 为正的米制根体素边长；capacity 为正的根体素容量。
 * 参数传给 LocalVoxelMap::Options，自适应扫描采样不改变地图根体素尺度。
 *
 * @par 职责与约定
 * 由 ROS 边界读取后归实例拥有，在 LioConfig::validate() 中统一校验。
 * 运行器启动后保持配置稳定，实际运行状态由对应组件单独保存。
 *
 * @par 使用示例
 * @code{.cpp}
 * LI2Sup::LocalMapConfig map;
 * map.resolution_m = .5f;
 * map.capacity = 2000000;
 * @endcode
 */
struct LocalMapConfig {
  std::size_t capacity = 1000000;
  float resolution_m = 0.5f;
};

/**
 * @brief 常规 ROS 位姿和扫描输出选项。
 *
 * @par 核心 API / 数据
 * robot 控制机器人位姿输出；map 控制 world 系扫描发布；dense 选择完整去畸变扫描。
 * publish_step 为正的发布步长，局部地图订阅触发机制由 ROS 适配器处理。
 *
 * @par 职责与约定
 * 由 ROS 边界读取后归实例拥有，在 LioConfig::validate() 中统一校验。
 * 运行器启动后保持配置稳定，实际运行状态由对应组件单独保存。
 *
 * @par 使用示例
 * @code{.cpp}
 * LI2Sup::OutputConfig output;
 * output.map = true;
 * output.publish_step = 1;
 * @endcode
 */
struct OutputConfig {
  bool robot = false;
  bool map = false;
  bool dense = false;
  int publish_step = 1;
};

/**
 * @brief 单个地图保存会话的拥有存储的路径和写入策略。
 *
 * @par 核心 API / 数据
 * directory/filename 定义最终文件；enabled/filter 控制记录与入图点选择。
 * save_interval>0 使用分片，<0 内存累计；enabled 时零间隔无效。
 * voxel_size_m 控制最终地图采样，filename 是单个文件名。
 *
 * @par 职责与约定
 * 由 ROS 边界读取后归实例拥有，在 LioConfig::validate() 中统一校验。
 * 运行器启动后保持配置稳定，实际运行状态由对应组件单独保存。
 *
 * @par 使用示例
 * @code{.cpp}
 * LI2Sup::MapRecorderConfig recording;
 * recording.enabled = true;
 * recording.directory = "/tmp/lio-map";
 * recording.filename = "map.pcd";
 * @endcode
 */
struct MapRecorderConfig {
  bool enabled = false;
  bool filter = false;
  std::filesystem::path directory;
  std::string filename = "default";
  float voxel_size_m = 0.5f;
  int save_interval = 1;
};

// Loaded once by the ROS boundary. Each runtime owns its own configuration.
/**
 * @brief 前端完整启动配置，集中表达数值、传感器与输出依赖。
 *
 * @par 核心 API / 数据
 * - validate()：检查数值范围、外参、迭代次数、采样与保存参数。
 * - sensor/extrinsic/filter/downsample/dalio/local_map 描述算法配置。
 * - output/recorder/topic/timing 描述运行边界；update_reference_map 控制参考图插入。
 *
 * @par 职责与约定
 * ROSWrapper 读取 YAML，LioFrontend 保存自己的 const 配置副本。
 * 文本和路径拥有存储，临时参数名可用 string_view；跨帧字符串须保持拥有关系。
 * 既有 YAML 键名保留兼容，未生效的历史开关在读取边界接受而不改变算法。
 *
 * @par 使用示例
 * @code{.cpp}
 * LI2Sup::LioConfig config;
 * config.filter.num_iterations_ = 4;
 * config.validate();
 * LI2Sup::LioFrontend frontend(config);
 * @endcode
 */
struct LioConfig {
  SensorConfig sensor;
  ExtrinsicConfig extrinsic;
  ESKF::Options filter;
  DownsampleConfig downsample;
  DalioConfig dalio;
  LocalMapConfig local_map;
  OutputConfig output;
  MapRecorderConfig recorder;
  std::string imu_topic = "/imu";
  std::string lidar_topic = "/lidar";
  bool timing = false;
  bool update_reference_map = false;

  void validate() const;
};
}  // namespace LI2Sup
