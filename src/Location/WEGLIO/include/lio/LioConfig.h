#pragma once

#include <filesystem>
#include <string>

#include "lio/AdaptiveVoxelFilter.h"
#include "lio/ESKF.h"

namespace weg_lio {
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
 * weg_lio::SensorConfig sensor;
 * sensor.filter_rate = 3;
 * sensor.gravity = 9.81;
 * @endcode
 */
struct SensorConfig {
  // ==================== 核心成员 ====================
  // 雷达读取器类型编号，对应 LID_TYPE 枚举
  int lidar_type = 1;
  // 不支持 Ouster 固定纳秒语义的雷达点时间单位：0=秒、1=毫秒、2=微秒、3=纳秒
  int timestamp_unit = 0;
  // 点云抽稀步长，每隔 filter_rate 个原始点取一个
  int filter_rate = 1;
  // 最近有效距离的平方，单位 m²
  double blind_squared = 0.0;
  // 最远有效距离的平方，单位 m²
  double max_range_squared = 10000.0;
  // 当地重力模长，单位 m/s²
  double gravity = ESKF::kDefaultGravity;
  // Ouster 消息头时间是否为扫描结束时刻
  bool ouster_stamp_at_end = false;
  // Ouster 单次扫描周期，单位秒，用于把结束时刻换算为起始时刻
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
  // ==================== 核心成员 ====================
  // LiDAR 到 IMU 的外参 T_I_L，用于把雷达系点变换到 IMU 系
  BASIC::SE3 imu_from_lidar;
  // 历史机器人参数：odom→robot 外参（旋转按 RPY 转置存储），用于高频机器人位姿
  BASIC::SE3 odom_from_robot;
  // 机器人偏航旋转，静止初始化和参考系对齐时使用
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
 * weg_lio::DownsampleConfig sampling;
 * sampling.adaptive = true;
 * sampling.voxel_size_m = .25f;
 * @endcode
 */
struct DownsampleConfig {
  // ==================== 核心成员 ====================
  // true 使用自适应采样器，false 使用固定体素采样
  bool adaptive = false;
  // 固定采样体素边长，或自适应控制器的初始体素边长，单位米
  float voxel_size_m = 0.2f;
  // 自适应采样的窗口、点数目标、增益和尺度边界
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
 * weg_lio::DalioConfig selection;
 * selection.enabled = true;
 * selection.batch_size = 256;
 * @endcode
 */
struct DalioConfig {
  // ==================== 核心成员 ====================
  // 是否启用 DALIO 分批选择、弱方向抑制及投影观测路径
  bool enabled = false;
  // 每批处理的候选点数
  int batch_size = 256;
  // 密集回退候选池允许的最大采样点数
  int dense_max_points = 8000;
  // 6 维几何信息矩阵最小特征值的门限
  double min_eigenvalue = 20.0;
  // Fraction of remaining variance removed in the previous weak subspace.
  bool monitor_gain = false;
  bool stop_on_plateau = false;
  double min_gain = 0.02;
  int patience = 2;
  int min_batches = 3;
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
 * weg_lio::LocalMapConfig map;
 * map.resolution_m = .5f;
 * map.capacity = 2000000;
 * @endcode
 */
struct LocalMapConfig {
  // ==================== 核心成员 ====================
  // 根体素容量上限
  std::size_t capacity = 1000000;
  // 根体素边长，单位米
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
 * weg_lio::OutputConfig output;
 * output.map = true;
 * output.publish_step = 1;
 * @endcode
 */
struct OutputConfig {
  // ==================== 核心成员 ====================
  // 是否向 /mavros/vision_pose/pose 输出机器人视觉位姿
  bool robot = false;
  // 是否发布 world 系扫描点云
  bool map = false;
  // 发布扫描时是否使用完整去畸变点云，而非估计采样点云
  bool dense = false;
  // world 系扫描发布步长，每累计该数量的扫描发布一次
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
 * weg_lio::MapRecorderConfig recording;
 * recording.enabled = true;
 * recording.directory = "/tmp/lio-map";
 * recording.filename = "map.pcd";
 * @endcode
 */
struct MapRecorderConfig {
  // ==================== 核心成员 ====================
  // 是否启用磁盘地图记录
  bool enabled = false;
  // 记录时选择 mapping 点云并控制正间隔最终地图的体素滤波
  bool filter = false;
  // 最终地图输出目录；ROS 加载器会把相对路径解析到包根目录
  std::filesystem::path directory;
  // 最终地图文件名
  std::string filename = "default";
  // 最终地图体素滤波的边长，单位米
  float voxel_size_m = 0.5f;
  // 正数：每累计该数量的有效扫描写一个分片；负数：仅在内存累计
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
 * weg_lio::LioConfig config;
 * config.filter.num_iterations_ = 4;
 * config.validate();
 * weg_lio::LioFrontend frontend(config);
 * @endcode
 */
struct LioConfig {
  // ==================== 核心成员 ====================
  // 传感器读取器与量程/时间约定
  SensorConfig sensor;
  // LiDAR/IMU 及历史机器人外参
  ExtrinsicConfig extrinsic;
  // ESKF 迭代终止条件与 IMU 噪声参数
  ESKF::Options filter;
  // 固定/自适应扫描降采样配置
  DownsampleConfig downsample;
  // DALIO 实验观测路径配置
  DalioConfig dalio;
  // 局部体素地图尺寸与容量
  LocalMapConfig local_map;
  // 常规位姿、扫描与辅助输出选项
  OutputConfig output;
  // 地图记录与最终保存选项
  MapRecorderConfig recorder;
  // IMU 输入话题名
  std::string imu_topic = "/imu";
  // LiDAR 输入话题名
  std::string lidar_topic = "/lidar";
  // 是否开启前端各阶段耗时统计
  bool timing = false;
  // 重定位进入 World 阶段后是否继续向参考地图插入当前帧
  bool update_reference_map = false;

  // ==================== 核心 API ====================
  /*! 校验全部配置的范围、外参数值、采样器参数和保存约束。
   * @throws std::invalid_argument 任一参数无效时抛出，错误信息包含参数名
   * @note ROSWrapper 加载参数后、LioFrontend 构造时都会调用；配置对象自身不修正输入。
   */
  void validate() const;
};
}  // namespace weg_lio
