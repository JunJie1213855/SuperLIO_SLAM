#pragma once

#include <pcl/kdtree/kdtree_flann.h>

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <std_msgs/msg/string.hpp>
#include <thread>
#include <visualization_msgs/msg/marker.hpp>

#include "lio/DynamicInitialization.h"
#include "lio/RelocationRegistration.h"
#include "lio/RelocationSession.h"
#include "super_lio.h"

namespace LI2Sup {
/**
 * @brief 参考地图重定位控制器，通过组合 SuperLIO 复用前端计算、传感器适配和诊断。
 *
 * @par 核心 API / 数据
 * - process()：推进 Bootstrap/Local/World/Failed 状态，维护局部窗口并尝试接管。
 * - initializeLocal()：选择静止、IMU 姿态或动态初始化。
 * - enqueueRegistration()/registrationWorker()：冻结快照并异步检索、粗配准与精配准。
 * - commitRegistration()：检查 generation 和最新扫描质量，重表达状态并切换地图。
 *
 * @par 职责与约定
 * 前台与 IMU 外推在同一传感器互斥组执行；后台只读冻结快照。
 * 队列保留一个运行任务和一个最新待处理任务，旧阶段结果由 generation 排除。
 * 参考系接管始终在前台执行，保持最新传感器时间并更新完整协方差。
 * 析构通知并 join 工作线程；正在运行的底层配准完成后线程才能退出。
 * 回环图优化由独立 RPGO 后端组织，此控制器负责参考地图定位。
 *
 * @par 使用示例
 * @code{.cpp}
 * auto node = std::make_shared<LI2Sup::ROSWrapper>();
 * LI2Sup::SuperLIOReLoc localization(node);
 * localization.process();  // 放在传感器回调组的定时器中
 * @endcode
 */
class SuperLIOReLoc final {
 public:
  // ==================== 核心 API ====================
  /*! 绑定普通建图运行器并初始化参考地图重定位控制器。
   * @param adapter 非空 ROS 适配器，转交给组合的 SuperLIO 运行器
   * @throws std::invalid_argument 参数无效时抛出
   * @throws std::runtime_error 参考地图或 Session 无法加载时抛出
   * @note 构造时加载参考地图、SOLiD 索引与配准配置，并启动后台配准线程。
   */
  explicit SuperLIOReLoc(ROSWrapper::Ptr adapter);
  /*! 停止配准线程并等待正在运行的配准任务结束。 */
  ~SuperLIOReLoc();
  /*! 推进一帧重定位主循环：同步测量、初始化、状态跟踪、配准提交和输出。
   * @note 必须在传感器互斥回调组内调用；Local 阶段先尝试提交旧结果，再投递新快照；
   *       World 阶段按 update_reference_map 决定是否继续入图。
   */
  void process();
  /*! 输出组合运行器记录的帧数和阶段耗时。 */
  void printTimeRecord() { runtime_.printTimeRecord(); }

 private:
  // Bootstrap：加载 IMU 初始姿态；Local：S 系建图并异步配准；World：地图 W 系定位。
  // Failed 用于时间回退等无法安全延续当前会话的错误。
  // ==================== 核心 API ====================
  enum class Stage { Bootstrap, Local, World, Failed };
  /*! 读取重定位参数、加载参考地图/检索 Session、创建发布器并启动工作线程。 */
  void init();
  /*! 根据 stationary、imu_orientation 或 dynamic 模式估计局部初始姿态、速度和零偏。
   * @return 初始化成功并播种首帧局部地图时返回 true；仍在收集证据或点云不足时返回 false
   */
  [[nodiscard]] bool initializeLocal();
  /*! 把当前帧冻结为独立副本并追加到固定 S 系滑动窗口，按窗口内容增量维护 local_ivox_。
   * @note 窗口满后逐出最旧帧并重建局部体素地图，但保持 S 系与滤波器状态连续。
   */
  void appendLocalFrame();
  /*! 按成功帧数和时间间隔节流，深拷贝同刻地图、扫描、位姿并投递最新待处理配准任务。 */
  void enqueueRegistration();
  /*! 后台配准线程：消费快照，检索候选并执行粗配准、精配准，结果交给前台提交。 */
  void registrationWorker();
  /*! 在当前线程验证配准结果的 generation、刚体性和最新扫描重合质量，成功后切换至 W 系。 */
  [[nodiscard]] bool commitRegistration();
  /*! 去重并发布重定位状态字符串到 latched 话题 /lio/relocation/status。 */
  void setStatus(std::string_view status);
  /*! 将当前帧估计点云限制到 20000 点，控制观测计算量。 */
  void limitScan();
  /*! 发布重定位阶段的局部地图预览、里程计和可选的 world 系扫描。 */
  void publishOutput();
  /*! 发布或清除局部地图预览标记，按传感器时间和点数上限限频/抽稀。
   * @param clear 为 true 时发送 latched DELETE 并清除配准接管前的预览
   */
  void publishLocalMapPreview(bool clear = false);

 private:
  // ==================== 内部访问 API ====================
  /*! 返回组合运行器中的数值前端。 */
  LioFrontend& frontend() { return runtime_.frontend(); }
  /*! 返回数值前端持有的只读配置。 */
  const LioConfig& config() const { return runtime_.frontend().config(); }

 private:
  // ==================== 核心成员 ====================
  // 参考地图与局部地图统一使用的前端体素地图类型
  using OctVoxMapType = LocalVoxelMap;
  // 被组合的普通建图运行器，提供前端、诊断、输出和地图记录
  SuperLIO runtime_;
  // 重定位状态机当前阶段
  Stage stage_ = Stage::Bootstrap;
  // 最近一次发布的状态字符串，用于避免重复发布
  std::string status_;
  // 可选的在线快照导出目录，空字符串表示不导出
  std::string debug_snapshot_dir_;
  // 局部 S 系滑动窗口的体素地图，接管参考地图后释放
  OctVoxMapType::Ptr local_ivox_;
  // W 系参考地图的体素索引，接管后作为前端跟踪地图
  OctVoxMapType::Ptr reference_ivox_;
  // 去除无效点并体素采样后的参考点云，W 系，供配准/质量验证/显示共享
  BASIC::CloudPtr reference_cloud_;
  // 基于 reference_cloud_ 的 KD 树，用于最新扫描的最近邻质量检查
  pcl::KdTreeFLANN<BASIC::PointType> reference_tree_;
  // 已校验的粗配准、精配准与几何质量验收参数
  super_lio_slam::RegistrationSettings settings_;
  // stationary 初始化模式收集的平稳 IMU 样本
  std::deque<IMUData> initialization_imu_;
  // IMU 初始化模式：stationary、imu_orientation 或 dynamic
  std::string imu_initialization_mode_ = "imu_orientation";
  // dynamic 模式下用于扫描/IMU 联合对齐的短期观测窗口
  DynamicInitialization dynamic_initialization_;
  // 陀螺仪零偏初值（机体系，rad/s），供 imu_orientation 等非 stationary 初始化使用
  BASIC::V3 initial_gyro_bias_ = BASIC::V3::Zero();
  // 加速度计零偏初值（机体系，m/s²），imu_orientation 直接使用，dynamic 作为先验均值
  BASIC::V3 initial_accel_bias_ = BASIC::V3::Zero();
  // 局部 S 系线速度初值（m/s），供 imu_orientation 初始化使用
  BASIC::V3 initial_velocity_ = BASIC::V3::Zero();
  // stationary 初始化要求的最少 IMU 样本数
  std::size_t imu_samples_ = 50;
  // 首次发送配准快照所需的最少成功跟踪帧数，以及判定跟踪良好的最少平面观测数
  int registration_min_frames_ = 5, min_plane_points_ = 30;
  // stationary 初始化最短观测时长（秒）及陀螺/加速度的平稳性上限
  double init_duration_ = .3, max_gyro_ = .15, max_gyro_std_ = .02, max_accel_std_ = .15;
  // 相邻配准任务的最小传感器时间间隔（秒）及允许的重力方向偏差（度）
  double registration_interval_ = 1.0, gravity_angle_ = 10.0;
  // 参考系接管时额外注入的位置方差（m²）和旋转方差（rad²）
  double position_variance_ = .04, rotation_variance_ = .0012184697;
  // 上一扫描结束时间（检测时间回退）和上一配准任务提交时间
  double last_scan_time_ = -1, last_task_time_ = -1;
  // 最近一次局部跟踪的有效观测与位姿是否满足提交条件
  bool tracking_good_ = false;
  // 坐标系 generation，每次成功接管后递增，用原子变量拒绝过期后台结果
  std::atomic<std::uint64_t> generation_{1};
  // 已成功跟踪并追加到局部窗口的累计帧数，用于首次配准节流
  std::size_t local_frame_count_ = 0;
  // 固定 S 系的有限长度滑动窗口，保存冻结扫描、位姿与时间
  std::optional<rpgo::SubmapWindow> local_window_;
  // 局部窗口和配准快照最多保留的扫描帧数
  int window_size_ = 20;
  // 保护 pending_task_、pending_result_ 的互斥锁
  std::mutex registration_mutex_;
  // 通知配准线程有新任务或需要停止的条件变量
  std::condition_variable registration_cv_;

  // 前台只保留一个最新待处理快照，后台只运行一个任务，避免慢配准积累无限队列。
  /**
   * @brief 前台交给配准线程的拥有独立扫描内容的任务封装。
   *
   * @par 核心 API / 数据
   * - snapshot：S/W 坐标约定、地图、时间及 generation 的不可变配准输入。
   * - descriptor_scan：在快照时刻冻结的完整帧末 IMU 系扫描。
   *
   * @par 职责与约定
   * 由 enqueueRegistration() 深拷贝源扫描后投递；工作线程转换至传感器系做描述子检索。
   * 任务可在前端继续处理后仍保持有效，生命周期由 pending_task_ 或工作线程局部值持有。
   *
   * @par 使用示例
   * @code{.cpp}
   * RegistrationTask task;
   * task.descriptor_scan = std::make_shared<BASIC::PointCloudType>(*frontend().frame().deskewed);
   * @endcode
  */
  struct RegistrationTask {
    // 与快照同一时刻冻结的局部地图、当前扫描、位姿、参考系与 generation
    super_lio_slam::RelocationSnapshot snapshot;
    // 快照时刻深拷贝的完整去畸变扫描，用于转换至传感器系后检索候选
    BASIC::CloudPtr descriptor_scan;
  };
  // 至多一个尚未被后台取走的最新任务；新快照会覆盖旧快照，不打断正在求解的任务
  std::optional<RegistrationTask> pending_task_;
  // 已加载的 SOLiD 地点检索会话索引
  std::unique_ptr<super_lio_slam::RelocationSession> reference_session_;
  // 每轮重定位最多验证的检索候选数
  int session_candidates_ = 4;
  // 围绕粗配准位置裁剪参考地图的半径，单位米
  double session_crop_radius_ = 45.0;
  // 后台写回、等待前台提交的最新结果；成功的旧快照结果不会被后续失败结果覆盖
  std::optional<super_lio_slam::RelocationResult> pending_result_;
  // 配准线程停止标志，析构或完成参考系接管时置位
  std::atomic<bool> stopping_{false};
  // 运行后台候选检索和配准的任务线程
  std::thread registration_thread_;
  // 重定位状态发布器（transient local，QoS 1）
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  // 局部地图预览标记发布器（transient local，QoS 2）
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr local_map_preview_pub_;
  // 是否发布黄色局部地图预览
  bool visualize_local_map_ = true;
  // 是否在配准接管前提前显示参考地图
  bool visualize_reference_before_alignment_ = false;
  // 两次局部地图预览的最小传感器时间间隔，单位秒
  double local_map_preview_interval_ = 0.5;
  // 最近一次发布局部地图预览的传感器时间
  double last_local_map_preview_time_ = -1;
  // 局部地图预览的最大采样点数
  std::size_t local_map_preview_max_points_ = 50000;
};
}  // namespace LI2Sup
