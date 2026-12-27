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
  explicit SuperLIOReLoc(ROSWrapper::Ptr adapter);
  ~SuperLIOReLoc();
  void process();
  void printTimeRecord() { runtime_.printTimeRecord(); }

 private:
  // Bootstrap：加载 IMU 初始姿态；Local：S 系建图并异步配准；World：地图 W 系定位。
  // Failed 用于时间回退等无法安全延续当前会话的错误。
  enum class Stage { Bootstrap, Local, World, Failed };
  void init();
  [[nodiscard]] bool initializeLocal();
  void appendLocalFrame();
  void enqueueRegistration();
  void registrationWorker();
  [[nodiscard]] bool commitRegistration();
  void setStatus(std::string_view status);
  void limitScan();
  void publishOutput();
  void publishLocalMapPreview(bool clear = false);

 private:
  LioFrontend& frontend() { return runtime_.frontend(); }
  const LioConfig& config() const { return runtime_.frontend().config(); }
  using OctVoxMapType = LocalVoxelMap;
  SuperLIO runtime_;
  Stage stage_ = Stage::Bootstrap;  // 状态
  std::string status_;
  std::string debug_snapshot_dir_;
  OctVoxMapType::Ptr local_ivox_, reference_ivox_;  // 当前局部，参考
  BASIC::CloudPtr reference_cloud_;
  pcl::KdTreeFLANN<BASIC::PointType> reference_tree_;
  super_lio_slam::RegistrationSettings settings_;
  std::deque<IMUData> initialization_imu_;
  std::string imu_initialization_mode_ = "imu_orientation";
  DynamicInitialization dynamic_initialization_;
  BASIC::V3 initial_gyro_bias_ = BASIC::V3::Zero();
  BASIC::V3 initial_accel_bias_ = BASIC::V3::Zero();
  BASIC::V3 initial_velocity_ = BASIC::V3::Zero();
  std::size_t imu_samples_ = 50;
  int registration_min_frames_ = 5, min_plane_points_ = 30;
  double init_duration_ = .3, max_gyro_ = .15, max_gyro_std_ = .02, max_accel_std_ = .15;
  double registration_interval_ = 1.0, gravity_angle_ = 10.0;
  double position_variance_ = .04, rotation_variance_ = .0012184697;
  double last_scan_time_ = -1, last_task_time_ = -1;
  bool tracking_good_ = false;
  std::atomic<std::uint64_t> generation_{1};
  std::size_t local_frame_count_ = 0;
  std::optional<rpgo::SubmapWindow> local_window_;
  int window_size_ = 20;
  std::mutex registration_mutex_;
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
    super_lio_slam::RelocationSnapshot snapshot;
    BASIC::CloudPtr descriptor_scan;
  };
  std::optional<RegistrationTask> pending_task_;
  std::unique_ptr<super_lio_slam::RelocationSession> reference_session_;
  int session_candidates_ = 4;
  double session_crop_radius_ = 45.0;
  std::optional<super_lio_slam::RelocationResult> pending_result_;
  std::atomic<bool> stopping_{false};
  std::thread registration_thread_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr local_map_preview_pub_;
  bool visualize_local_map_ = true;
  bool visualize_reference_before_alignment_ = false;
  double local_map_preview_interval_ = 0.5;
  double last_local_map_preview_time_ = -1;
  std::size_t local_map_preview_max_points_ = 50000;
};
}  // namespace LI2Sup
