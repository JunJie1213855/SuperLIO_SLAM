#include "lio/weg_lio_reloc.h"

#include <pcl/common/transforms.h>
#include <pcl/filters/filter.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <stdexcept>

#include "rpgo/core/CoarseRegistration.hpp"

using namespace BASIC;
namespace weg_lio {
using namespace weg_lio;

namespace {
// Highlight decision fields only; leave numeric diagnostics in the terminal's normal color.
std::string decisionText(bool accepted, std::string_view text) {
  return std::string(accepted ? "\033[32m" : "\033[31m") + std::string(text) + "\033[0m";
}
}  // namespace

WEGLIORelocation::WEGLIORelocation(ROSWrapper::Ptr adapter) : runtime_(std::move(adapter)) {
  init();
}

WEGLIORelocation::~WEGLIORelocation() {
  stopping_ = true;
  registration_cv_.notify_all();
  if (registration_thread_.joinable())
    registration_thread_.join();
}

void WEGLIORelocation::setStatus(std::string_view status) {
  if (status_ == status)
    return;
  status_ = std::string(status);
  std_msgs::msg::String msg;
  msg.data = status_;
  status_pub_->publish(msg);
  const auto display = status == "WORLD_MAP_TRACKING" ? decisionText(true, status) : status_;
  RCLCPP_INFO(runtime_.adapter()->get_logger(), "Relocation state: %s", display.c_str());
}

void WEGLIORelocation::init() {
  // 阅读主线：init 加载参考地图 -> process 局部 LIO -> enqueueRegistration 冻结快照
  // -> registrationWorker 求 T_W_S -> commitRegistration 验证并接管最新 ESKF 状态。
  auto& node = *runtime_.adapter();
  debug_snapshot_dir_ = node.declare_parameter<std::string>("relocation.debug_snapshot_dir", "");
  auto positive = [&](std::string_view key, double value) {
    const auto result = node.declare_parameter<double>(std::string(key), value);
    if (!std::isfinite(result) || result <= 0)
      throw std::invalid_argument(std::string(key) + " must be finite and positive");
    return result;
  };
  auto integer = [&](std::string_view key, int value, int low, int high) {
    const auto result = node.declare_parameter<int>(std::string(key), value);
    if (result < low || result > high)
      throw std::invalid_argument(std::string(key) + " is outside its supported range");
    return result;
  };
  registration_min_frames_ = integer("relocation.registration_min_frames", 5, 1, 100000);
  window_size_ = integer("window_size", 20, 1, 1000);
  local_window_.emplace(rpgo::SubmapLimits{window_size_, 0.0, 0.0});
  imu_initialization_mode_ =
      node.declare_parameter<std::string>("relocation.imu_initialization_mode", "imu_orientation");
  if (imu_initialization_mode_ != "stationary" && imu_initialization_mode_ != "imu_orientation" &&
      imu_initialization_mode_ != "dynamic")
    throw std::invalid_argument(
        "relocation.imu_initialization_mode must be stationary, imu_orientation or dynamic");
  dynamic_initialization_.min_duration = positive("relocation.dynamic_init_duration_s", 3.0);
  dynamic_initialization_.min_frames = integer("relocation.dynamic_init_min_frames", 12, 6, 80);
  dynamic_initialization_.voxel = positive("relocation.dynamic_init_voxel_m", .5);
  if (dynamic_initialization_.min_duration > 8.0)
    throw std::invalid_argument("dynamic_init_duration_s must be <= 8 seconds");
  auto vector_parameter = [&](std::string_view name) {
    const auto values =
        node.declare_parameter<std::vector<double>>(std::string(name), {0.0, 0.0, 0.0});
    if (values.size() != 3 ||
        !std::all_of(values.begin(), values.end(), [](double x) { return std::isfinite(x); }))
      throw std::invalid_argument(std::string(name) + " must contain three finite numbers");
    return V3(values[0], values[1], values[2]);
  };
  initial_gyro_bias_ = vector_parameter("relocation.initial_gyro_bias_rad_s");
  initial_accel_bias_ = vector_parameter("relocation.initial_accel_bias_m_s2");
  initial_velocity_ = vector_parameter("relocation.initial_velocity_local_m_s");
  for (const auto& [name, value] : node.get_node_parameters_interface()->get_parameter_overrides())
    if (name.rfind("relocation.window_", 0) == 0 || name.rfind("relocation.keyframe_", 0) == 0)
      RCLCPP_WARN(node.get_logger(),
                  "%s is obsolete; use window_size to bound the fixed-local-frame map",
                  name.c_str());
  imu_samples_ = integer("relocation.imu_init_samples", 50, 20, 10000);
  init_duration_ = positive("relocation.imu_init_duration_s", .3);
  max_gyro_ = positive("relocation.imu_max_gyro_rad_s", .15);
  max_gyro_std_ = positive("relocation.imu_max_gyro_std", .02);
  max_accel_std_ = positive("relocation.imu_max_accel_std", .15);
  min_plane_points_ = integer("relocation.local_min_plane_points", 30, 6, 20000);
  registration_interval_ = positive("relocation.registration_interval_s", 1.0);
  gravity_angle_ = positive("relocation.max_gravity_angle_deg", 10.0);
  if (gravity_angle_ > 180)
    throw std::invalid_argument("gravity angle must be <=180 degrees");
  const auto position_sigma = positive("relocation.registration_position_sigma_m", .2);
  const auto rotation_sigma =
      positive("relocation.registration_rotation_sigma_deg", 2.0) * M_PI / 180.0;
  position_variance_ = position_sigma * position_sigma;
  rotation_variance_ = rotation_sigma * rotation_sigma;
  // 设置
  auto& s = settings_;
  s.coarse_registration_method =
      node.declare_parameter<std::string>("coarse_registration_method", "kiss_matcher");
  if (s.coarse_registration_method != "kiss_matcher")
    throw std::invalid_argument("Relocation coarse_registration_method must be kiss_matcher");
  s.kiss_matcher_voxel = positive("kiss_matcher_voxel_size_m", .5);
  s.kiss_matcher_max_correspondences = integer("kiss_matcher_max_correspondences", 1000, 3, 10000);
  s.algorithm = node.declare_parameter<std::string>("registration_algorithm", "gicp");
  s.device = node.declare_parameter<std::string>("registration_device", "cpu");
  s.num_threads = integer("registration_num_threads", 4, 1, 256);
  s.voxel_resolution = positive("registration_voxel_resolution_m", 1.0);
  s.transformation_epsilon = positive("gicp_transformation_epsilon_m", 5e-4);
  s.rotation_epsilon = positive("gicp_rotation_epsilon", 2e-3);
  s.voxel = positive("registration_voxel_size_m", .3);
  s.min_points = integer("registration_min_points", 100, 30, 100000);
  // 0 keeps every voxel-filtered point. Positive limits sample the complete
  // spatial map, never truncate its history to a recent scan window.
  s.max_source = integer("registration_max_source_points", 0, 0, 10000000);
  s.max_target = integer("registration_max_target_points", 50000, 0, 10000000);
  s.coarse_radius = positive("coarse_residual_threshold_m", .6);
  s.coarse_min_inliers = integer("coarse_min_inliers", 6, 3, 500);
  s.coarse_min_ratio = positive("coarse_min_inlier_ratio", .01);
  s.coarse_max_rmse = positive("coarse_max_inlier_rmse_m", .4);
  s.max_iterations = integer("gicp_max_iterations", 40, 1, 200);
  s.covariance_neighbors = integer("gicp_correspondence_randomness", 20, 4, 100);
  s.correspondence_distance = positive("gicp_max_correspondence_distance_m", 2.0);
  s.quality_radius = positive("quality_nn_radius_m", 1.0);
  s.min_overlap = positive("quality_min_source_overlap", .8);
  s.min_current_overlap = positive("quality_min_current_frame_overlap", .8);
  s.min_inliers = integer("quality_min_inlier_count", 100, 3, 100000);
  s.max_mse = positive("quality_max_inlier_mse_m2", .1);
  s.min_information_ratio = positive("quality_min_information_ratio", 1e-5);
  s.max_translation = positive("quality_max_refinement_translation_m", 5.0);
  s.max_rotation_deg = positive("quality_max_refinement_rotation_deg", 20.0);
  // ros
  rclcpp::PublisherOptions status_options;
  status_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  status_pub_ = node.create_publisher<std_msgs::msg::String>(
      "/lio/relocation/status", rclcpp::QoS(1).reliable().transient_local(), status_options);
  rpgo::validateRegistrationSettings(s);
  visualize_local_map_ = node.declare_parameter<bool>("relocation.visualize_local_map", true);
  local_map_preview_interval_ = positive("relocation.local_map_visualization_interval_s", 0.5);
  local_map_preview_max_points_ =
      integer("relocation.local_map_visualization_max_points", 50000, 100, 1000000);
  local_map_preview_pub_ = node.create_publisher<visualization_msgs::msg::Marker>(
      "/lio/relocation/local_map_preview", rclcpp::QoS(2).reliable().transient_local(),
      status_options);
  setStatus("LOAD_REFERENCE_MAP");
  std::string map_path = node.declare_parameter<std::string>("relocation.map_path", "");
  if (map_path.empty())
    map_path = config().recorder.directory.string() + "/" + config().recorder.filename;
  if (!debug_snapshot_dir_.empty() &&
      std::filesystem::weakly_canonical(std::filesystem::path(debug_snapshot_dir_) /
                                        "source.pcd") ==
          std::filesystem::weakly_canonical(map_path))
    throw std::invalid_argument("Debug snapshot source.pcd must not overwrite the reference map");
  const auto configured_session =
      node.declare_parameter<std::string>("relocation.reference_session", "");
  const auto session_path = configured_session.empty()
                                ? std::filesystem::path(map_path).parent_path() / "session"
                                : std::filesystem::path(configured_session);
  if (!std::filesystem::is_regular_file(session_path / "session.yaml"))
    throw std::runtime_error("Relocation requires a matching RPGO Session at " +
                             session_path.string() +
                             "; set reference_session to the Session directory");
  session_candidates_ = integer("relocation.session_candidates", 4, 1, 20);
  session_crop_radius_ = positive("relocation.session_crop_radius_m", 45.0);
  reference_session_ = std::make_unique<RelocationSession>(session_path);
  RCLCPP_INFO(node.get_logger(), "Relocation SOLiD index loaded: %zu keyframes, %s",
              reference_session_->size(), session_path.c_str());
  reference_cloud_.reset(new PointCloudType);
  if (pcl::io::loadPCDFile<PointType>(map_path, *reference_cloud_) < 0)
    throw std::runtime_error("Cannot load relocation reference map: " + map_path);
  const auto loaded_points = reference_cloud_->size();
  const auto reference_voxel =
      node.declare_parameter<double>("relocation.reference_map_voxel_size_m", s.voxel);
  // 导入时统一过滤，显示、参考地图查询和后台配准共用该点云，不修改磁盘原始 PCD。
  reference_cloud_ = weg_lio::prepareRelocationReference(reference_cloud_, reference_voxel);
  VV3 points;
  points.reserve(reference_cloud_->size());
  for (const auto& p : *reference_cloud_) points.push_back(p.getVector3fMap());
  if (points.size() < static_cast<std::size_t>(s.min_points))
    throw std::runtime_error("Relocation reference map is empty/sparse");
  reference_ivox_.reset(new OctVoxMapType(
      OctVoxMapType::Options{config().local_map.resolution_m, config().local_map.capacity}));
  reference_ivox_->insert(points);
  reference_tree_.setInputCloud(reference_cloud_);
  // 局部地图与先验地图并存：未定位时 Observe() 只查询局部地图，成功后再切换 ivox_。
  local_ivox_ = frontend().map();
  visualize_reference_before_alignment_ =
      node.declare_parameter<bool>("relocation.visualize_reference_before_alignment", false);
  if (visualize_reference_before_alignment_)
    runtime_.adapter()->set_global_map(reference_cloud_);

  setStatus(imu_initialization_mode_ == "dynamic"
                ? "DYNAMIC_INITIALIZING"
                : (imu_initialization_mode_ == "imu_orientation" ? "WAITING_FOR_IMU_ORIENTATION"
                                                                 : "WAITING_FOR_STATIONARY_IMU"));
  RCLCPP_INFO(node.get_logger(), "Relocation reference loaded: %zu -> %zu points, voxel=%.3f m, %s",
              loaded_points, points.size(), reference_voxel, map_path.c_str());
  RCLCPP_INFO(node.get_logger(),
              "Relocation coarse profile: method=kiss_matcher voxel=%.2f m correspondences<=%d",
              s.kiss_matcher_voxel, s.kiss_matcher_max_correspondences);
  // Start last: constructor failures must not destroy a joinable thread.
  registration_thread_ = std::thread(&WEGLIORelocation::registrationWorker, this);
}

bool WEGLIORelocation::initializeLocal() {
  M3 rotation;
  V3 gyro_bias = initial_gyro_bias_, accel_bias = initial_accel_bias_;
  V3 velocity = initial_velocity_;
  float imu_scale = 1.0f;
  IMUData seed;
  if (imu_initialization_mode_ == "dynamic") {
    const auto result = dynamic_initialization_.add(
        frontend().measurements(),
        Eigen::Isometry3d(config().extrinsic.imu_from_lidar.matrix().cast<double>()),
        config().sensor.gravity, initial_accel_bias_.cast<double>());
    RCLCPP_INFO_THROTTLE(runtime_.adapter()->get_logger(), *runtime_.adapter()->get_clock(), 2000,
                         "Dynamic initialization: frames=%zu stage=%s position_rms=%.4f "
                         "velocity_rms=%.4f rotation_rms=%.4f",
                         dynamic_initialization_.frames(), result.reason.c_str(),
                         result.position_rms, result.velocity_rms, result.rotation_rms);
    if (!result.ready)
      return false;
    rotation = result.rotation.cast<float>();
    gyro_bias = result.gyro_bias.cast<float>();
    accel_bias = result.accel_bias.cast<float>();
    velocity = result.velocity.cast<float>();
    seed = frontend().measurements().imu.back();
    RCLCPP_INFO(runtime_.adapter()->get_logger(),
                "Dynamic initialization accepted: speed=%.3f gyro_bias=%.5f accel_bias=%.4f (0.3 "
                "m/s2 accel-bias prior)",
                velocity.norm(), gyro_bias.norm(), accel_bias.norm());
  } else if (imu_initialization_mode_ == "imu_orientation") {
    const auto found =
        std::find_if(frontend().measurements().imu.rbegin(), frontend().measurements().imu.rend(),
                     [&](const IMUData& imu) {
                       return imu.orientation && imu.acc.allFinite() && imu.gyr.allFinite() &&
                              imu.secs <= frontend().measurements().lidar.end_time &&
                              frontend().measurements().lidar.end_time - imu.secs <= 0.1;
                     });
    if (found == frontend().measurements().imu.rend()) {
      RCLCPP_WARN_THROTTLE(
          runtime_.adapter()->get_logger(), *runtime_.adapter()->get_clock(), 5000,
          "Relocation waiting for a valid IMU orientation within 0.1 s of the scan");
      return false;
    }
    seed = *found;
    rotation = seed.orientation->toRotationMatrix();
  } else {
    // 样本数、持续时间和 IMU 波动共同把关；仅样本充足不能证明适合做静止初始化。
    for (const auto& imu : frontend().measurements().imu) {
      if (!imu.acc.allFinite() || !imu.gyr.allFinite() || imu.gyr.norm() > max_gyro_) {
        initialization_imu_.clear();
        continue;
      }
      initialization_imu_.push_back(imu);
    }
    // 剔除过多的 imu 采样数据
    while (initialization_imu_.size() > std::max<std::size_t>(imu_samples_ * 4, 1000))
      initialization_imu_.pop_front();
    RCLCPP_INFO_THROTTLE(runtime_.adapter()->get_logger(), *runtime_.adapter()->get_clock(), 5000,
                         "Relocation IMU initialization: samples=%zu scan_points=%zu",
                         initialization_imu_.size(), frontend().measurements().lidar.pc->size());
    // 防止过少的 imu 采样数据
    if (initialization_imu_.size() < imu_samples_ ||
        initialization_imu_.back().secs - initialization_imu_.front().secs < init_duration_)
      return false;
    // 均值
    V3 mean_acc = V3::Zero(), mean_gyro = V3::Zero(), acc_square = V3::Zero(),
       gyro_square = V3::Zero();
    for (const auto& imu : initialization_imu_) {
      mean_acc += imu.acc;
      mean_gyro += imu.gyr;
      acc_square += imu.acc.cwiseProduct(imu.acc);
      gyro_square += imu.gyr.cwiseProduct(imu.gyr);
    }
    const float n = initialization_imu_.size();
    // 均值
    mean_acc /= n;
    mean_gyro /= n;
    // 三轴方差之和开方是整体波动尺度，用来排除明显运动；不参与后续配准评分。
    const float acc_std = (acc_square / n - mean_acc.cwiseProduct(mean_acc)).cwiseMax(0).sum();
    const float gyro_std = (gyro_square / n - mean_gyro.cwiseProduct(mean_gyro)).cwiseMax(0).sum();
    if (std::sqrt(acc_std) > max_accel_std_ || std::sqrt(gyro_std) > max_gyro_std_ ||
        mean_acc.norm() < 1e-3) {
      initialization_imu_.clear();
      return false;
    }
    // 将静止比力方向对齐到 S 系 +Z，得到重力对齐姿态；此时仍不知道 S 相对 W 的位置和偏航。
    rotation = Quat::FromTwoVectors(mean_acc, V3::UnitZ()).toRotationMatrix();
    gyro_bias = mean_gyro;
    accel_bias.setZero();
    velocity.setZero();
    imu_scale = config().sensor.gravity / mean_acc.norm();
    seed = initialization_imu_.back();
  }
  ESKF::Options options;
  options.gyro_var_ = config().filter.gyro_var_;
  options.acce_var_ = config().filter.acce_var_;
  options.bias_gyro_var_ = config().filter.bias_gyro_var_;
  options.bias_acce_var_ = config().filter.bias_acce_var_;
  options.num_iterations_ = config().filter.num_iterations_;
  options.quit_eps_ = config().filter.quit_eps_;

  // kf 初始化
  frontend().filter().SetInitialConditions(options, gyro_bias, accel_bias, imu_scale,
                                           V3(0, 0, -config().sensor.gravity),
                                           config().sensor.gravity);

  // 设置初始预测
  frontend().filter().InitializePrediction(
      SysState(frontend().measurements().lidar.end_time, SO3(rotation), V3::Zero(), velocity,
               gyro_bias, accel_bias),
      seed);
  RCLCPP_INFO(runtime_.adapter()->get_logger(), "Relocation initialized: mode=%s",
              imu_initialization_mode_.c_str());
  frontend().frame().deskewed->clear();

  // The first scan seeds the local map. Subsequent scans use propagation and deskew.
  if (imu_initialization_mode_ == "dynamic")
    *frontend().frame().deskewed = *dynamic_initialization_.bodyCloud();
  else
    for (const auto& p : *frontend().measurements().lidar.pc) {
      const V3 body = config().extrinsic.imu_from_lidar * V3(p.x, p.y, p.z);
      PointType out;
      out.getVector3fMap() = body;
      out.intensity = p.intensity;
      frontend().frame().deskewed->push_back(out);
    }

  // 降采样 -> pd 控制采样密度
  frontend().downsample();
  runtime_.reportDownsample();

  // 扫描限制
  limitScan();

  // 设置剩下的数据和状态
  if (frontend().frame().estimation->size() < static_cast<std::size_t>(min_plane_points_)) {
    frontend().filter().setPredictionEnabled(false);
    return false;
  }
  appendLocalFrame();
  // 系统初始位姿
  // 状态变化
  stage_ = Stage::Local;
  tracking_good_ = true;
  ++local_frame_count_;
  initialization_imu_.clear();
  setStatus("LOCAL_TRACKING");
  publishOutput();
  return true;
}

void WEGLIORelocation::limitScan() {
  frontend().limitEstimationPoints(20000);
}

void WEGLIORelocation::appendLocalFrame() {
  // Each cloud is frozen in its own IMU frame with the matching T_S_I.
  // Eviction changes map contents, while S and the filter state stay continuous.
  const bool evicted = local_window_->entries().size() == static_cast<std::size_t>(window_size_);
  const auto pose = Eigen::Isometry3d(frontend().filter().GetSE3().matrix().cast<double>());
  CloudPtr frozen(new PointCloudType(*frontend().frame().mapping));
  local_window_->append(
      {local_frame_count_, frontend().measurements().lidar.end_time, pose, frozen, 0.0});
  if (evicted)
    local_ivox_->clear();
  const auto& entries = local_window_->entries();
  const std::size_t first = evicted ? 0 : entries.size() - 1;
  for (std::size_t i = first; i < entries.size(); ++i) {
    const auto& entry = entries[i];
    const M3 rotation = entry.odom_pose.rotation().cast<float>();
    const V3 translation = entry.odom_pose.translation().cast<float>();
    VV3 points;
    points.reserve(entry.cloud->size());
    for (const auto& point : *entry.cloud)
      points.push_back(rotation * point.getVector3fMap() + translation);
    local_ivox_->insert(points);
  }
}

void WEGLIORelocation::enqueueRegistration() {
  // 按成功跟踪总帧数和传感器时间节流，快照只包含最近 window_size 帧。
  if (local_frame_count_ < static_cast<std::size_t>(registration_min_frames_) ||
      (last_task_time_ >= 0 &&
       frontend().measurements().lidar.end_time - last_task_time_ < registration_interval_))
    return;
  RegistrationTask pending;
  auto& task = pending.snapshot;
  task.generation = generation_;
  task.stamp = frontend().measurements().lidar.end_time;
  task.frame_count = local_window_->entries().size();

  // 冻结同一时刻的地图、扫描和 T_S_IM，防止后台把新位姿误配给旧扫描。
  task.local_from_current =
      Eigen::Isometry3d(frontend().filter().GetSE3().matrix().cast<double>());  // 当前时刻的位姿
  task.current_cloud.reset(
      new PointCloudType(*frontend().frame().estimation));  // 当前时刻的点云地图
  // The sensor callback owns local_ivox_. Freeze the window's retained S-frame
  // map here; the registration worker never reads a map being updated by LIO.

  // 从当前局部坐标系下 voxelmap 中，提取对应的局部坐标系点云地图 local_map
  std::vector<float> xyz;
  local_ivox_->getMap(xyz);
  CloudPtr local_map(new PointCloudType);
  local_map->reserve(xyz.size() / 3);
  for (std::size_t i = 0; i + 2 < xyz.size(); i += 3) {
    PointType point;
    point.x = xyz[i];
    point.y = xyz[i + 1];
    point.z = xyz[i + 2];
    point.intensity = 0;  // OctVoxMap stores geometry only; FPFH/GICP use XYZ.
    local_map->push_back(point);
  }

  // 设置局部坐标系地图和参考帧
  task.local_map = local_map;         // 局部坐标系地图
  task.reference = reference_cloud_;  // 参考帧的先验地图
  task.local_gravity = frontend().filter().GetGravity().cast<double>();

  pending.descriptor_scan.reset(new PointCloudType(*frontend().frame().deskewed));
  // 并行提交任务
  {
    std::lock_guard<std::mutex> lock(registration_mutex_);
    // 替换尚未运行的旧快照；正在求解的快照保持不变，前端继续累积地图和估计位姿。
    pending_task_ =
        std::move(pending);  // Latest pending map wins; running solver is not interrupted.
  }
  last_task_time_ = frontend().measurements().lidar.end_time;
  registration_cv_.notify_one();
}

// 配准重定位线程
void WEGLIORelocation::registrationWorker() {
  // 后台只读不可变快照并产出结果；不直接访问/修改 ESKF 或前端局部地图。
  // 求解时不持 registration_mutex_，让前端继续投递和取回结果。
  while (!stopping_) {
    RegistrationTask pending;
    {
      // 接收任务并且执行配准任务
      std::unique_lock<std::mutex> lock(registration_mutex_);
      registration_cv_.wait(lock, [this] { return stopping_ || pending_task_.has_value(); });
      if (stopping_)
        return;
      pending = std::move(*pending_task_);
      pending_task_.reset();
    }
    auto& task = pending.snapshot;
    const auto started = std::chrono::steady_clock::now();
    RelocationResult result;
    if (!debug_snapshot_dir_.empty()) {
      // Optional, bounded on-disk reproduction of the ACTUAL online input.
      // One worker overwrites the latest pair; no per-frame bag recording.
      try {
        const auto directory = std::filesystem::path(debug_snapshot_dir_);
        std::filesystem::create_directories(directory);
        const auto temporary = directory / ".source.tmp.pcd";
        if (pcl::io::savePCDFileBinary(temporary.string(), *task.local_map) < 0)
          throw std::runtime_error("Cannot write source.pcd");
        std::filesystem::rename(temporary, directory / "source.pcd");
        std::ofstream metadata(directory / ".snapshot.tmp.json");
        metadata.exceptions(std::ios::failbit | std::ios::badbit);
        metadata << std::setprecision(17) << "{\"stamp\":" << task.stamp
                 << ",\"frames\":" << task.frame_count
                 << ",\"map_points\":" << task.local_map->size() << ",\"local_from_current\":[";
        for (int row = 0; row < 4; ++row)
          for (int col = 0; col < 4; ++col)
            metadata << (row || col ? "," : "") << task.local_from_current.matrix()(row, col);
        metadata << "]}\n";
        metadata.close();
        std::filesystem::rename(directory / ".snapshot.tmp.json", directory / "snapshot.json");
      } catch (const std::exception& error) {
        RCLCPP_WARN(runtime_.adapter()->get_logger(), "Cannot export relocation debug snapshot: %s",
                    error.what());
      }
    }
    try {
      const Eigen::Isometry3d body_from_sensor(
          config().extrinsic.imu_from_lidar.matrix().cast<double>());
      pcl::transformPointCloud(*pending.descriptor_scan, *pending.descriptor_scan,
                               body_from_sensor.inverse().matrix().cast<float>().eval());
      const auto candidates = reference_session_->retrieve(
          *pending.descriptor_scan, session_candidates_, session_crop_radius_ * .5);
      result.generation = task.generation;
      result.stamp = task.stamp;
      result.registration.reason = "no_session_candidate";
      for (const auto& candidate : candidates) {
        if (stopping_ || task.generation != generation_)
          break;
        CloudPtr keyframe(new PointCloudType);
        if (pcl::io::loadPCDFile<PointType>(candidate.scan.string(), *keyframe) < 0) {
          RCLCPP_WARN(runtime_.adapter()->get_logger(), "Cannot load relocation candidate: %s",
                      candidate.scan.c_str());
          continue;
        }
        pcl::transformPointCloud(*keyframe, *keyframe,
                                 candidate.world_from_sensor.matrix().cast<float>().eval());
        Eigen::Isometry3d yaw(Eigen::AngleAxisd(candidate.yaw, Eigen::Vector3d::UnitZ()));
        task.world_from_local_guess =
            (candidate.world_from_sensor * yaw * body_from_sensor.inverse() *
             task.local_from_current.inverse())
                .matrix();
        task.coarse_reference = keyframe;
        result = registerRelocation(task, settings_, session_crop_radius_, gravity_angle_);
        const auto& checked = result.registration;
        RCLCPP_INFO(runtime_.adapter()->get_logger(),
                    "Relocation SOLiD candidate: id=%zu similarity=%.4f coarse_ms=%.1f "
                    "fine_ms=%.1f stage=%s",
                    candidate.id, candidate.similarity, checked.coarse_ms, checked.fine_ms,
                    checked.reason.c_str());
        if (checked.accepted)
          break;
      }
    } catch (const std::exception& e) {
      result.generation = task.generation;
      result.stamp = task.stamp;
      result.registration.reason = std::string("exception: ") + e.what();
    }
    const auto& r = result.registration;
    RCLCPP_INFO(
        runtime_.adapter()->get_logger(),
        "Relocation registration %s: generation=%lu stamp=%.6f frames=%zu map_points=%zu "
        "scan_points=%zu coarse=%zu/%zu rmse=%.4f "
        "mse=%.4f overlap=%.3f current_overlap=%.3f stage=%s total_ms=%.1f",
        decisionText(r.accepted, r.accepted ? "accepted" : "rejected").c_str(),
        static_cast<unsigned long>(result.generation), result.stamp, task.frame_count,
        task.local_map->size(), task.current_cloud->size(), r.coarse_inliers, r.pairs,
        r.coarse_rmse, r.mse, r.overlap, r.current_overlap,
        decisionText(r.accepted, r.reason).c_str(),
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started)
            .count());
    std::lock_guard<std::mutex> lock(registration_mutex_);
    // 成功结果需留给前端进行最新扫描复查，不能被稍后返回的失败结果覆盖。
    // A newer rejected task must not overwrite a successful older snapshot
    // before the frontend gets a chance to align it to the latest scan.
    if (!stopping_ &&
        (!pending_result_ || !pending_result_->registration.accepted ||
         result.registration.accepted || pending_result_->generation != result.generation))
      pending_result_ = std::move(result);
  }
}

// 在传感器处理流程中提交配准结果；后台线程不负责切换滤波器状态。
bool WEGLIORelocation::commitRegistration() {
  std::optional<RelocationResult> result;
  {
    // 重置结果
    std::lock_guard<std::mutex> lock(registration_mutex_);
    result = std::move(pending_result_);
    pending_result_.reset();
  }
  // 上一个结果是否有效，无效就返回让循环提交下一次配准
  if (!result || result->generation != generation_ || !result->registration.accepted ||
      !tracking_good_)
    return false;

  // 继续检验位姿转换的数值有效性
  const auto& transform = result->registration.transform;
  if (!validRigidTransform(transform))
    return false;

  // 快照 M 求得 T_W_S 后，直接乘当前 T_S_IN；无需把滤波器退回 M，也不能重置时间戳。
  // 再用最新 N 帧扫描验证，避免“旧地图能对齐，但车辆当前已跟丢”仍被接管。
  // A delayed snapshot must also align the latest moving scan before the handoff.
  const Eigen::Matrix4f current =
      (transform * frontend().filter().GetSE3().matrix().cast<double>()).cast<float>();
  CloudPtr aligned(new PointCloudType);
  pcl::transformPointCloud(*frontend().frame().estimation, *aligned, current);
  std::vector<int> indices(1);
  std::vector<float> distances(1);
  std::size_t inliers = 0;
  double sum = 0;
  for (const auto& p : *aligned) {
    if (reference_tree_.nearestKSearch(p, 1, indices, distances) == 1 &&
        distances[0] <= settings_.quality_radius * settings_.quality_radius) {
      ++inliers;
      sum += distances[0];
    }
  }
  const double overlap = aligned->empty() ? 0 : static_cast<double>(inliers) / aligned->size();
  const double mse = inliers ? sum / inliers : std::numeric_limits<double>::infinity();
  if (inliers < static_cast<std::size_t>(settings_.min_inliers) ||
      overlap <= settings_.min_current_overlap || mse >= settings_.max_mse) {
    const char* reason = inliers < static_cast<std::size_t>(settings_.min_inliers)
                             ? "few_current_inliers"
                         : overlap <= settings_.min_current_overlap ? "low_current_overlap"
                                                                    : "high_inlier_mse";
    RCLCPP_WARN(runtime_.adapter()->get_logger(),
                "Delayed relocation %s at latest scan: inliers=%zu (min %d) mse=%.4f (max %.4f) "
                "overlap=%.3f (min %.3f) stage=%s",
                decisionText(false, "rejected").c_str(), inliers, settings_.min_inliers, mse,
                settings_.max_mse, overlap, settings_.min_current_overlap,
                decisionText(false, reason).c_str());
    return false;
  }
  const SE3 world_from_local(transform.cast<scalar>());
  const double latest_time = frontend().filter().GetTime();
  // 从局部坐标系转换到重定位后的全局坐标系上
  // 一次性完成参考系接管：位姿、速度、重力、协方差以及高频预测缓存一起变换。
  // 偏置保持机体系定义，时间保留最新扫描时刻；具体雅可比见 ESKF::ChangeReferenceFrame。
  frontend().changeReferenceFrame(world_from_local, position_variance_, rotation_variance_);
  frontend().setMap(reference_ivox_);
  local_ivox_.reset();
  local_window_.reset();

  // 设置相关信号
  // ROS 前后均使用 world 标签：此处清空局部 Path 和黄色预览，随后 Output 发布真实 W 系结果。
  runtime_.adapter()->commitRelocationFrame(frontend().filter().GetNavState().timestamp);
  publishLocalMapPreview(true);
  if (!visualize_reference_before_alignment_)
    runtime_.adapter()->set_global_map(reference_cloud_);
  stage_ = Stage::World;
  ++generation_;
  stopping_ = true;
  registration_cv_.notify_all();
  {
    std::lock_guard<std::mutex> lock(registration_mutex_);
    pending_task_.reset();
    pending_result_.reset();
  }
  setStatus("WORLD_MAP_TRACKING");
  RCLCPP_INFO(runtime_.adapter()->get_logger(),
              "\033[32mRelocation succeeded: method=%s\033[0m snapshot=%.6f latest=%.6f "
              "preserved_time=%.6f mse=%.4f overlap=%.3f %s stage=%s",
              settings_.coarse_registration_method.c_str(), result->stamp,
              frontend().measurements().lidar.end_time, latest_time, mse, overlap,
              decisionText(true, "accepted").c_str(),
              decisionText(true, "latest_scan_quality_passed").c_str());
  return true;
}

void WEGLIORelocation::process() {
  // imu 和 lidar 时钟同步
  MeasureGroup measurements;
  if (!runtime_.adapter()->sync_measure(measurements) || stage_ == Stage::Failed)
    return;
  frontend().acceptMeasurements(std::move(measurements));
  if (!std::isfinite(frontend().measurements().lidar.end_time) ||
      frontend().measurements().lidar.end_time <= last_scan_time_) {
    stage_ = Stage::Failed;
    setStatus("ERROR_SENSOR_TIME_ROLLBACK");
    return;
  }
  last_scan_time_ = frontend().measurements().lidar.end_time;

  // 如果当前系统刚启动，那就是初始化局部地图和位姿
  if (stage_ == Stage::Bootstrap) {
    const bool initialized = initializeLocal();
    if (!initialized)
      return;
    return;
  }

  // Local 阶段查询局部地图，World 阶段查询参考地图；共用同一套 IMU 传播与点到面更新。
  frontend().propagateAndDeskew();  // 去畸变
  frontend().downsample();
  runtime_.reportDownsample();  // 降采样
  limitScan();                  // 扫描限制
  frontend().observe(runtime_.diagnosticsWanted());
  runtime_.publishObservationDiagnostics();  // 观测更新
  const auto valid_observations = frontend().observations().workspace().plane_count;
  tracking_good_ = valid_observations >= static_cast<std::size_t>(min_plane_points_) &&
                   frontend().filter().GetSE3().matrix().allFinite();

  if (stage_ == Stage::Local)  // 如果当前是局部建图，就尝试进行重定位
  {
    if (tracking_good_) {
      appendLocalFrame();
      ++local_frame_count_;
      // 没有可提交结果也会返回 false；不等同于“后台刚刚配准失败”。先尝试接管，再投递快照。
      if (!commitRegistration()) {
        enqueueRegistration();  // 启动新的配准
        setStatus("LOCAL_TRACKING");
      }
    } else {
      setStatus("LOCAL_TRACKING_DEGRADED");
    }
  } else if (config().update_reference_map &&
             tracking_good_)  // 如果是全局坐标系建图且跟踪良好，那就更新地图即可
  {
    frontend().updateMap();
  }
  publishOutput();
}

void WEGLIORelocation::publishLocalMapPreview(bool clear) {
  if (!visualize_local_map_)
    return;
  using Marker = visualization_msgs::msg::Marker;
  Marker marker;
  marker.header.frame_id = "world";
  marker.ns = "relocation_local_map_preview";
  marker.id = 0;
  marker.action = clear ? Marker::DELETE : Marker::ADD;
  marker.type = Marker::POINTS;
  marker.pose.orientation.w = 1.0;
  if (!clear) {
    if (stage_ != Stage::Local || !local_ivox_ ||
        local_map_preview_pub_->get_subscription_count() == 0 ||
        (last_local_map_preview_time_ >= 0 &&
         frontend().measurements().lidar.end_time - last_local_map_preview_time_ <
             local_map_preview_interval_))
      return;
    // Match the provisional odometry/scan coordinates shown directly in
    // world. A registration prior must not move only the preview map.
    std::vector<float> xyz;
    local_ivox_->getMap(xyz);
    const std::size_t count = xyz.size() / 3;
    const std::size_t displayed = std::min(count, local_map_preview_max_points_);
    marker.points.reserve(displayed);
    for (std::size_t i = 0; i < displayed; ++i) {
      const auto index = (i * count / displayed) * 3;
      geometry_msgs::msg::Point point;
      point.x = xyz[index];
      point.y = xyz[index + 1];
      point.z = xyz[index + 2];
      marker.points.push_back(point);
    }
    marker.scale.x = marker.scale.y = 0.04;
    marker.color.r = 1.0;
    marker.color.g = 0.8;
    marker.color.b = 0.1;
    marker.color.a = 1.0;
    last_local_map_preview_time_ = frontend().measurements().lidar.end_time;
  }
  // A latched DELETE also clears the preview for RViz subscribers joining
  // after handoff; stopping publication alone would leave the last map visible.
  local_map_preview_pub_->publish(marker);
  marker.id = 1;
  marker.action = Marker::ADD;
  marker.type = Marker::TEXT_VIEW_FACING;
  marker.points.clear();
  const auto position = frontend().filter().GetSE3().t_;
  marker.pose.position.x = position.x();
  marker.pose.position.y = position.y();
  marker.pose.position.z = position.z() + 2.0;
  marker.scale.z = 0.8;
  marker.color.r = clear ? 0.1 : 1.0;
  marker.color.g = clear ? 1.0 : 0.8;
  marker.color.b = 0.1;
  marker.color.a = 1.0;
  marker.text = clear ? "Relocation succeeded: " + settings_.coarse_registration_method
                      : "Local mapping / waiting for relocation";
  local_map_preview_pub_->publish(marker);
}

void WEGLIORelocation::publishOutput() {
  publishLocalMapPreview();
  const auto state = frontend().filter().GetNavState();
  runtime_.adapter()->pub_odom(state);
  if (!config().output.map)
    return;
  CloudPtr transformed(new PointCloudType);
  pcl::transformPointCloud(
      *(config().output.dense ? frontend().frame().deskewed : frontend().frame().estimation),
      *transformed, state.GetSE3().matrix());
  runtime_.adapter()->pub_cloud_world(transformed, state.timestamp);
}
}  // namespace weg_lio
