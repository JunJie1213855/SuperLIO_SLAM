
#include "ros/ROSWrapper.h"
#include "ros/JetColor.h"

#include <pcl/console/print.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string_view>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"

using namespace BASIC;

namespace weg_lio {
namespace {
LioConfig loadConfig(rclcpp::Node& node) {
  LioConfig config;
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  const auto load = [&]<class T>(std::string_view key, T fallback) {
    return node.declare_parameter<T>(std::string(key), fallback, descriptor);
  };
  config.timing = load("lio.eva.timer", false);
  config.imu_topic = load("lio.ros.imu_topic", std::string("/imu"));
  config.lidar_topic = load("lio.ros.lidar_topic", std::string("/lidar"));
  auto& sensor = config.sensor;
  sensor.lidar_type = load("lio.sensor.lidar_type", 1);
  sensor.timestamp_unit = load("lio.sensor.timestamp_unit", 0);
  sensor.filter_rate = load("lio.sensor.filter_rate", 1);
  const auto blind = load("lio.sensor.blind", 0.0);
  const auto range = load("lio.sensor.maxrange", 100.0);
  if (!std::isfinite(blind) || blind < 0 || !std::isfinite(range) || range <= blind)
    throw std::invalid_argument("lio.sensor.blind/maxrange must define a finite positive range");
  sensor.blind_squared = blind * blind;
  sensor.max_range_squared = range * range;
  sensor.gravity = load("lio.sensor.gravity_norm", ESKF::kDefaultGravity);
  sensor.ouster_stamp_at_end = load("lio.sensor.ouster_stamp_at_end", false);
  sensor.scan_period_s = load("lio.sensor.scan_period", 0.1);
  auto& filter = config.filter;
  filter.num_iterations_ = load("lio.kf.kf_max_iterations", 4);
  filter.quit_eps_ = load("lio.kf.kf_quit_eps", 0.0);
  filter.gyro_var_ = load("lio.sensor.imu_ng", 0.0);
  filter.acce_var_ = load("lio.sensor.imu_na", 0.0);
  filter.bias_gyro_var_ = load("lio.sensor.imu_nbg", 0.0);
  filter.bias_acce_var_ = load("lio.sensor.imu_nba", 0.0);

  const auto lidar =
      load("lio.extrinsic.lidar_imu", std::vector<double>{0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1});
  const auto robot = load("lio.extrinsic.odom_robo", std::vector<double>(6, 0.0));
  const auto valid = [](const auto& values, std::size_t size) {
    return values.size() == size &&
           std::all_of(values.begin(), values.end(), [](double x) { return std::isfinite(x); });
  };
  if (!valid(lidar, 12) || !valid(robot, 6))
    throw std::invalid_argument(
        "lio.extrinsic.lidar_imu requires 12 finite values; odom_robo requires 6");
  BASIC::M3 rotation;
  // Keep the legacy Eigen column-major interpretation of the nine rotation entries.
  for (int column = 0; column < 3; ++column)
    for (int row = 0; row < 3; ++row) rotation(row, column) = lidar[3 + 3 * column + row];
  config.extrinsic.imu_from_lidar = BASIC::SE3(rotation, BASIC::V3(lidar[0], lidar[1], lidar[2]));
  const auto robot_rotation =
      (Eigen::AngleAxisd(robot[5] * M_PI / 180.0, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(robot[4] * M_PI / 180.0, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(robot[3] * M_PI / 180.0, Eigen::Vector3d::UnitX()))
          .toRotationMatrix();
  const BASIC::M3 odom_rotation = robot_rotation.transpose().cast<BASIC::scalar>();
  config.extrinsic.odom_from_robot =
      BASIC::SE3(odom_rotation, BASIC::V3(robot[0], robot[1], robot[2]));
  config.extrinsic.robot_yaw = Eigen::AngleAxisd(robot[5] * M_PI / 180.0, Eigen::Vector3d::UnitZ())
                                   .toRotationMatrix()
                                   .cast<BASIC::scalar>();

  const int capacity = load("lio.hash_map.hash_capacity", 1000000);
  if (capacity <= 0)
    throw std::invalid_argument("lio.hash_map.hash_capacity must be positive");
  config.local_map.capacity = static_cast<std::size_t>(capacity);
  config.local_map.resolution_m = load("lio.hash_map.vox_resolution", 0.5);
  config.downsample.voxel_size_m = load("lio.sensor.voxel_fliter_size", 0.2);
  const auto mode = load("lio.downsample.mode", std::string("fixed"));
  if (mode != "fixed" && mode != "adaptive")
    throw std::invalid_argument("lio.downsample.mode must be fixed or adaptive");
  config.downsample.adaptive = mode == "adaptive";
  auto& adaptive = config.downsample.controller;
  const auto load_adaptive = [&]<class T>(std::string_view name, T& value) {
    value = node.declare_parameter<T>(std::string("lio.downsample.adaptive.") + std::string(name),
                                      value, descriptor);
  };
  load_adaptive("window_size", adaptive.window_size);
  load_adaptive("min_points", adaptive.min_points);
  load_adaptive("max_points", adaptive.max_points);
  load_adaptive("scale_threshold_m", adaptive.scale_threshold_m);
  load_adaptive("setpoint_exponent", adaptive.setpoint_exponent);
  load_adaptive("error_sensitivity", adaptive.error_sensitivity);
  load_adaptive("error_rate_sensitivity", adaptive.error_rate_sensitivity);
  load_adaptive("p_gain_min", adaptive.p_gain_min);
  load_adaptive("p_gain_max", adaptive.p_gain_max);
  load_adaptive("d_gain_min", adaptive.d_gain_min);
  load_adaptive("d_gain_max", adaptive.d_gain_max);
  load_adaptive("min_leaf_size_m", adaptive.min_leaf_size_m);
  load_adaptive("max_leaf_size_m", adaptive.max_leaf_size_m);
  config.dalio.monitor_gain = load("lio.dalio.weak_gain.enable", false);
  config.dalio.stop_on_plateau = load("lio.dalio.weak_gain.early_stop", false);
  config.dalio.min_gain = load("lio.dalio.weak_gain.min_gain", 0.02);
  config.dalio.patience = load("lio.dalio.weak_gain.patience", 2);
  config.dalio.min_batches = load("lio.dalio.weak_gain.min_batches", 3);
  config.dalio.enabled = load("lio.dalio.enable", false);
  config.dalio.batch_size = load("lio.dalio.batch_size", 256);
  config.dalio.dense_max_points = load("lio.dalio.dense_max_points", 8000);
  config.dalio.min_eigenvalue = load("lio.dalio.min_eigenvalue", 20.0);
  config.output.robot = load("lio.output.robot", false);
  config.output.map = load("lio.output.map", false);
  config.output.dense = load("lio.output.dense", false);
  config.output.publish_step = load("lio.output.pub_step", 1);
  auto& recorder = config.recorder;
  recorder.enabled = load("lio.map.save_map", false);
  recorder.filter = load("lio.map.if_filter", false);
  const auto directory = std::filesystem::path(load("lio.map.save_map_dir", std::string("")));
  recorder.directory =
      directory.is_absolute() ? directory : std::filesystem::path(ROOT) / directory;
  recorder.filename = load("lio.map.map_name", std::string("default"));
  recorder.voxel_size_m = load("lio.map.ds_size", 0.5);
  recorder.save_interval = load("lio.map.save_interval", 1);
  config.update_reference_map = load("lio.relocation.update_map", false);

  // Accepted legacy keys have never controlled the current point-to-plane path.
  (void)load("lio.sensor.scan_line", 96);
  (void)load("lio.sensor.imu_type", 0);
  (void)load("lio.sensor.enable_downsample", false);
  (void)load("lio.kf.kf_type", 0);
  (void)load("lio.kf.kf_align_gravity", false);
  (void)load("lio.submap.submap_resolution", 0.0);
  (void)load("lio.submap.submap_capacity", 0);
  (void)load("lio.output.planner", false);
  (void)load("lio.output.plan_env_world", false);
  (void)load("lio.output.plan_env_body", false);
  (void)load("lio.output.ml_map", false);
  config.validate();
  return config;
}
}  // namespace

std::string_view lidarTypeToString(int type) {
  if (type <= 0 || type >= static_cast<int>(LID_TYPE_NAMES.size()))
    return "UNKNOWN";
  return LID_TYPE_NAMES[type];
}

bool ROSWrapper::validPoint(double x, double y, double z) const {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
    return false;

  double d2 = x * x + y * y + z * z;
  return (d2 > config_.sensor.blind_squared && d2 < config_.sensor.max_range_squared);
}

inline double stampToSec(const builtin_interfaces::msg::Time& t) {
  return static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9;
}

inline builtin_interfaces::msg::Time toRosTime(double t_sec) {
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<int32_t>(std::floor(t_sec));
  t.nanosec = static_cast<uint32_t>((t_sec - t.sec) * 1e9);
  return t;
}

ROSWrapper::ROSWrapper(const rclcpp::NodeOptions& options, const char* node_name)
    : rclcpp::Node(node_name, options), config_(loadConfig(*this)) {
  // Accept old YAMLs without deriving a sensor epoch from callback arrival time.
  if (declare_parameter<bool>("lio.ros.align_sensor_time_to_ros_clock", false)) {
    RCLCPP_WARN(get_logger(),
                "lio.ros.align_sensor_time_to_ros_clock is deprecated and ignored; preserving "
                "sensor timestamps");
  }
  LOG(INFO) << GREEN << " ---> Using Lidar type: " << lidarTypeToString(config_.sensor.lidar_type)
            << RESET;

  msg2uav_.header.frame_id = "world";
  path_.header.frame_id = "world";

  setupIO();
}

bool ROSWrapper::validSensorTime(double sensor_time) const {
  return std::isfinite(sensor_time) && sensor_time >= 0.0;
}

builtin_interfaces::msg::Time ROSWrapper::outputStamp(double sensor_time) const {
  return toRosTime(sensor_time);
}

void ROSWrapper::setupIO() {
  //// input ======================================
  cb_sensor_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions sub_opt;
  sub_opt.callback_group = cb_sensor_;

  auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(500)).best_effort().durability_volatile();

  auto lidar_qos = rclcpp::QoS(rclcpp::KeepLast(20)).best_effort().durability_volatile();
  if (declare_parameter<bool>("lio.ros.reliable_lidar", false))
    lidar_qos.reliable();
  // imu 回调
  sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
      config_.imu_topic, imu_qos, std::bind(&ROSWrapper::imuHandler, this, std::placeholders::_1),
      sub_opt);
  // lidar 回调
  if (config_.sensor.lidar_type == LID_TYPE::LIVOX) {
    sub_lidar_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
        config_.lidar_topic, lidar_qos,
        std::bind(&ROSWrapper::livoxHandler, this, std::placeholders::_1), sub_opt);
  } else {
    sub_lidar_std_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        config_.lidar_topic, lidar_qos,
        std::bind(&ROSWrapper::stdMsgHandler, this, std::placeholders::_1), sub_opt);
  }

  /// output ======================================
  pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>("/lio/odom", 100);

  pub_imu_odom_ = this->create_publisher<nav_msgs::msg::Odometry>("/lio/imu/odom", 10);

  pub_robo_odom_ = this->create_publisher<nav_msgs::msg::Odometry>("/lio/robo/odom", 10);

  pub_path_ = this->create_publisher<nav_msgs::msg::Path>("/lio/path", 10);

  jet_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>("/lio/cloud_world_jet", 2);
  pub_cloud_world_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/lio/cloud_world", 10);
  pub_cloud_world_dense_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>("/lio/cloud_world_dense", 10);
  local_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/lio/local_map", 1);

  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
}

void ROSWrapper::imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg) {
  IMUData data;
  data.secs = stampToSec(msg->header.stamp);
  if (!validSensorTime(data.secs))
    return;
  data.acc = V3(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
  data.gyr = V3(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
  Eigen::Quaternionf orientation(msg->orientation.w, msg->orientation.x, msg->orientation.y,
                                 msg->orientation.z);
  if (msg->orientation_covariance[0] >= 0 && orientation.coeffs().allFinite() &&
      std::abs(orientation.norm() - 1.0f) < 0.1f)
    data.orientation = orientation.normalized();

  const auto status = synchronizer_.pushImu(data);
  if (status != MeasurementSynchronizer::InputStatus::Accepted) {
    if (status == MeasurementSynchronizer::InputStatus::TimeRollback)
      RCLCPP_WARN(get_logger(), "IMU time rollback: cleared pending IMU samples");
    return;
  }

  DynamicState imu_state, robo_state;
  // High-frequency pose extrapolation; scan covariance is propagated in the frontend.
  if (imu_predictor_ && imu_predictor_(data, imu_state, robo_state)) {
    nav_msgs::msg::Odometry odom_imu, odom_robo;

    {
      odom_imu.pose.pose.position.x = imu_state.p(0);
      odom_imu.pose.pose.position.y = imu_state.p(1);
      odom_imu.pose.pose.position.z = imu_state.p(2);

      Quat q(imu_state.R);
      q.normalize();

      odom_imu.pose.pose.orientation.x = q.x();
      odom_imu.pose.pose.orientation.y = q.y();
      odom_imu.pose.pose.orientation.z = q.z();
      odom_imu.pose.pose.orientation.w = q.w();

      odom_imu.twist.twist.linear.x = imu_state.v(0);
      odom_imu.twist.twist.linear.y = imu_state.v(1);
      odom_imu.twist.twist.linear.z = imu_state.v(2);

      odom_imu.twist.twist.angular.x = imu_state.w(0);
      odom_imu.twist.twist.angular.y = imu_state.w(1);
      odom_imu.twist.twist.angular.z = imu_state.w(2);
    }

    {
      odom_robo.pose.pose.position.x = robo_state.p(0);
      odom_robo.pose.pose.position.y = robo_state.p(1);
      odom_robo.pose.pose.position.z = robo_state.p(2);

      Quat q(robo_state.R);
      q.normalize();

      odom_robo.pose.pose.orientation.x = q.x();
      odom_robo.pose.pose.orientation.y = q.y();
      odom_robo.pose.pose.orientation.z = q.z();
      odom_robo.pose.pose.orientation.w = q.w();
    }

    odom_imu.header.stamp = outputStamp(data.secs);
    odom_robo.header.stamp = odom_imu.header.stamp;
    odom_imu.header.frame_id = "world";
    odom_robo.header.frame_id = "world";
    pub_imu_odom_->publish(odom_imu);
    pub_robo_odom_->publish(odom_robo);
  }
}

void ROSWrapper::livoxHandler(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg) {
  if (msg->point_num < 10)
    return;
  if (!validSensorTime(stampToSec(msg->header.stamp)))
    return;
  LidarData lidar_data;
  std::size_t ptsize = msg->point_num;
  lidar_data.pc.reset(new pcl::PointCloud<weg_lio::PointXTZIT>());
  lidar_data.pc->reserve(ptsize / config_.sensor.filter_rate + 1);

  double offset_time = 0.0;
  for (std::size_t _i = 0; _i < ptsize; _i += config_.sensor.filter_rate) {
    auto& pt = msg->points[_i];
    auto tag = pt.tag & 0x30;
    if (tag == 0x10 || tag == 0x00) {
      auto dis = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
      if (dis > config_.sensor.blind_squared && dis < config_.sensor.max_range_squared) {
        offset_time = pt.offset_time * 1e-9;
        lidar_data.pc->emplace_back(pt.x, pt.y, pt.z, pt.reflectivity, offset_time);
      }
    }
  }
  lidar_data.start_time = stampToSec(msg->header.stamp);
  lidar_data.end_time = lidar_data.start_time + offset_time;
  if (!synchronizer_.pushLidar(std::move(lidar_data)))
    RCLCPP_WARN(get_logger(), "Discarding scan with invalid sensor time");
}

/**
 * 不同雷达处理方法
 */
void ROSWrapper::stdMsgHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
  if (msg->data.size() < 10)
    return;
  if (!validSensorTime(stampToSec(msg->header.stamp)))
    return;

  LidarData lidar_data;
  lidar_data.pc.reset(new pcl::PointCloud<weg_lio::PointXTZIT>());

  double offset_time = 0.0;
  double dis = 0.0;

  switch (config_.sensor.lidar_type) {
    case LID_TYPE::HESAI16: {
      pcl::PointCloud<hesai_ros::Point> pl_orig;
      pcl::fromROSMsg(*msg, pl_orig);
      lidar_data.pc->reserve(pl_orig.size() / config_.sensor.filter_rate + 1);
      const double time_begin = pl_orig.points[0].timestamp;
      lidar_data.start_time = time_begin;
      for (std::size_t i = 0; i < pl_orig.size(); i += config_.sensor.filter_rate) {
        auto& pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z))
          continue;
        offset_time = pt.timestamp - time_begin;
        lidar_data.pc->emplace_back(pt.x, pt.y, pt.z, pt.intensity, offset_time);
      }
      lidar_data.end_time = time_begin + offset_time;
      break;
    }
    case LID_TYPE::VEL_NCLT: {
      pcl::PointCloud<NCLT::Point> pl_orig;
      pcl::fromROSMsg(*msg, pl_orig);
      lidar_data.pc->reserve(pl_orig.size() / config_.sensor.filter_rate + 1);
      lidar_data.start_time = stampToSec(msg->header.stamp);

      for (std::size_t i = 0; i < pl_orig.size(); i += config_.sensor.filter_rate) {
        auto& pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z))
          continue;
        offset_time = pt.time * 1e-6;
        lidar_data.pc->emplace_back(pt.x, pt.y, pt.z, 1.0, offset_time);
      }
      lidar_data.end_time = lidar_data.start_time + offset_time;
      break;
    }
    case LID_TYPE::VELO16:
    case LID_TYPE::VELO32: {
      pcl::PointCloud<velodyne_ros::Point> pl_orig;
      const bool has_time = std::any_of(msg->fields.begin(), msg->fields.end(),
                                        [](const auto& field) { return field.name == "time"; });
      if (has_time) {
        pcl::fromROSMsg(*msg, pl_orig);
      } else {
        // Avoid changing PCL's global verbosity: suppress only this missing field.
        const bool warn_missing_time = [] {
          const char* value = std::getenv("WEG_LIO_WARN_MISSING_TIME");
          return !value || !(std::strcmp(value, "0") == 0 || std::strcmp(value, "false") == 0 ||
                             std::strcmp(value, "off") == 0);
        }();
        if (warn_missing_time)
          PCL_WARN("Failed to find match for field 'time'.\n");
        pcl::PointCloud<pcl::PointXYZI> untimed;
        pcl::fromROSMsg(*msg, untimed);
        pl_orig.resize(untimed.size());
        for (std::size_t i = 0; i < untimed.size(); ++i) {
          const auto& point = untimed[i];
          auto& output = pl_orig[i];
          output.x = point.x;
          output.y = point.y;
          output.z = point.z;
          output.intensity = point.intensity;
          output.time = 0.0f;
        }
      }
      lidar_data.pc->reserve(pl_orig.size() / config_.sensor.filter_rate + 1);

      // Velodyne time is a signed offset from the message stamp, which need
      // not be the start of the scan. Find the full valid scan interval before
      // thinning: neither array order nor the last retained point defines it.
      double min_time = std::numeric_limits<double>::infinity();
      double max_time = -std::numeric_limits<double>::infinity();
      for (const auto& pt : pl_orig) {
        if (!validPoint(pt.x, pt.y, pt.z) || !std::isfinite(pt.time))
          continue;
        min_time = std::min(min_time, static_cast<double>(pt.time));
        max_time = std::max(max_time, static_cast<double>(pt.time));
      }
      if (!std::isfinite(min_time))
        return;
      const double header_time = stampToSec(msg->header.stamp);
      lidar_data.start_time = header_time + min_time;
      lidar_data.end_time = header_time + max_time;

      for (std::size_t i = 0; i < pl_orig.size(); i += config_.sensor.filter_rate) {
        auto& pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z) || !std::isfinite(pt.time))
          continue;
        // Preserve absolute acquisition time: header + time = start + offset.
        lidar_data.pc->emplace_back(pt.x, pt.y, pt.z, pt.intensity,
                                    static_cast<double>(pt.time) - min_time);
      }
      if (lidar_data.pc->empty())
        return;
      break;
    }
    case OUSTER: {
      pcl::PointCloud<ouster_ros::Point> pl_orig;
      pcl::fromROSMsg(*msg, pl_orig);
      lidar_data.pc->reserve(pl_orig.size() / config_.sensor.filter_rate + 1);
      const double header_offset =
          config_.sensor.ouster_stamp_at_end ? config_.sensor.scan_period_s : 0.0;
      lidar_data.start_time = stampToSec(msg->header.stamp) - header_offset;

      for (std::size_t i = 0; i < pl_orig.size(); i += config_.sensor.filter_rate) {
        auto& pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z))
          continue;
        offset_time = pt.t * 1e-9;
        lidar_data.pc->emplace_back(pt.x, pt.y, pt.z, pt.intensity, offset_time);
      }
      // Organized Ouster clouds repeat the firing-time sequence for each ring.
      // Filtering/range rejection can remove the last return, so use the maximum.
      double max_offset = 0.0;
      for (const auto& pt : lidar_data.pc->points)
        max_offset = std::max(max_offset, static_cast<double>(pt.offset_time));
      lidar_data.end_time = lidar_data.start_time + max_offset;
      break;
    }
    case LID_TYPE::UNITREE: {
      const auto time_field = std::find_if(
          msg->fields.begin(), msg->fields.end(), [](const sensor_msgs::msg::PointField& field) {
            return field.name == "time" && field.datatype == sensor_msgs::msg::PointField::FLOAT32;
          });
      if (time_field == msg->fields.end()) {
        RCLCPP_ERROR_ONCE(get_logger(),
                          "Unitree PointCloud2 needs a float32 'time' field for deskewing");
        return;
      }
      pcl::PointCloud<unilidar_ros::Point> pl_orig;
      pcl::fromROSMsg(*msg, pl_orig);
      if (pl_orig.empty())
        return;
      const double time_scale = config_.sensor.timestamp_unit == 1   ? 1e-3
                                : config_.sensor.timestamp_unit == 2 ? 1e-6
                                : config_.sensor.timestamp_unit == 3 ? 1e-9
                                                                     : 1.0;
      const std::size_t stride = static_cast<std::size_t>(std::max(1, config_.sensor.filter_rate));
      lidar_data.pc->reserve(pl_orig.size() / stride + 1);
      lidar_data.start_time = stampToSec(msg->header.stamp);
      double last_offset = 0.0;
      for (std::size_t i = 0; i < pl_orig.size(); i += stride) {
        const auto& pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z) || !std::isfinite(pt.time) || pt.time < 0.0f)
          continue;
        const double offset = static_cast<double>(pt.time) * time_scale;
        lidar_data.pc->emplace_back(pt.x, pt.y, pt.z,
                                    std::isfinite(pt.intensity) ? pt.intensity : 0.0f, offset);
        last_offset = std::max(last_offset, offset);
      }
      if (lidar_data.pc->empty())
        return;
      lidar_data.end_time = lidar_data.start_time + last_offset;
      break;
    }
    case LID_TYPE::RS_AIRY: {
      // Compute timestamp unit scale: convert input unit to seconds
      double timestamp_unit_scale;
      switch (config_.sensor.timestamp_unit) {
        case 0:
          timestamp_unit_scale = 1.0;
          break;  // seconds
        case 1:
          timestamp_unit_scale = 1e-3;
          break;  // milliseconds
        case 2:
          timestamp_unit_scale = 1e-6;
          break;  // microseconds
        case 3:
          timestamp_unit_scale = 1e-9;
          break;  // nanoseconds
        default:
          timestamp_unit_scale = 1.0;
          break;
      }

      pcl::PointCloud<robosenseM1_ros::Point> pl_orig;
      pcl::fromROSMsg(*msg, pl_orig);
      std::size_t plsize = pl_orig.size();
      if (plsize == 0)
        return;

      lidar_data.pc->reserve(plsize / config_.sensor.filter_rate + 1);

      const double first_timestamp = pl_orig.points[0].timestamp;
      lidar_data.start_time = first_timestamp * timestamp_unit_scale;
      double end_offset = 0.0;

      // Organized point cloud: width = scan lines, height = points per line
      for (std::size_t i = 0; i < plsize; i += config_.sensor.filter_rate) {
        auto& pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z))
          continue;
        offset_time = (pt.timestamp - first_timestamp) * timestamp_unit_scale;
        lidar_data.pc->emplace_back(pt.x, pt.y, pt.z, pt.intensity, offset_time);
        end_offset = offset_time;
      }
      lidar_data.end_time = lidar_data.start_time + end_offset;
      break;
    }
    default:
      return;
  }

  if (!synchronizer_.pushLidar(std::move(lidar_data)))
    RCLCPP_WARN(get_logger(), "Discarding scan with invalid sensor time");
}

// imu 数据和 lidar 数据同步
// lidar   imu .... imu       lidar
// 上一帧 | <-imu数据收集 -> | 当前帧
//
bool ROSWrapper::sync_measure(MeasureGroup& measurements) {
  return synchronizer_.tryPop(measurements);
}

void ROSWrapper::pub_odom(const NavState& state) {
  // 重定位前直接把 S 系数值标记为 world 预览，接管后发布已变换的真实 W 系状态。
  // 始终只广播 world->imu，局部/世界轨迹的分段清理由 commitRelocationFrame 负责。
  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "world";
  odom.child_frame_id = "imu";

  odom.header.stamp = outputStamp(state.timestamp);
  odom.pose.pose.position.x = state.p[0];
  odom.pose.pose.position.y = state.p[1];
  odom.pose.pose.position.z = state.p[2];

  V4 temp_q = state.R.coeffs();
  odom.pose.pose.orientation.x = temp_q[0];
  odom.pose.pose.orientation.y = temp_q[1];
  odom.pose.pose.orientation.z = temp_q[2];
  odom.pose.pose.orientation.w = temp_q[3];

  odom.twist.twist.linear.x = state.v[0];
  odom.twist.twist.linear.y = state.v[1];
  odom.twist.twist.linear.z = state.v[2];

  pub_odom_->publish(odom);  // imu frame -> lidar frequency

  V3 robo_position =
      state.R.R_ * (-config_.extrinsic.odom_from_robot.R_ * config_.extrinsic.odom_from_robot.t_) +
      state.p;

  if (config_.output.robot) {
    if (!pub_msg2uav_)
      pub_msg2uav_ =
          this->create_publisher<geometry_msgs::msg::PoseStamped>("/mavros/vision_pose/pose", 10);
    M3 robo_rotation = state.R.R_ * config_.extrinsic.odom_from_robot.R_;
    msg2uav_.header.frame_id = "world";
    msg2uav_.header.stamp = odom.header.stamp;
    msg2uav_.pose.position.x = robo_position[0];
    msg2uav_.pose.position.y = robo_position[1];
    msg2uav_.pose.position.z = robo_position[2];
    Quat robo_quat(robo_rotation);
    msg2uav_.pose.orientation.w = robo_quat.w();
    msg2uav_.pose.orientation.x = robo_quat.x();
    msg2uav_.pose.orientation.y = robo_quat.y();
    msg2uav_.pose.orientation.z = robo_quat.z();
    pub_msg2uav_->publish(msg2uav_);
  }

  if ((last_path_point_ - robo_position).norm() > 0.1) {
    path_.header.stamp = odom.header.stamp;
    geometry_msgs::msg::PoseStamped point;
    point.header = odom.header;
    point.pose = odom.pose.pose;
    path_.poses.push_back(point);
    pub_path_->publish(path_);
    last_path_point_ = robo_position;
  }

  const BASIC::SE3 pose = state.GetSE3();
  auto transform_message = [&](const BASIC::SE3& value, const std::string& parent,
                               const std::string& child) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = odom.header.stamp;
    tf.header.frame_id = parent;
    tf.child_frame_id = child;
    tf.transform.translation.x = value.t_.x();
    tf.transform.translation.y = value.t_.y();
    tf.transform.translation.z = value.t_.z();
    BASIC::Quat q(value.R_);
    q.normalize();
    tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y();
    tf.transform.rotation.z = q.z();
    tf.transform.rotation.w = q.w();
    return tf;
  };
  tf_broadcaster_->sendTransform(transform_message(pose, "world", "imu"));
}

void ROSWrapper::pub_cloud_world(const CloudPtr& pc, double time) {
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(*pc, cloud);
  cloud.header.frame_id = "world";
  cloud.header.stamp = outputStamp(time);
  pub_cloud_world_->publish(cloud);
  if (jet_cloud_->get_subscription_count() == 0)
    return;

  pcl::PointCloud<pcl::PointXYZRGB> colored;
  colored.reserve(pc->size());
  for (const auto& point : *pc) {
    auto& out = colored.emplace_back();
    out.x = point.x;
    out.y = point.y;
    out.z = point.z;
    out.rgba = 0xff000000U | jetColor(point.intensity);
  }
  sensor_msgs::msg::PointCloud2 display;
  pcl::toROSMsg(colored, display);
  display.header = cloud.header;
  jet_cloud_->publish(display);
}

void ROSWrapper::pub_cloud_world_dense(const CloudPtr& pc, double time) {
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(*pc, cloud);
  cloud.header.frame_id = "world";
  cloud.header.stamp = outputStamp(time);
  pub_cloud_world_dense_->publish(cloud);
}

void ROSWrapper::publishLocalMap(const std::vector<float>& xyz, double time) {
  pcl::PointCloud<pcl::PointXYZ> points;
  points.reserve(xyz.size() / 3);
  for (std::size_t i = 0; i < xyz.size(); i += 3)
    points.emplace_back(xyz[i], xyz[i + 1], xyz[i + 2]);
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(points, cloud);
  cloud.header.frame_id = "world";
  cloud.header.stamp = outputStamp(time);
  local_map_pub_->publish(cloud);
}

void ROSWrapper::pub_cloud2planner(const CloudPtr& pc, double time) {
  if (!pub_cloud2robot_)
    pub_cloud2robot_ =
        this->create_publisher<sensor_msgs::msg::PointCloud2>("/lio/robo/cloud_world", 10);
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(*pc, cloud);
  cloud.header.frame_id = "world";
  cloud.header.stamp = outputStamp(time);
  pub_cloud2robot_->publish(cloud);
}

void ROSWrapper::pub_cloud_body_pose(const CloudPtr& pc, const NavState& state) {
  if (!pub_cloud_body_pose_)
    pub_cloud_body_pose_ =
        this->create_publisher<weg_lio::msg::CloudPose>("/lio/body/cloud_pose", 10);
  weg_lio::msg::CloudPose cloud_pose;
  pcl::toROSMsg(*pc, cloud_pose.cloud);
  cloud_pose.cloud.header.stamp = outputStamp(state.timestamp);
  cloud_pose.pose.position.x = state.p[0];
  cloud_pose.pose.position.y = state.p[1];
  cloud_pose.pose.position.z = state.p[2];
  V4 temp_q = state.R.coeffs();
  cloud_pose.pose.orientation.x = temp_q[0];
  cloud_pose.pose.orientation.y = temp_q[1];
  cloud_pose.pose.orientation.z = temp_q[2];
  cloud_pose.pose.orientation.w = temp_q[3];

  pub_cloud_body_pose_->publish(cloud_pose);
}

void ROSWrapper::pub_cloud_world_pose(const CloudPtr& pc, const NavState& state) {
  if (!pub_cloud_world_pose_)
    pub_cloud_world_pose_ =
        this->create_publisher<weg_lio::msg::CloudPose>("/lio/world/cloud_pose", 10);
  weg_lio::msg::CloudPose cloud_pose;
  pcl::toROSMsg(*pc, cloud_pose.cloud);
  cloud_pose.cloud.header.stamp = outputStamp(state.timestamp);
  cloud_pose.pose.position.x = state.p[0];
  cloud_pose.pose.position.y = state.p[1];
  cloud_pose.pose.position.z = state.p[2];
  V4 temp_q = state.R.coeffs();
  cloud_pose.pose.orientation.x = temp_q[0];
  cloud_pose.pose.orientation.y = temp_q[1];
  cloud_pose.pose.orientation.z = temp_q[2];
  cloud_pose.pose.orientation.w = temp_q[3];
  pub_cloud_world_pose_->publish(cloud_pose);
}

void ROSWrapper::pub_processing_time(double time, double current_time, double mean_time,
                                     double std_time) {
  if (!pub_processing_time_)
    pub_processing_time_ =
        this->create_publisher<geometry_msgs::msg::PoseStamped>("/lio/processing_time", 10);
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = outputStamp(time);
  msg.pose.position.x = current_time;
  msg.pose.position.y = mean_time;
  msg.pose.position.z = std_time;
  pub_processing_time_->publish(msg);
}

void ROSWrapper::set_global_map(const BASIC::CloudPtr& global_map) {
  pcl::toROSMsg(*global_map, global_map_msg_);
  global_map_msg_.header.frame_id = "world";

  if (!global_map_pub_) {
    rclcpp::PublisherOptions options;
    options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    global_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "/lio/global_map", rclcpp::QoS(1).reliable().transient_local(), options);
  }
  // The reference is available before IMU initialization and retained for late RViz subscribers.
  global_map_msg_.header.stamp = builtin_interfaces::msg::Time{};
  global_map_pub_->publish(global_map_msg_);
}

void ROSWrapper::commitRelocationFrame(double sensor_time) {
  // 接管会发生坐标跳变，必须清掉旧局部轨迹，避免在 Path 中画出局部原点到地图位置的长连线。
  // 发布空 Path 立即清屏，再由下一次 pub_odom 从最新 W 系状态重新生成轨迹。
  // Discard both the provisional trajectory and its allocated storage before
  // Output() starts the aligned world trajectory at the latest sensor state.
  path_ = nav_msgs::msg::Path{};
  path_.header.frame_id = "world";
  path_.header.stamp = outputStamp(sensor_time);
  pub_path_->publish(path_);
  last_path_point_ = BASIC::V3(0, 0, -100);
}

}  // namespace weg_lio
