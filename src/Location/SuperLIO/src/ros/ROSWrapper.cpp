
#include "ros/ROSWrapper.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <pcl/console/print.h>
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"

using namespace BASIC;

namespace LI2Sup
{

  void LoadParamFromRos(rclcpp::Node &node)
  {
    node.declare_parameter<bool>("lio.map.save_map", false);
    node.get_parameter("lio.map.save_map", g_save_map);

    LOG(INFO) << GREEN << " ---> [Param] map/save_map: "
              << (g_save_map ? "true" : "false") << RESET;

    node.declare_parameter<bool>("lio.eva.timer", false);
    node.get_parameter("lio.eva.timer", g_time_eva);

    node.declare_parameter<bool>("lio.map.if_filter", false);
    node.get_parameter("lio.map.if_filter", g_if_filter);

    node.declare_parameter<std::string>("lio.map.save_map_dir", "");
    node.get_parameter("lio.map.save_map_dir", g_save_map_dir);
    g_save_map_dir = g_root_dir + g_save_map_dir;

    node.declare_parameter<std::string>("lio.map.map_name", "default");
    node.get_parameter("lio.map.map_name", g_map_name);

    node.declare_parameter<double>("lio.map.ds_size", 0.5);
    node.get_parameter("lio.map.ds_size", g_map_ds_size);

    node.declare_parameter<int>("lio.map.save_interval", 1);
    node.get_parameter("lio.map.save_interval", g_pcd_save_interval);

    node.declare_parameter<std::string>("lio.ros.lidar_topic", "/lidar");
    node.get_parameter("lio.ros.lidar_topic", g_lidar_topic);

    node.declare_parameter<std::string>("lio.ros.imu_topic", "/imu");
    node.get_parameter("lio.ros.imu_topic", g_imu_topic);

    node.declare_parameter<int>("lio.sensor.lidar_type", 0);
    node.get_parameter("lio.sensor.lidar_type", g_lidar_type);

    node.declare_parameter<int>("lio.sensor.scan_line", 96);
    node.get_parameter("lio.sensor.scan_line", g_scan_line);

    node.declare_parameter<int>("lio.sensor.timestamp_unit", 0);
    node.get_parameter("lio.sensor.timestamp_unit", g_timestamp_unit);

    double temp_range_dis;
    node.declare_parameter<double>("lio.sensor.blind", 0.0);
    node.get_parameter("lio.sensor.blind", temp_range_dis);
    g_blind2 = temp_range_dis * temp_range_dis;

    node.declare_parameter<double>("lio.sensor.maxrange", 100.0);
    node.get_parameter("lio.sensor.maxrange", temp_range_dis);
    g_maxrange2 = temp_range_dis * temp_range_dis;

    node.declare_parameter<int>("lio.sensor.filter_rate", 1);
    node.get_parameter("lio.sensor.filter_rate", g_filter_rate);

    node.declare_parameter<bool>("lio.sensor.enable_downsample", false);
    node.get_parameter("lio.sensor.enable_downsample", g_enable_downsample);

    node.declare_parameter<double>("lio.sensor.voxel_fliter_size", 0.2);
    node.get_parameter("lio.sensor.voxel_fliter_size", g_voxel_fliter_size);

    node.declare_parameter<double>("lio.sensor.gravity_norm", 9.81);
    node.get_parameter("lio.sensor.gravity_norm", g_gravity_norm);

    node.declare_parameter<int>("lio.sensor.imu_type", 0);
    node.get_parameter("lio.sensor.imu_type", g_imu_type);

    node.declare_parameter<double>("lio.sensor.imu_na", 0.0);
    node.get_parameter("lio.sensor.imu_na", g_imu_na);

    node.declare_parameter<double>("lio.sensor.imu_ng", 0.0);
    node.get_parameter("lio.sensor.imu_ng", g_imu_ng);

    node.declare_parameter<double>("lio.sensor.imu_nba", 0.0);
    node.get_parameter("lio.sensor.imu_nba", g_imu_nba);

    node.declare_parameter<double>("lio.sensor.imu_nbg", 0.0);
    node.get_parameter("lio.sensor.imu_nbg", g_imu_nbg);

    // ================= extrinsic =================
    std::vector<double> extrinsic_lidar_imu;
    node.declare_parameter<std::vector<double>>(
        "lio.extrinsic.lidar_imu", std::vector<double>(12, 0.0));
    node.get_parameter("lio.extrinsic.lidar_imu", extrinsic_lidar_imu);

    V3 __t(extrinsic_lidar_imu[0],
           extrinsic_lidar_imu[1],
           extrinsic_lidar_imu[2]);
    std::vector<scalar> r_data(9);
    for (int i = 0; i < 9; ++i)
    {
      r_data[i] = static_cast<scalar>(extrinsic_lidar_imu[3 + i]);
    }
    M3 __R(r_data.data());
    g_lidar_imu = SE3(__R, __t);

    std::vector<double> extrinsic_odom_robo;
    node.declare_parameter<std::vector<double>>(
        "lio.extrinsic.odom_robo", std::vector<double>(6, 0.0));
    node.get_parameter("lio.extrinsic.odom_robo", extrinsic_odom_robo);

    __t = V3(extrinsic_odom_robo[0],
             extrinsic_odom_robo[1],
             extrinsic_odom_robo[2]);

    auto temp_R =
        Eigen::AngleAxisd(extrinsic_odom_robo[5] * M_PI / 180.0,
                          Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(extrinsic_odom_robo[4] * M_PI / 180.0,
                          Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(extrinsic_odom_robo[3] * M_PI / 180.0,
                          Eigen::Vector3d::UnitX());

    g_odom_robo.R_ = temp_R.cast<scalar>();
    g_odom_robo.R_ = g_odom_robo.R_.transpose().eval();
    g_odom_robo = SE3(g_odom_robo.R_, __t);

    auto temp_R_yaw =
        Eigen::AngleAxisd(extrinsic_odom_robo[5] * M_PI / 180.0,
                          Eigen::Vector3d::UnitZ())
            .toRotationMatrix();
    g_lidar_robo_yaw = temp_R_yaw.cast<scalar>();

    // ================= hash map =================
    node.declare_parameter<int>("lio.hash_map.hash_capacity", 1000000);
    node.get_parameter("lio.hash_map.hash_capacity", g_ivox_capacity);

    node.declare_parameter<double>("lio.hash_map.vox_resolution", 0.5);
    node.get_parameter("lio.hash_map.vox_resolution", g_ivox_resolution);

    // kf
    node.declare_parameter<int>("lio.kf.kf_type", 0);
    node.get_parameter("lio.kf.kf_type", g_kf_type);

    node.declare_parameter<int>("lio.kf.kf_max_iterations", 0);
    node.get_parameter("lio.kf.kf_max_iterations", g_kf_max_iterations);

    node.declare_parameter<bool>("lio.kf.kf_align_gravity", false);
    node.get_parameter("lio.kf.kf_align_gravity", g_kf_align_gravity);

    node.declare_parameter<double>("lio.kf.kf_quit_eps", 0.0);
    node.get_parameter("lio.kf.kf_quit_eps", g_kf_quit_eps);

    // submaps
    node.declare_parameter<double>("lio.submap.submap_resolution", 0.0);
    node.get_parameter("lio.submap.submap_resolution", g_submap_resolution);

    node.declare_parameter<int>("lio.submap.submap_capacity", 0);
    node.get_parameter("lio.submap.submap_capacity", g_submap_capacity);

    // visual
    node.declare_parameter<bool>("lio.output.robot", false);
    node.get_parameter("lio.output.robot", g_2_robot);

    node.declare_parameter<bool>("lio.output.planner", false);
    node.get_parameter("lio.output.planner", g_planner_enable);

    node.declare_parameter<bool>("lio.output.plan_env_world", false);
    node.get_parameter("lio.output.plan_env_world", g_2_plan_env_world);

    node.declare_parameter<bool>("lio.output.plan_env_body", false);
    node.get_parameter("lio.output.plan_env_body", g_2_plan_env_body);

    node.declare_parameter<bool>("lio.output.ml_map", false);
    node.get_parameter("lio.output.ml_map", g_2_ml_map);

    node.declare_parameter<bool>("lio.output.map", false);
    node.get_parameter("lio.output.map", g_visual_map);

    node.declare_parameter<bool>("lio.output.dense", false);
    node.get_parameter("lio.output.dense", g_visual_dense);

    node.declare_parameter<int>("lio.output.pub_step", 0);
    node.get_parameter("lio.output.pub_step", g_pub_step);

    // ================= relocation =================
    node.declare_parameter<bool>("lio.relocation.update_map", false);
    node.get_parameter("lio.relocation.update_map", g_update_map);

    LOG(INFO) << GREEN << " ---> [Params]: Load from ROS2 parameter server."
              << RESET;
  }

  void livox2pcl(const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg, CloudPtr &point_cloud)
  {
    point_cloud->clear();
    CloudPtr cloud_full(new PointCloudType());
    int plsize = msg->point_num;
    cloud_full->resize(plsize);
    point_cloud->reserve(plsize);
    std::vector<bool> is_valid_pt(plsize, false);
    std::vector<std::size_t> index(plsize - 1);
    std::iota(std::begin(index), std::end(index), 1);

    std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const uint &i)
                  {
    if((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00)
    {
      // if (i % g_filter_rate == 0) 
      {
        cloud_full->at(i).x = msg->points[i].x;
        cloud_full->at(i).y = msg->points[i].y;
        cloud_full->at(i).z = msg->points[i].z;
        cloud_full->at(i).intensity = msg->points[i].reflectivity;

        if ((abs(cloud_full->at(i).x - cloud_full->at(i - 1).x) > 1e-7) ||
            (abs(cloud_full->at(i).y - cloud_full->at(i - 1).y) > 1e-7) ||
            (abs(cloud_full->at(i).z - cloud_full->at(i - 1).z) > 1e-7))
        {
          double normal_dis = cloud_full->at(i).x * cloud_full->at(i).x + 
                              cloud_full->at(i).y * cloud_full->at(i).y +
                              cloud_full->at(i).z * cloud_full->at(i).z;
          if(normal_dis > g_blind2 and normal_dis < g_maxrange2){
            is_valid_pt[i] = true;
          }
        }
      }
    } });

    for (int i = 1; i < plsize; i++)
    {
      if (is_valid_pt[i])
      {
        point_cloud->points.push_back(cloud_full->at(i));
      }
    }
  }

  std::string lidarTypeToString(int type)
  {
    if (type <= 0 || type >= static_cast<int>(LID_TYPE_NAMES.size()))
      return "UNKNOWN";
    return LID_TYPE_NAMES[type];
  }

  inline bool validPoint(double x, double y, double z)
  {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
      return false;

    double d2 = x * x + y * y + z * z;
    return (d2 > g_blind2 && d2 < g_maxrange2);
  }

  inline double stampToSec(const builtin_interfaces::msg::Time &t)
  {
    return static_cast<double>(t.sec) +
           static_cast<double>(t.nanosec) * 1e-9;
  }

  inline builtin_interfaces::msg::Time toRosTime(double t_sec)
  {
    builtin_interfaces::msg::Time t;
    t.sec = static_cast<int32_t>(std::floor(t_sec));
    t.nanosec = static_cast<uint32_t>((t_sec - t.sec) * 1e9);
    return t;
  }

  ROSWrapper::ROSWrapper(const rclcpp::NodeOptions &options)
      : rclcpp::Node("super_lio", options)
  {
    LoadParamFromRos(*this);
    // Ouster datasets differ in whether the header denotes sweep start or end.
    declare_parameter<bool>("lio.sensor.ouster_stamp_at_end", false);
    const double scan_period = declare_parameter<double>("lio.sensor.scan_period", 0.1);
    if (!std::isfinite(scan_period) || scan_period <= 0.0)
      throw std::invalid_argument("lio.sensor.scan_period must be positive and finite");
    // Accept old YAMLs without deriving a sensor epoch from callback arrival time.
    if (declare_parameter<bool>("lio.ros.align_sensor_time_to_ros_clock", false))
    {
      RCLCPP_WARN(get_logger(),
                  "lio.ros.align_sensor_time_to_ros_clock is deprecated and ignored; preserving sensor timestamps");
    }
    LOG(INFO) << GREEN << " ---> Using Lidar type: "
              << lidarTypeToString(g_lidar_type) << RESET;

    msg2uav_.header.frame_id = "world";
    path_.header.frame_id = "world";

    setupIO();
  }

  bool ROSWrapper::validSensorTime(double sensor_time) const
  {
    return std::isfinite(sensor_time) && sensor_time >= 0.0;
  }

  builtin_interfaces::msg::Time ROSWrapper::outputStamp(double sensor_time) const
  {
    return toRosTime(sensor_time);
  }

  void ROSWrapper::setupIO()
  {
    //// input ======================================
    cb_sensor_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions sub_opt;
    sub_opt.callback_group = cb_sensor_;

    auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(500))
                       .best_effort()
                       .durability_volatile();

    auto lidar_qos = rclcpp::QoS(rclcpp::KeepLast(20))
                         .best_effort()
                         .durability_volatile();
    // imu 回调
    sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
        g_imu_topic,
        imu_qos,
        std::bind(&ROSWrapper::imuHandler, this, std::placeholders::_1),
        sub_opt);
    // lidar 回调
    if (g_lidar_type == LID_TYPE::LIVOX)
    {
      sub_lidar_ =
          this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
              g_lidar_topic,
              lidar_qos,
              std::bind(&ROSWrapper::livoxHandler, this, std::placeholders::_1),
              sub_opt);
    }
    else
    {
      sub_lidar_std_ =
          this->create_subscription<sensor_msgs::msg::PointCloud2>(
              g_lidar_topic,
              lidar_qos,
              std::bind(&ROSWrapper::stdMsgHandler, this, std::placeholders::_1),
              sub_opt);
    }

    /// output ======================================
    pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
        "/lio/odom", 100);


    pub_imu_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
        "/lio/imu/odom", 10);

    pub_robo_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
        "/lio/robo/odom", 10);

    pub_path_ = this->create_publisher<nav_msgs::msg::Path>(
        "/lio/path", 10);

    pub_cloud_world_ =
        this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/lio/cloud_world", 10);
    pub_cloud_world_dense_ =
        this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/lio/cloud_world_dense", 10);
    local_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/lio/local_map", 1);

    tf_broadcaster_ =
        std::make_shared<tf2_ros::TransformBroadcaster>(this);
  }

  void ROSWrapper::imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    IMUData data;
    data.secs = stampToSec(msg->header.stamp);
    if (!validSensorTime(data.secs))
      return;
    data.acc = V3(msg->linear_acceleration.x,
                  msg->linear_acceleration.y,
                  msg->linear_acceleration.z);
    data.gyr = V3(msg->angular_velocity.x,
                  msg->angular_velocity.y,
                  msg->angular_velocity.z);
    Eigen::Quaternionf orientation(msg->orientation.w, msg->orientation.x,
                                   msg->orientation.y, msg->orientation.z);
    if (msg->orientation_covariance[0] >= 0 && orientation.coeffs().allFinite() &&
        std::abs(orientation.norm() - 1.0f) < 0.1f)
      data.orientation = orientation.normalized();

    if (data.secs < last_timestamp_imu_)
    {
      LOG(WARNING) << "imu loop back, clear buffer";
      imu_buffer_.clear();
      imu_buffer_.push_back(data);
      last_timestamp_imu_ = data.secs;
      // eskf_->Reset();   // todo:
      return;
    }

    imu_buffer_.push_back(data);
    last_timestamp_imu_ = data.secs;

    DynamicState imu_state, robo_state;
    // 直接前向传播（状态和协方差）
    if (eskf_->Predict(data, imu_state, robo_state))
    {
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

  void ROSWrapper::livoxHandler(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg)
  {
    if (msg->point_num < 10)
      return;
    if (!validSensorTime(stampToSec(msg->header.stamp)))
      return;
    LidarData lidar_data;
    std::size_t ptsize = msg->point_num;
    lidar_data.pc.reset(new pcl::PointCloud<LI2Sup::PointXTZIT>());
    lidar_data.pc->reserve(ptsize / g_filter_rate + 1);

    double offset_time = 0.0;
    for (std::size_t _i = 0; _i < ptsize; _i += g_filter_rate)
    {
      auto &pt = msg->points[_i];
      auto tag = pt.tag & 0x30;
      if (tag == 0x10 || tag == 0x00)
      {
        auto dis = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
        if (dis > g_blind2 && dis < g_maxrange2)
        {
          offset_time = pt.offset_time * 1e-9;
          lidar_data.pc->emplace_back(pt.x, pt.y, pt.z, pt.reflectivity, offset_time);
        }
      }
    }
    lidar_data.start_time = stampToSec(msg->header.stamp);
    lidar_data.end_time = lidar_data.start_time + offset_time;
    lidar_buffer_.push_back(lidar_data);
  }

  /**
   * 不同雷达处理方法
   */
  void ROSWrapper::stdMsgHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (msg->data.size() < 10)
      return;
    if (!validSensorTime(stampToSec(msg->header.stamp)))
      return;

    LidarData lidar_data;
    lidar_data.pc.reset(new pcl::PointCloud<LI2Sup::PointXTZIT>());

    double offset_time = 0.0;
    double dis = 0.0;

    switch (g_lidar_type)
    {

    case LID_TYPE::HESAI16:
    {
      pcl::PointCloud<hesai_ros::Point> pl_orig;
      pcl::fromROSMsg(*msg, pl_orig);
      lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
      const double time_begin = pl_orig.points[0].timestamp;
      lidar_data.start_time = time_begin;
      for (std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate)
      {
        auto &pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z))
          continue;
        offset_time = pt.timestamp - time_begin;
        lidar_data.pc->emplace_back(
            pt.x, pt.y, pt.z, pt.intensity, offset_time);
      }
      lidar_data.end_time = time_begin + offset_time;
      break;
    }
    case LID_TYPE::VEL_NCLT:
    {
      pcl::PointCloud<NCLT::Point> pl_orig;
      pcl::fromROSMsg(*msg, pl_orig);
      lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
      lidar_data.start_time = stampToSec(msg->header.stamp);

      for (std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate)
      {
        auto &pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z))
          continue;
        offset_time = pt.time * 1e-6;
        lidar_data.pc->emplace_back(
            pt.x, pt.y, pt.z, 1.0, offset_time);
      }
      lidar_data.end_time = lidar_data.start_time + offset_time;
      break;
    }
    case LID_TYPE::VELO16:
    case LID_TYPE::VELO32:
    {
      pcl::PointCloud<velodyne_ros::Point> pl_orig;
      const bool has_time = std::any_of(msg->fields.begin(), msg->fields.end(),
                                        [](const auto &field)
                                        { return field.name == "time"; });
      if (has_time)
      {
        pcl::fromROSMsg(*msg, pl_orig);
      }
      else
      {
        // Avoid changing PCL's global verbosity: suppress only this missing field.
        static const bool warn_missing_time = []
        {
          const char *value = std::getenv("SUPERLIO_WARN_MISSING_TIME");
          return !value || !(std::strcmp(value, "0") == 0 ||
                             std::strcmp(value, "false") == 0 ||
                             std::strcmp(value, "off") == 0);
        }();
        if (warn_missing_time)
          PCL_WARN("Failed to find match for field 'time'.\n");
        pcl::PointCloud<pcl::PointXYZI> untimed;
        pcl::fromROSMsg(*msg, untimed);
        pl_orig.resize(untimed.size());
        for (std::size_t i = 0; i < untimed.size(); ++i)
        {
          const auto &point = untimed[i];
          auto &output = pl_orig[i];
          output.x = point.x;
          output.y = point.y;
          output.z = point.z;
          output.intensity = point.intensity;
          output.time = 0.0f;
        }
      }
      lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
      lidar_data.start_time = stampToSec(msg->header.stamp);

      for (std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate)
      {
        auto &pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z))
          continue;
        lidar_data.pc->emplace_back(
            pt.x, pt.y, pt.z, pt.intensity, pt.time);
      }
      lidar_data.end_time = lidar_data.start_time +
                            (lidar_data.pc->empty() ? 0.0 : lidar_data.pc->points.back().offset_time);
      break;
    }
    case OUSTER:
    {
      pcl::PointCloud<ouster_ros::Point> pl_orig;
      pcl::fromROSMsg(*msg, pl_orig);
      lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
      const double header_offset = get_parameter("lio.sensor.ouster_stamp_at_end").as_bool()
                                       ? get_parameter("lio.sensor.scan_period").as_double()
                                       : 0.0;
      lidar_data.start_time = stampToSec(msg->header.stamp) - header_offset;

      for (std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate)
      {
        auto &pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z))
          continue;
        offset_time = pt.t * 1e-9;
        lidar_data.pc->emplace_back(
            pt.x, pt.y, pt.z, pt.intensity, offset_time);
      }
      // Organized Ouster clouds repeat the firing-time sequence for each ring.
      // Filtering/range rejection can remove the last return, so use the maximum.
      double max_offset = 0.0;
      for (const auto &pt : lidar_data.pc->points)
        max_offset = std::max(max_offset, static_cast<double>(pt.offset_time));
      lidar_data.end_time = lidar_data.start_time + max_offset;
      break;
    }
    case LID_TYPE::UNITREE:
    {
      const auto time_field = std::find_if(
          msg->fields.begin(), msg->fields.end(),
          [](const sensor_msgs::msg::PointField &field)
          {
            return field.name == "time" &&
                   field.datatype == sensor_msgs::msg::PointField::FLOAT32;
          });
      if (time_field == msg->fields.end())
      {
        RCLCPP_ERROR_ONCE(get_logger(),
                          "Unitree PointCloud2 needs a float32 'time' field for deskewing");
        return;
      }
      pcl::PointCloud<unilidar_ros::Point> pl_orig;
      pcl::fromROSMsg(*msg, pl_orig);
      if (pl_orig.empty())
        return;
      const double time_scale = g_timestamp_unit == 1 ? 1e-3 : g_timestamp_unit == 2 ? 1e-6
                                                           : g_timestamp_unit == 3   ? 1e-9
                                                                                     : 1.0;
      const std::size_t stride = static_cast<std::size_t>(std::max(1, g_filter_rate));
      lidar_data.pc->reserve(pl_orig.size() / stride + 1);
      lidar_data.start_time = stampToSec(msg->header.stamp);
      double last_offset = 0.0;
      for (std::size_t i = 0; i < pl_orig.size(); i += stride)
      {
        const auto &pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z) || !std::isfinite(pt.time) ||
            pt.time < 0.0f)
          continue;
        const double offset = static_cast<double>(pt.time) * time_scale;
        lidar_data.pc->emplace_back(
            pt.x, pt.y, pt.z, std::isfinite(pt.intensity) ? pt.intensity : 0.0f,
            offset);
        last_offset = std::max(last_offset, offset);
      }
      if (lidar_data.pc->empty())
        return;
      lidar_data.end_time = lidar_data.start_time + last_offset;
      break;
    }
    case LID_TYPE::RS_AIRY:
    {
      // Compute timestamp unit scale: convert input unit to seconds
      double timestamp_unit_scale;
      switch (g_timestamp_unit)
      {
      case 0:
        timestamp_unit_scale = 1.0;
        break; // seconds
      case 1:
        timestamp_unit_scale = 1e-3;
        break; // milliseconds
      case 2:
        timestamp_unit_scale = 1e-6;
        break; // microseconds
      case 3:
        timestamp_unit_scale = 1e-9;
        break; // nanoseconds
      default:
        timestamp_unit_scale = 1.0;
        break;
      }

      pcl::PointCloud<robosenseM1_ros::Point> pl_orig;
      pcl::fromROSMsg(*msg, pl_orig);
      std::size_t plsize = pl_orig.size();
      if (plsize == 0)
        return;

      lidar_data.pc->reserve(plsize / g_filter_rate + 1);

      const double first_timestamp = pl_orig.points[0].timestamp;
      lidar_data.start_time = first_timestamp * timestamp_unit_scale;
      double end_offset = 0.0;

      // Organized point cloud: width = scan lines, height = points per line
      for (std::size_t i = 0; i < plsize; i += g_filter_rate)
      {
        auto &pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z))
          continue;
        offset_time = (pt.timestamp - first_timestamp) * timestamp_unit_scale;
        lidar_data.pc->emplace_back(
            pt.x, pt.y, pt.z, pt.intensity, offset_time);
        end_offset = offset_time;
      }
      lidar_data.end_time = lidar_data.start_time + end_offset;
      break;
    }
    default:
      return;
    }

    lidar_buffer_.push_back(lidar_data);
  }

  // imu 数据和 lidar 数据同步
  // lidar   imu .... imu       lidar
  // 上一帧 | <-imu数据收集 -> | 当前帧
  //       
  bool ROSWrapper::sync_measure(MeasureGroup &meas)
  {
    // LiDAR 与 IMU 使用原始传感器时间；/clock 不参与此处扫描区间覆盖判断。
    // 等待 IMU 到达帧末后，取出不晚于帧末的样本；末端不足由 LIO 的传播逻辑补齐。
    if (lidar_buffer_.empty() || imu_buffer_.empty())
    {
      RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 5000,
                            "LIO sync waiting: lidar=%zu imu=%zu", lidar_buffer_.size(), imu_buffer_.size());
      return false;
    }

    if (!lidar_pushed_)
    {
      meas.lidar = lidar_buffer_.front();
      lidar_pushed_ = true;
    }

    if (last_timestamp_lidar_ > meas.lidar.end_time)
    {
      lidar_buffer_.pop_front();
      lidar_pushed_ = false;
      return false;
    }

    if (last_timestamp_imu_ < meas.lidar.end_time)
    {
      return false;
    }

    double imu_time = imu_buffer_.front().secs;
    // std::cout << "imu buffer size : " << imu_buffer_.size() << "\n";
    meas.imu.clear();
    while ((!imu_buffer_.empty()) && (imu_time < meas.lidar.end_time))
    {
      imu_time = imu_buffer_.front().secs;
      if (imu_time > meas.lidar.end_time)
        break;
      meas.imu.push_back(imu_buffer_.front());
      imu_buffer_.pop_front();
    }
    // std::cout << "sync size of imu : "<< meas.imu.size() << "\n";
    last_timestamp_lidar_ = meas.lidar.end_time;
    lidar_buffer_.pop_front();
    lidar_pushed_ = false;
    return true;
  }

  void ROSWrapper::pub_odom(const NavState &state)
  {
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

    pub_odom_->publish(odom); // imu frame -> lidar frequency

    V3 robo_position = state.R.R_ * (-g_odom_robo.R_ * g_odom_robo.t_) + state.p;

    if (g_2_robot)
    {
      static auto pub_msg2uav_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
          "/mavros/vision_pose/pose", 10);
      M3 robo_rotation = state.R.R_ * g_odom_robo.R_;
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

    if ((last_path_point_ - robo_position).norm() > 0.1)
    {
      path_.header.stamp = odom.header.stamp;
      geometry_msgs::msg::PoseStamped point;
      point.header = odom.header;
      point.pose = odom.pose.pose;
      path_.poses.push_back(point);
      pub_path_->publish(path_);
      last_path_point_ = robo_position;
    }

    const BASIC::SE3 pose = state.GetSE3();
    auto transform_message = [&](const BASIC::SE3 &value, const std::string &parent, const std::string &child)
    {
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



  void ROSWrapper::pub_cloud_world(const CloudPtr &pc, double time)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    pcl::toROSMsg(*pc, cloud);
    cloud.header.frame_id = "world";
    cloud.header.stamp = outputStamp(time);
    pub_cloud_world_->publish(cloud);
  }

  void ROSWrapper::pub_cloud_world_dense(const CloudPtr &pc, double time)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    pcl::toROSMsg(*pc, cloud);
    cloud.header.frame_id = "world";
    cloud.header.stamp = outputStamp(time);
    pub_cloud_world_dense_->publish(cloud);
  }

  void ROSWrapper::publishLocalMap(const std::vector<float> &xyz, double time)
  {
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

  void ROSWrapper::pub_cloud2planner(const CloudPtr &pc, double time)
  {
    static auto pub_cloud2robot_ =
        this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/lio/robo/cloud_world", 10);
    sensor_msgs::msg::PointCloud2 cloud;
    pcl::toROSMsg(*pc, cloud);
    cloud.header.frame_id = "world";
    cloud.header.stamp = outputStamp(time);
    pub_cloud2robot_->publish(cloud);
  }

  void ROSWrapper::pub_cloud_body_pose(const CloudPtr &pc,
                                       const NavState &state)
  {
    static auto pub_cloud_body_pose_ =
        this->create_publisher<super_lio_slam::msg::CloudPose>(
            "/lio/body/cloud_pose", 10);
    super_lio_slam::msg::CloudPose cloud_pose;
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

  void ROSWrapper::pub_cloud_world_pose(const CloudPtr &pc,
                                        const NavState &state)
  {
    static auto pub_cloud_world_pose_ =
        this->create_publisher<super_lio_slam::msg::CloudPose>(
            "/lio/world/cloud_pose", 10);
    super_lio_slam::msg::CloudPose cloud_pose;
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

  void ROSWrapper::pub_processing_time(double time,
                                       double current_time, double mean_time, double std_time)
  {
    static auto pub_processing_time_ =
        this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/lio/processing_time", 10);
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = outputStamp(time);
    msg.pose.position.x = current_time;
    msg.pose.position.y = mean_time;
    msg.pose.position.z = std_time;
    pub_processing_time_->publish(msg);
  }

  void ROSWrapper::set_global_map(const BASIC::CloudPtr &global_map)
  {
    pcl::toROSMsg(*global_map, global_map_msg_);
    global_map_msg_.header.frame_id = "world";

    if (!global_map_pub_)
    {
      rclcpp::PublisherOptions options;
      options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      global_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/lio/global_map", rclcpp::QoS(1).reliable().transient_local(), options);
    }
    // The reference is available before IMU initialization and retained for late RViz subscribers.
    global_map_msg_.header.stamp = builtin_interfaces::msg::Time{};
    global_map_pub_->publish(global_map_msg_);
  }

  void ROSWrapper::commitRelocationFrame(double sensor_time)
  {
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

} // namespace END.
