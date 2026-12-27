#include "rpgo_ros/LoopBackendNode.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>
#include <stdexcept>

namespace rpgo_ros
{
  LoopBackendNode::LoopBackendNode() : rclcpp::Node("loop_backend_node")
  {
    rpgo::Settings settings;
    // 辅助函数：返回大于 0 的值
    auto positive = [this](const char *name, double value)
    {
      const double result = declare_parameter<double>(name, value);
      if (!std::isfinite(result) || result <= 0)
        throw std::invalid_argument(std::string(name) +
                                    " must be finite and positive");
      return result;
    };
    // 辅助函数：返回在区间内的值
    auto bounded = [this](const char *name, int value, int low, int high)
    {
      const int result = declare_parameter<int>(name, value);
      if (result < low || result > high)
        throw std::invalid_argument(std::string(name) +
                                    " outside supported range");
      return result;
    };

    // 基础参数设置
    settings.candidate_radius_m = positive("loop_candidate_radius_m", 15.0);
    settings.sc_candidate_count = bounded("sc_candidate_count", 10, 1, 100);
    settings.sc_distance_threshold = positive("sc_distance_threshold", 0.13);
    settings.sc_num_rings = declare_parameter<int>("sc_num_rings", 20);
    settings.sc_num_sectors = declare_parameter<int>("sc_num_sectors", 60);
    settings.sc_max_radius = positive("sc_max_radius", 80.0);
    settings.sc_lidar_height = declare_parameter<double>("sc_lidar_height", 2.0);
    if (settings.sc_distance_threshold > 2.0)
      throw std::invalid_argument("sc_distance_threshold must be <= 2");
    settings.submap.max_frames =
        bounded("registration_submap_max_keyframes", 4, 1, 20);
    settings.submap.max_duration =
        positive("registration_submap_max_duration_s", 6.0);
    settings.submap.max_travel =
        positive("registration_submap_max_travel_distance_m", 6.0);
    settings.registration_top_k = bounded("registration_top_k", 3, 1, 10);
    settings.registration_budget_ms =
        positive("registration_soft_budget_ms", 500.0);
    settings.registration_queue_capacity =
        bounded("registration_queue_capacity", 2, 1, 100);

    // 设置
    auto &registration = settings.registration;
    registration.coarse_registration_method = declare_parameter<std::string>(
        "coarse_registration_method", registration.coarse_registration_method);
    registration.kiss_matcher_voxel = positive("kiss_matcher_voxel_size_m", 0.5);
    registration.kiss_matcher_max_correspondences = bounded("kiss_matcher_max_correspondences", 1000, 3, 10000);
    settings.target_window = declare_parameter<std::string>("registration_target_window", "past");
    registration.coarse_radius = positive("coarse_residual_threshold_m", 0.6);
    registration.coarse_min_inliers = bounded("coarse_min_inliers", 6, 3, 10000);
    registration.coarse_min_ratio = positive("coarse_min_inlier_ratio", 0.05);
    registration.coarse_max_rmse = positive("coarse_max_inlier_rmse_m", 0.5);
    registration.voxel = positive("registration_voxel_size_m", 0.5);
    registration.min_points = bounded("registration_min_points", 100, 30, 100000);
    registration.max_source =
        bounded("registration_max_source_points", 10000, 100, 100000);
    registration.max_target =
        bounded("registration_max_target_points", 50000, 100, 200000);
    registration.max_iterations = bounded("gicp_max_iterations", 40, 1, 200);
    registration.covariance_neighbors =
        bounded("gicp_correspondence_randomness", 20, 4, 100);
    registration.correspondence_distance =
        positive("gicp_max_correspondence_distance_m", 2.0);
    registration.quality_radius = positive("quality_nn_radius_m", 1.0);
    registration.min_overlap = positive("quality_min_source_overlap", 0.8);
    registration.min_current_overlap =
        positive("quality_min_current_frame_overlap", 0.8);
    registration.min_inliers =
        bounded("quality_min_inlier_count", 100, 3, 100000);
    registration.max_mse = positive("quality_max_inlier_mse_m2", 0.1);
    registration.min_information_ratio =
        positive("quality_min_information_ratio", 1e-5);
    registration.max_translation =
        positive("quality_max_refinement_translation_m", 5.0);
    registration.max_rotation_deg =
        positive("quality_max_refinement_rotation_deg", 20.0);
    if (registration.min_overlap >= 1 || registration.min_current_overlap >= 1)
      throw std::invalid_argument("strict GICP overlap bounds must be < 1");

    // 普通参数声明
    settings.cloud_voxel_size =
        declare_parameter<double>("keyframe_cloud_voxel_size", 0.25);
    int cloud_max_points =
        declare_parameter<int>("keyframe_cloud_max_points", 30000);

    // 回环的部分判决条件
    settings.loop_min_interval = declare_parameter<int>("loop_min_interval", 20);
    settings.loop_min_time_separation_s =
        declare_parameter<double>("loop_min_time_separation_s", 30.0);
    if (!std::isfinite(settings.loop_min_time_separation_s) ||
        settings.loop_min_time_separation_s < 0.0)
      throw std::invalid_argument(
          "loop_min_time_separation_s must be finite and nonnegative");
    map_publish_stride_ = declare_parameter<int>("map_publish_stride", 30);
    map_max_keyframes_ = declare_parameter<int>("map_max_keyframes", 2000);
    map_max_points_per_keyframe_ =
        declare_parameter<int>("map_max_points_per_keyframe", 1000);
    map_voxel_size_ = declare_parameter<double>("map_voxel_size", 0.5);
    save_map_path_ =
        std::filesystem::absolute(declare_parameter<std::string>(
                                      "save_map_path", "map/optimized_map.pcd"))
            .string();
    save_map_voxel_size_ = declare_parameter<double>("save_map_voxel_size", 0.2);
    save_map_on_shutdown_ =
        declare_parameter<bool>("save_map_on_shutdown", false);
    if (!std::isfinite(save_map_voxel_size_) || save_map_voxel_size_ < 0)
      throw std::invalid_argument(
          "save_map_voxel_size must be finite and nonnegative");
    path_max_poses_ = declare_parameter<int>("path_max_poses", 10000);
    tf_publish_rate_hz_ = declare_parameter<double>("tf_publish_rate_hz", 20.0);

    settings.graph_solver = declare_parameter<std::string>("graph_solver", "kimera_pcm");
    settings.odom_covariance_mode = declare_parameter<std::string>("graph_odom_covariance_mode", "fixed");
    settings.pcm_odom_threshold = declare_parameter<double>("pcm_odom_threshold", -1.0);
    settings.pcm_lc_threshold = declare_parameter<double>("pcm_lc_threshold", 5.0);

    // gtsam 回环优化中的先验信息
    const double prior_trans =
        declare_parameter<double>("graph_prior_translation_sigma", 0.001);
    const double prior_rot =
        declare_parameter<double>("graph_prior_rotation_sigma", 0.001);
    const double odom_trans =
        declare_parameter<double>("graph_odom_translation_sigma", 0.10);
    const double odom_rot =
        declare_parameter<double>("graph_odom_rotation_sigma", 0.03);
    const double loop_trans =
        declare_parameter<double>("graph_loop_translation_sigma", 0.25);
    const double loop_rot =
        declare_parameter<double>("graph_loop_rotation_sigma", 0.05);
    const double huber_k = declare_parameter<double>("graph_loop_huber_k", 1.5);

    settings.prior_translation_sigma = prior_trans;
    settings.prior_rotation_sigma = prior_rot;
    settings.odom_translation_sigma = odom_trans;
    settings.odom_rotation_sigma = odom_rot;
    settings.loop_translation_sigma = loop_trans;
    settings.loop_rotation_sigma = loop_rot;
    settings.loop_huber_k = huber_k;

    // 关键帧挑选
    settings.cloud_max_points = std::max(100, cloud_max_points);
    settings.loop_min_interval = std::max(0, settings.loop_min_interval);
    map_publish_stride_ = std::max(1, map_publish_stride_);
    map_max_points_per_keyframe_ = std::max(1, map_max_points_per_keyframe_);
    path_max_poses_ = std::max(1, path_max_poses_);
    if (!std::isfinite(tf_publish_rate_hz_))
      tf_publish_rate_hz_ = 20.0;

    settings.registration.algorithm =
        declare_parameter<std::string>("registration_algorithm", "gicp");
    settings.registration.device =
        declare_parameter<std::string>("registration_device", "cpu");
    settings.registration.num_threads =
        bounded("registration_num_threads", 4, 1, 256);
    settings.registration.voxel_resolution =
        positive("registration_voxel_resolution_m", 1.0);
    settings.registration.transformation_epsilon =
        positive("gicp_transformation_epsilon_m", 5e-4);
    settings.registration.rotation_epsilon =
        positive("gicp_rotation_epsilon", 2e-3);

    input_mode_ = declare_parameter<std::string>("input_mode", "topics");
    map_frame_ = declare_parameter<std::string>("map_frame_id", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame_id", "world");
    body_frame_ = declare_parameter<std::string>("body_frame_id", "imu");
    sensor_frame_ = declare_parameter<std::string>("sensor_frame_id", "lidar");
    cloud_coordinates_ =
        declare_parameter<std::string>("cloud_coordinates", "odom");
    sync_tolerance_s_ = positive("sync_tolerance_s", 0.05);
    sync_capacity_ = bounded("sync_queue_size", 200, 2, 2000);
    keyframe_distance_ = positive("keyframe_distance_m", 1.5);
    keyframe_angle_ = positive("keyframe_angle_deg", 10.0) * M_PI / 180;
    keyframe_interval_ = positive("keyframe_max_interval_s", 3.0);
    const auto extrinsic = declare_parameter<std::vector<double>>(
        "body_from_sensor", {0., 0., 0., 0., 0., 0.});
    if (input_mode_ != "keyframes" && input_mode_ != "topics")
      throw std::invalid_argument("input_mode must be keyframes or topics");
    if (cloud_coordinates_ != "body" && cloud_coordinates_ != "odom" &&
        cloud_coordinates_ != "sensor")
      throw std::invalid_argument(
          "cloud_coordinates must be body, odom or sensor");
    if (map_frame_.empty() || odom_frame_.empty() || body_frame_.empty() ||
        map_frame_ == odom_frame_ || map_frame_ == body_frame_ ||
        odom_frame_ == body_frame_)
      throw std::invalid_argument(
          "map/odom/body frame IDs must be nonempty and distinct");
    if (extrinsic.size() != 6 ||
        !std::all_of(extrinsic.begin(), extrinsic.end(),
                     [](double v)
                     { return std::isfinite(v); }))
      throw std::invalid_argument("body_from_sensor must contain finite "
                                  "[x,y,z,roll,pitch,yaw] (m/degrees)");
    body_from_sensor_.translation() =
        Eigen::Vector3d(extrinsic[0], extrinsic[1], extrinsic[2]);
    body_from_sensor_.linear() =
        (Eigen::AngleAxisd(extrinsic[5] * M_PI / 180, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(extrinsic[4] * M_PI / 180, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(extrinsic[3] * M_PI / 180, Eigen::Vector3d::UnitX()))
            .toRotationMatrix();
    settings.body_from_sensor = body_from_sensor_;
    settings.descriptor = declare_parameter<std::string>("descriptor", "sc");
    settings.enable_loop_closing = declare_parameter<bool>("enable_loop_closing", true);
    settings.session_dir = declare_parameter<std::string>("session_dir", "");
    settings.timing_dir = declare_parameter<std::string>("timing_dir", "");
    settings.solid_candidate_count = bounded("solid_candidate_count", 30, 1, 100);
    settings.solid_num_range = declare_parameter<int>("solid_num_range", 40);
    settings.solid_num_angle = declare_parameter<int>("solid_num_angle", 60);
    settings.solid_num_height = declare_parameter<int>("solid_num_height", 32);
    settings.solid_min_similarity = declare_parameter<double>("solid_min_similarity", 0.99);
    settings.solid_fov_up = declare_parameter<double>("solid_fov_up", 2.0);
    settings.solid_fov_down = declare_parameter<double>("solid_fov_down", -24.8);
    settings.solid_min_range = declare_parameter<double>("solid_min_range", 3.0);
    settings.solid_max_range = declare_parameter<double>("solid_max_range", 80.0);
    settings.solid_voxel_size = declare_parameter<double>("solid_voxel_size", 0.4);
    RCLCPP_INFO(get_logger(),
        "Descriptor geometry (sensor frame): SC=%dx%d radius=%.2f height=%.2f; "
        "SOLiD=%dx%dx%d FOV=[%.2f,%.2f] range=[%.2f,%.2f] voxel=%.2f",
        settings.sc_num_rings, settings.sc_num_sectors,
        settings.sc_max_radius, settings.sc_lidar_height,
        settings.solid_num_range, settings.solid_num_angle, settings.solid_num_height,
        settings.solid_fov_down, settings.solid_fov_up,
        settings.solid_min_range, settings.solid_max_range, settings.solid_voxel_size);
    session_dir_ = settings.session_dir;
    const auto device = rpgo::detectDevices();
    RCLCPP_INFO(get_logger(),
                "RPGO registration: small_gicp %s on CPU with %d thread(s) (%u available)",
                settings.registration.algorithm.c_str(),
                settings.registration.algorithm == "gicp_st" ? 1 : settings.registration.num_threads,
                device.cpu_threads);

    const auto output_qos = rclcpp::QoS(1).reliable().transient_local();
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/lio_slam/odom", 10);
    path_pub_ =
        create_publisher<nav_msgs::msg::Path>("/lio_slam/path", output_qos);
    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/lio_slam/map",
                                                               output_qos);
    keyframe_pub_ = create_publisher<rpgo::msg::KeyFrame>(
        "/lio_slam/keyframe", rclcpp::QoS(200).reliable());
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "/lio_slam/loop_markers", output_qos);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    rpgo::Callbacks callbacks;
    callbacks.on_update = [this](const rpgo::Snapshot &state, bool loop)
    {
      onUpdate(state, loop);
    };
    callbacks.log = [this](rpgo::LogLevel level, const std::string &message)
    {
      switch (level)
      {
      case rpgo::LogLevel::Debug:
        break;
      case rpgo::LogLevel::Info:
        RCLCPP_INFO(get_logger(), "%s", message.c_str());
        break;
      case rpgo::LogLevel::Warning:
        RCLCPP_WARN(get_logger(), "%s", message.c_str());
        break;
      case rpgo::LogLevel::Error:
        RCLCPP_ERROR(get_logger(), "%s", message.c_str());
        break;
      }
    };
    backend_ = std::make_unique<rpgo::Backend>(settings, std::move(callbacks));
    tf_callback_group_ =
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    tf_timer_ = create_wall_timer(
        std::chrono::milliseconds(
            static_cast<int>(1000 / std::clamp(tf_publish_rate_hz_, 1., 100.))),
        [this]
        { publishMapToWorld(); }, tf_callback_group_);
    const auto odom_topic =
        declare_parameter<std::string>("odom_topic", "/lio/odom");
    if (input_mode_ == "keyframes")
    {
      rclcpp::SubscriptionOptions options;
      options.callback_group = tf_callback_group_;
      const auto qos = rclcpp::QoS(100).best_effort();
      // 前端里程计接收
      frontend_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
          odom_topic, qos,
          [this](nav_msgs::msg::Odometry::SharedPtr m)
          { onFrontendOdometry(m); },
          options);
      // imu 数据
      const auto imu_topic =
          declare_parameter<std::string>("imu_odom_topic", "/lio/imu/odom");
      if (!imu_topic.empty())
        frontend_imu_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            imu_topic, qos,
            [this](nav_msgs::msg::Odometry::SharedPtr m)
            {
              onFrontendOdometry(m);
            },
            options);
      // 关键帧接收
      keyframe_sub_ = create_subscription<rpgo::msg::KeyFrame>(
          declare_parameter<std::string>("keyframe_input_topic",
                                         "/rpgo/keyframe_input"),
          rclcpp::QoS(200).reliable(),
          [this](rpgo::msg::KeyFrame::SharedPtr m)
          { onKeyFrame(m); });
    }
    else
    {
      // 前端里程计接收
      frontend_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
          odom_topic, rclcpp::SensorDataQoS().keep_last(sync_capacity_),
          [this](nav_msgs::msg::Odometry::SharedPtr m)
          { onOdometry(m); });
      // 点云接收
      cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
          declare_parameter<std::string>("cloud_topic", "/lio/cloud_world"),
          rclcpp::SensorDataQoS().keep_last(sync_capacity_),
          [this](sensor_msgs::msg::PointCloud2::SharedPtr m)
          { onCloud(m); });
    }
    // 保存地图服务
    save_map_service_ = create_service<std_srvs::srv::Trigger>(
        "/lio_slam/save_optimized_map",
        [this](std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
          response->success = saveOptimizedMap(response->message);
        });
    // 地图更新线程
    map_thread_ = std::thread(&LoopBackendNode::mapWorker, this);
    RCLCPP_INFO(
        get_logger(),
        "Loop backend ready: RPGO %s + small_gicp + %s; input=%s; session=%s",
        settings.descriptor == "solid" ? "SOLiD" : "Scan Context",
        settings.graph_solver.c_str(), input_mode_.c_str(),
        session_dir_.empty() ? "off" : session_dir_.c_str());
  }
  void LoopBackendNode::finishSession()
  {
    if (!session_dir_.empty())
    {
      backend_->finishSession(save_map_voxel_size_);
      RCLCPP_INFO(get_logger(), "Saved complete session to %s", session_dir_.c_str());
    }
  }

  LoopBackendNode::~LoopBackendNode()
  {
    if (tf_timer_)
      tf_timer_->cancel();
    // Join the library worker while this adapter and its callback targets still
    // live.
    if (backend_)
      backend_->wait();
    if (save_map_on_shutdown_ && backend_)
    {
      std::string message;
      saveOptimizedMap(message);
    }
    backend_.reset();
    stopping_ = true;
    map_cv_.notify_all();
    if (map_thread_.joinable())
      map_thread_.join();
  }
  std::int64_t
  LoopBackendNode::stampNs(const builtin_interfaces::msg::Time &stamp)
  {
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000u)
      throw std::invalid_argument("invalid sensor timestamp");
    return static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
  }
  builtin_interfaces::msg::Time LoopBackendNode::rosStamp(std::int64_t stamp)
  {
    return rclcpp::Time(stamp);
  }
  // geometry pose 消息转换为 Eigen pose
  Eigen::Isometry3d
  LoopBackendNode::poseFromMsg(const geometry_msgs::msg::Pose &pose)
  {
    Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x,
                         pose.orientation.y, pose.orientation.z);
    Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
    result.translation() =
        Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
    if (!q.coeffs().allFinite() || q.norm() < 1e-6 ||
        !result.translation().allFinite())
      throw std::invalid_argument("invalid odometry pose");
    result.linear() = q.normalized().toRotationMatrix();
    return result;
  }

  // Eigen pose 转换为 geometry pose 消息
  geometry_msgs::msg::Pose
  LoopBackendNode::poseToMsg(const Eigen::Isometry3d &pose)
  {
    geometry_msgs::msg::Pose result;
    const Eigen::Quaterniond q(pose.rotation());
    result.position.x = pose.translation().x();
    result.position.y = pose.translation().y();
    result.position.z = pose.translation().z();
    result.orientation.w = q.w();
    result.orientation.x = q.x();
    result.orientation.y = q.y();
    result.orientation.z = q.z();
    return result;
  }
  void LoopBackendNode::onKeyFrame(const rpgo::msg::KeyFrame::SharedPtr msg)
  {
    try
    {
      if (msg->header.frame_id != odom_frame_ ||
          msg->cloud.header.frame_id != body_frame_ ||
          msg->header.stamp != msg->cloud.header.stamp)
        throw std::invalid_argument(
            "KeyFrame must contain matching-time odom pose and body-frame cloud");
      CloudPtr cloud(new Cloud);
      pcl::fromROSMsg(msg->cloud, *cloud);
      // 后端插入关键帧
      backend_->ingest({msg->id, stampNs(msg->header.stamp),
                        poseFromMsg(msg->odom_pose), cloud});
    }
    catch (const std::exception &e)
    {
      RCLCPP_WARN(get_logger(), "Ignoring keyframe %llu: %s",
                  static_cast<unsigned long long>(msg->id), e.what());
    }
  }


  void LoopBackendNode::onUpdate(const rpgo::Snapshot &snapshot, bool loop)
  {
    if (stopping_ || !rclcpp::ok(get_node_base_interface()->get_context()) ||
        snapshot.frames.empty())
      return;
    const auto &latest = snapshot.frames.back();
    const auto stamp = rosStamp(latest.stamp_ns);
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = map_frame_;
    odom.child_frame_id = body_frame_;
    odom.pose.pose = poseToMsg(latest.map_pose);
    odom_pub_->publish(odom);
    if (!loop)
    {
      rpgo::msg::KeyFrame keyframe;
      keyframe.header.stamp = stamp;
      keyframe.header.frame_id = odom_frame_;
      keyframe.id = latest.input_id;
      keyframe.odom_pose = poseToMsg(latest.odom_pose);
      pcl::toROSMsg(*latest.cloud, keyframe.cloud);
      keyframe.cloud.header = keyframe.header;
      keyframe.cloud.header.frame_id = body_frame_;
      keyframe_pub_->publish(keyframe);
    }
    {
      std::lock_guard<std::mutex> lock(tf_mutex_);
      map_from_odom_ = snapshot.map_from_odom;
      have_transform_ = true;
      tf_dirty_ = true;
    }
    rememberDataStamp(stamp);
    publishMapToWorld();
    publishPath(snapshot);
    if (loop || (snapshot.frames.size() - 1) %
                        static_cast<std::size_t>(map_publish_stride_) ==
                    0)
    {
      rpgo::Snapshot request;
      request.revision = snapshot.revision;
      request.map_from_odom = snapshot.map_from_odom;
      auto first = snapshot.frames.begin();
      if (map_max_keyframes_ > 0 &&
          snapshot.frames.size() > static_cast<std::size_t>(map_max_keyframes_))
        first = snapshot.frames.end() - map_max_keyframes_;
      request.frames.assign(first, snapshot.frames.end());
      {
        std::lock_guard<std::mutex> lock(map_mutex_);
        pending_map_ = std::move(request);
      }
      map_cv_.notify_one();
    }
    if (loop)
      publishLoopMarkers(snapshot);
  }
  void LoopBackendNode::rememberDataStamp(
      const builtin_interfaces::msg::Time &stamp)
  {
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000u)
      return;
    std::lock_guard<std::mutex> lock(tf_mutex_);
    if (!latest_data_stamp_ ||
        rclcpp::Time(stamp) > rclcpp::Time(*latest_data_stamp_))
      latest_data_stamp_ = stamp;
  }
  void LoopBackendNode::onFrontendOdometry(
      const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    if (msg->header.frame_id == odom_frame_)
      rememberDataStamp(msg->header.stamp);
  }
  void LoopBackendNode::publishMapToWorld()
  {
    std::lock_guard<std::mutex> lock(tf_mutex_);
    if (!have_transform_ || !latest_data_stamp_)
      return;
    if (published_tf_stamp_ && *published_tf_stamp_ == *latest_data_stamp_ &&
        !tf_dirty_)
      return;
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = *latest_data_stamp_;
    tf.header.frame_id = map_frame_;
    tf.child_frame_id = odom_frame_;
    const auto p = poseToMsg(map_from_odom_);
    tf.transform.translation.x = p.position.x;
    tf.transform.translation.y = p.position.y;
    tf.transform.translation.z = p.position.z;
    tf.transform.rotation = p.orientation;
    tf_broadcaster_->sendTransform(tf);
    published_tf_stamp_ = tf.header.stamp;
    tf_dirty_ = false;
  }
  void LoopBackendNode::publishPath(const rpgo::Snapshot &snapshot)
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = map_frame_;
    path.header.stamp = rosStamp(snapshot.frames.back().stamp_ns);
    const auto first =
        snapshot.frames.size() > static_cast<std::size_t>(path_max_poses_)
            ? snapshot.frames.size() - path_max_poses_
            : 0;
    for (std::size_t i = first; i < snapshot.frames.size(); ++i)
    {
      geometry_msgs::msg::PoseStamped p;
      p.header.frame_id = map_frame_;
      p.header.stamp = rosStamp(snapshot.frames[i].stamp_ns);
      p.pose = poseToMsg(snapshot.frames[i].map_pose);
      path.poses.push_back(p);
    }
    path_pub_->publish(path);
  }
  void LoopBackendNode::publishLoopMarkers(const rpgo::Snapshot &snapshot)
  {
    visualization_msgs::msg::Marker line;
    line.header.frame_id = map_frame_;
    line.header.stamp = rosStamp(snapshot.frames.back().stamp_ns);
    line.ns = "accepted_loops";
    line.id = 0;
    line.type = visualization_msgs::msg::Marker::LINE_LIST;
    line.action = visualization_msgs::msg::Marker::ADD;
    line.pose.orientation.w = 1;
    line.scale.x = 0.02;
    line.color.r = 1;
    line.color.a = 1;
    for (const auto &[h, c] : snapshot.loops)
      for (const auto i : {h, c})
      {
        const auto p = snapshot.frames[i].map_pose.translation();
        geometry_msgs::msg::Point point;
        point.x = p.x();
        point.y = p.y();
        point.z = p.z();
        line.points.push_back(point);
      }
    auto endpoints = line;
    endpoints.id = 1;
    endpoints.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    endpoints.scale.x = endpoints.scale.y = endpoints.scale.z = 0.15;
    visualization_msgs::msg::MarkerArray output;
    output.markers = {line, endpoints};
    marker_pub_->publish(output);
  }
  void LoopBackendNode::mapWorker()
  {
    while (true)
    {
      rpgo::Snapshot snapshot;
      {
        std::unique_lock<std::mutex> lock(map_mutex_);
        map_cv_.wait(lock,
                     [this]
                     { return stopping_ || pending_map_.has_value(); });
        if (stopping_)
          return;
        snapshot = std::move(*pending_map_);
        pending_map_.reset();
      }
      try
      {
        // 构造地图
        const auto map = rpgo::buildMap(snapshot, map_voxel_size_, 0,
                                        map_max_points_per_keyframe_);
        sensor_msgs::msg::PointCloud2 output;
        pcl::toROSMsg(*map, output);
        output.header.frame_id = map_frame_;
        output.header.stamp = rosStamp(snapshot.frames.back().stamp_ns);
        if (rclcpp::ok(get_node_base_interface()->get_context()))
          map_pub_->publish(output);
      }
      catch (const std::exception &e)
      {
        if (!stopping_)
          RCLCPP_ERROR(get_logger(), "Map rebuild failed: %s", e.what());
      }
    }
  }
  bool LoopBackendNode::saveOptimizedMap(std::string &message)
  {
    try
    {
      const auto count = backend_->saveMap(save_map_path_, save_map_voxel_size_);
      message = "Saved " + std::to_string(count) + " points in " + map_frame_ +
                " frame to " + save_map_path_;
      RCLCPP_INFO(get_logger(), "%s", message.c_str());
      return true;
    }
    catch (const std::exception &e)
    {
      message = e.what();
      RCLCPP_ERROR(get_logger(), "Optimized map save failed: %s", e.what());
      return false;
    }
  }

} // namespace rpgo_ros
