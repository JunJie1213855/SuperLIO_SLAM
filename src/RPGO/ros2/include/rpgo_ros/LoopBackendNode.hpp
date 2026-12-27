#pragma once
#include "rpgo/core/Backend.hpp"
#include "rpgo/msg/key_frame.hpp"
#include <atomic>
#include <builtin_interfaces/msg/time.hpp>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <thread>
#include <visualization_msgs/msg/marker_array.hpp>

namespace rpgo_ros {
// ROS transport adapter only. Retrieval, registration, graph state and workers
// live in RPGO and do not depend on this node or the SuperLIO frontend.
class LoopBackendNode final : public rclcpp::Node {
public:
  void finishSession();
  LoopBackendNode();
  ~LoopBackendNode() override;

private:
  using Cloud = rpgo::Cloud;
  using CloudPtr = Cloud::Ptr;
  void onKeyFrame(const rpgo::msg::KeyFrame::SharedPtr msg);
  void onCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void onOdometry(const nav_msgs::msg::Odometry::SharedPtr msg);
  void processClouds();
  void onUpdate(const rpgo::Snapshot &snapshot, bool loop_accepted);
  void rememberDataStamp(const builtin_interfaces::msg::Time &stamp);
  void onFrontendOdometry(const nav_msgs::msg::Odometry::SharedPtr msg);
  void publishMapToWorld();
  void publishPath(const rpgo::Snapshot &snapshot);
  void publishLoopMarkers(const rpgo::Snapshot &snapshot);
  void mapWorker();
  bool saveOptimizedMap(std::string &message);
  static Eigen::Isometry3d poseFromMsg(const geometry_msgs::msg::Pose &pose);
  static geometry_msgs::msg::Pose poseToMsg(const Eigen::Isometry3d &pose);
  static std::int64_t stampNs(const builtin_interfaces::msg::Time &stamp);
  static builtin_interfaces::msg::Time rosStamp(std::int64_t stamp);

  std::unique_ptr<rpgo::Backend> backend_;
  std::string session_dir_;
  std::string input_mode_, map_frame_, odom_frame_, body_frame_, sensor_frame_,
      cloud_coordinates_;
  Eigen::Isometry3d body_from_sensor_ = Eigen::Isometry3d::Identity();
  double sync_tolerance_s_ = 0.05;
  double keyframe_distance_ = 1.5, keyframe_angle_ = 10.0,
         keyframe_interval_ = 3.0;
  std::size_t sync_capacity_ = 200;
  std::deque<nav_msgs::msg::Odometry::SharedPtr> odom_buffer_;
  std::deque<sensor_msgs::msg::PointCloud2::SharedPtr> cloud_buffer_;
  std::optional<Eigen::Isometry3d> last_keyframe_pose_;
  std::optional<std::int64_t> last_keyframe_stamp_, last_cloud_stamp_;
  std::uint64_t next_keyframe_id_ = 0;
  std::mutex tf_mutex_;
  Eigen::Isometry3d map_from_odom_ = Eigen::Isometry3d::Identity();
  bool have_transform_ = false, tf_dirty_ = false;
  std::optional<builtin_interfaces::msg::Time> latest_data_stamp_,
      published_tf_stamp_;
  rclcpp::Clock diagnostics_clock_{RCL_STEADY_TIME};
  rclcpp::Publisher<rpgo::msg::KeyFrame>::SharedPtr keyframe_pub_;
  rclcpp::Subscription<rpgo::msg::KeyFrame>::SharedPtr keyframe_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr frontend_odom_sub_,
      frontend_imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_map_service_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      marker_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::CallbackGroup::SharedPtr tf_callback_group_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  std::string save_map_path_;
  double save_map_voxel_size_ = 0.2;
  bool save_map_on_shutdown_ = false;
  int map_publish_stride_ = 30, map_max_keyframes_ = 2000,
      map_max_points_per_keyframe_ = 1000, path_max_poses_ = 10000;
  double map_voxel_size_ = 0.5, tf_publish_rate_hz_ = 20.0;
  std::mutex map_mutex_;
  std::condition_variable map_cv_;
  std::optional<rpgo::Snapshot> pending_map_;
  std::thread map_thread_;
  std::atomic<bool> stopping_{false};
};
} // namespace rpgo_ros
