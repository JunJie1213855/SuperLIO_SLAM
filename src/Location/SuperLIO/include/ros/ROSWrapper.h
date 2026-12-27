
#ifndef ROSWRAPPER_HPP_
#define ROSWRAPPER_HPP_

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/transform_broadcaster.h>

#include <deque>
#include <execution>
#include <functional>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <map>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tuple>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

/// msgs
#include <string_view>

#include "OctVoxMap/OctVoxMap.hpp"
#include "basic/Manifold.h"
#include "basic/alias.h"
#include "basic/logs.h"
#include "common/ds.h"
#include "lio/LioConfig.h"
#include "lio/MeasurementSynchronizer.h"
#include "super_lio_slam/msg/cloud_pose.hpp"
#include "super_lio_slam/msg/cloud_pose2.hpp"

namespace LI2Sup {
/**
 * @brief ROS 覆盖
 * @example xxx
 */
/**
 * @brief ROS 2 传感器与输出适配器，将消息转换为算法输入，并发布位姿、点云和 TF。
 *
 * @par 核心 API / 数据
 * - config()：返回本节点拥有的启动配置；字符串、路径均拥有存储。
 * - sync_measure()：从同步器取出一组 LiDAR/IMU 测量。
 * - setImuPredictor()：绑定高频预测回调；pub_odom()/pub_cloud_*() 负责消息编码。
 * - getSensorCallbackGroup()：为处理定时器提供与传感器回调相同的互斥组。
 *
 * @par 职责与约定
 * 参数在构造时读取并校验。传感器解码和缓冲由本对象持有，滤波计算通过回调接入。
 * 同步和预测应在同一传感器回调组执行；clear() 只清空同步缓冲。
 * 传感器时间保留原值，消息使用 world/imu 坐标标签，回环 map 坐标由后端维护。
 *
 * @par 使用示例
 * @code{.cpp}
 * auto node = std::make_shared<LI2Sup::ROSWrapper>();
 * LI2Sup::MeasureGroup measurements;
 * if (node->sync_measure(measurements)) { } // 交给前端处理
 * @endcode
 */
class ROSWrapper : public rclcpp::Node {
 public:
  explicit ROSWrapper(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~ROSWrapper(){};
  using Ptr = std::shared_ptr<ROSWrapper>;
  [[nodiscard]] bool sync_measure(MeasureGroup&);
  const LioConfig& config() const { return config_; }

  using ImuPredictor = std::function<bool(const IMUData&, DynamicState&, DynamicState&)>;
  void setImuPredictor(ImuPredictor predictor) { imu_predictor_ = std::move(predictor); }

  void clear() { synchronizer_.reset(); }

  void pub_odom(const NavState&);
  void pub_cloud_world(const BASIC::CloudPtr& pc, double time);
  void pub_cloud_world_dense(const BASIC::CloudPtr& pc, double time);
  bool localMapWanted() const { return local_map_pub_->get_subscription_count() > 0; }
  void publishLocalMap(const std::vector<float>& xyz, double time);
  void pub_cloud2planner(const BASIC::CloudPtr& pc, double time);
  void pub_cloud_world_pose(const BASIC::CloudPtr& pc, const NavState& state);
  void pub_cloud_body_pose(const BASIC::CloudPtr& pc, const NavState& state);
  void pub_cloud_body_pose(const BASIC::VV3& pc_body, const NavState& state);
  void pub_processing_time(double time, double current_time, double mean_time, double std_time);

  void set_global_map(const BASIC::CloudPtr& global_map);

  void commitRelocationFrame(double sensor_time);

  rclcpp::CallbackGroup::SharedPtr getSensorCallbackGroup() { return cb_sensor_; }

 private:
  void imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg);
  void livoxHandler(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg);
  void stdMsgHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  bool validSensorTime(double sensor_time) const;
  builtin_interfaces::msg::Time outputStamp(double sensor_time) const;

  bool validPoint(double x, double y, double z) const;
  void setupIO();

 private:
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_msg2uav_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud2robot_;
  rclcpp::Publisher<super_lio_slam::msg::CloudPose>::SharedPtr pub_cloud_body_pose_;
  rclcpp::Publisher<super_lio_slam::msg::CloudPose>::SharedPtr pub_cloud_world_pose_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_processing_time_;
  const LioConfig config_;
  rclcpp::CallbackGroup::SharedPtr cb_sensor_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_lidar_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidar_std_;

  MeasurementSynchronizer synchronizer_;
  ImuPredictor imu_predictor_;

  nav_msgs::msg::Path path_;
  geometry_msgs::msg::PoseStamped msg2uav_;
  sensor_msgs::msg::PointCloud2 global_map_msg_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr global_map_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  BASIC::V3 last_path_point_ = BASIC::V3(0, 0, -100);

  /// output.
 private:
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;      /// lidar fre --> IMU frame
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_imu_odom_;  /// IMU fre   --> IMU frame
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr
      pub_robo_odom_;  /// IMU fre   --> Robot frame
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_world_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_world_dense_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr local_map_pub_;
};

}  // namespace LI2Sup

#endif
