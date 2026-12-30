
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
#include "weg_lio/msg/cloud_pose.hpp"
#include "weg_lio/msg/cloud_pose2.hpp"

namespace weg_lio {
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
 * auto node = std::make_shared<weg_lio::ROSWrapper>();
 * weg_lio::MeasureGroup measurements;
 * if (node->sync_measure(measurements)) { } // 交给前端处理
 * @endcode
 */
class ROSWrapper : public rclcpp::Node {
 public:
  // ==================== 核心 API ====================
  /*! 构造名为 weg_lio 的 ROS 2 节点，加载并校验参数，建立传感器订阅和输出发布器。
   * @param options ROS 2 节点选项
   * @throws std::invalid_argument YAML 参数类型、数量或取值范围无效时抛出
   * @note 所有参数在构造时读取为只读配置，运行期间不再改变。
   */
  explicit ROSWrapper(const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
                      const char* node_name = "weg_lio_node");
  ~ROSWrapper(){};
  using Ptr = std::shared_ptr<ROSWrapper>;
  /*! 尝试从时间同步器取出一组 LiDAR/IMU 测量。
   * @param measurements 输出 MeasurementSynchronizer::tryPop() 的同步结果
   * @return 是否有完整覆盖扫描末端的 IMU 并成功出队
   */
  [[nodiscard]] bool sync_measure(MeasureGroup&);
  /*! 返回本节点只读持有的已校验启动配置。 */
  const LioConfig& config() const { return config_; }

  // IMU 高频外推回调：输入当前 IMU 样本，输出 IMU 与机器人运动状态。
  using ImuPredictor = std::function<bool(const IMUData&, DynamicState&, DynamicState&)>;
  /*! 注册 IMU 高频外推回调，由 WEGLIO 绑定到前端滤波器。 */
  void setImuPredictor(ImuPredictor predictor) { imu_predictor_ = std::move(predictor); }

  /*! 清空已缓冲但尚未处理的同步测量，不重置前端状态。 */
  void clear() { synchronizer_.reset(); }

  /*! 发布 LiDAR 频率的 IMU 位姿里程计与 world→imu TF，并按配置或位移输出机器人位姿和轨迹。
   * @param state 当前参考系中的导航状态
   * @note 状态在重定位前属于局部 S 系；消息帧名仍按协议写为 world。
   */
  void pub_odom(const NavState&);
  /*! 将当前参考系点云编码发布到 /lio/cloud_world，时间戳取传感器时间。 */
  void pub_cloud_world(const BASIC::CloudPtr& pc, double time);
  /*! 将完整去畸变点云编码发布到 /lio/cloud_world_dense，时间戳取传感器时间。 */
  void pub_cloud_world_dense(const BASIC::CloudPtr& pc, double time);
  /*! 返回 /lio/local_map 是否已有订阅者，用于决定是否编码局部地图。 */
  bool localMapWanted() const { return local_map_pub_->get_subscription_count() > 0; }
  /*! 将扁平化 xyz 数组发布为 /lio/local_map 点云。
   * @param xyz 连续的 x,y,z 坐标序列，单位米
   * @param time 对应传感器时间，秒
   */
  void publishLocalMap(const std::vector<float>& xyz, double time);
  /*! 按需创建并发布 /lio/robo/cloud_world 规划器点云。 */
  void pub_cloud2planner(const BASIC::CloudPtr& pc, double time);
  /*! 按需创建发布器，将点云和位姿封装为 CloudPose 发布到 /lio/world/cloud_pose。 */
  void pub_cloud_world_pose(const BASIC::CloudPtr& pc, const NavState& state);
  /*! 按需创建发布器，将机体系点云和位姿封装为 CloudPose 发布到 /lio/body/cloud_pose。 */
  void pub_cloud_body_pose(const BASIC::CloudPtr& pc, const NavState& state);
  /*! 机体系点云形式的 CloudPose 发布重载。 */
  void pub_cloud_body_pose(const BASIC::VV3& pc_body, const NavState& state);
  /*! 将单帧耗时编码为 /lio/processing_time 消息的位置分量并发布。 */
  void pub_processing_time(double time, double current_time, double mean_time, double std_time);

  /*! 缓存参考地图并以 transient local QoS 发布到 /lio/global_map，晚加入的订阅者也能收到。
   * @param global_map W 系参考点云；编码时使用零时间戳
   */
  void set_global_map(const BASIC::CloudPtr& global_map);

  /*! 重定位接管时清空已发布的局部轨迹并发布空 Path，防止 S/W 坐标跳变连线。
   * @param sensor_time 为清空消息设置时间戳，单位秒
   */
  void commitRelocationFrame(double sensor_time);

  /*! 返回传感器订阅和主处理定时器共用的互斥回调组。 */
  rclcpp::CallbackGroup::SharedPtr getSensorCallbackGroup() { return cb_sensor_; }

 private:
  // ==================== 核心 API ====================
  /*! 校验 IMU 消息、写入同步器，并在成功接收后触发高频预测输出。 */
  void imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg);
  /*! 解码 Livox 自定义点云格式并按配置过滤量程/点步长后送入同步器。 */
  void livoxHandler(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg);
  /*! 解码标准 PointCloud2，并依据配置选择 Hesai、Velodyne、Ouster、Unitree 等字段约定。 */
  void stdMsgHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  /*! 返回传感器时间是否有限且非负。 */
  bool validSensorTime(double sensor_time) const;
  /*! 将秒制传感器时间转换为 ROS 消息时间。 */
  builtin_interfaces::msg::Time outputStamp(double sensor_time) const;

  /*! 按配置的盲区和最大量程检查点坐标是否有效。 */
  bool validPoint(double x, double y, double z) const;
  /*! 建立传感器订阅、常规输出发布器及 TF 广播器，部分辅助输出发布器按需创建。 */
  void setupIO();

 private:
  // ==================== 核心成员 ====================
  // 按需创建的机器人视觉位姿发布器（/mavros/vision_pose/pose）
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_msg2uav_;
  // 按需创建的规划器点云发布器（/lio/robo/cloud_world）
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud2robot_;
  // 按需创建的机体系点云与位姿组合消息发布器
  rclcpp::Publisher<weg_lio::msg::CloudPose>::SharedPtr pub_cloud_body_pose_;
  // 按需创建的参考系点云与位姿组合消息发布器
  rclcpp::Publisher<weg_lio::msg::CloudPose>::SharedPtr pub_cloud_world_pose_;
  // 按需创建的推理/处理耗时发布器
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_processing_time_;
  // 构造时从节点参数加载并校验的只读配置
  const LioConfig config_;
  // IMU/LiDAR 订阅和主处理定时器共用的传感器互斥回调组
  rclcpp::CallbackGroup::SharedPtr cb_sensor_;
  // IMU 消息订阅
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  // Livox 自定义格式点云订阅（lidar_type=LIVOX 时使用）
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_lidar_;
  // 标准 PointCloud2 订阅（非 Livox 雷达时使用）
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidar_std_;

  // 按原始传感器时间缓冲并配准 LiDAR/IMU 的同步器
  MeasurementSynchronizer synchronizer_;
  // 高频 IMU 外推回调，指向前端 predictImu()；可为空
  ImuPredictor imu_predictor_;

  // 正在累计的 world 系轨迹消息
  nav_msgs::msg::Path path_;
  // 复用的机器人视觉位姿消息
  geometry_msgs::msg::PoseStamped msg2uav_;
  // 最近一次 set_global_map() 编码的全局参考地图，供 latched 重发
  sensor_msgs::msg::PointCloud2 global_map_msg_;
  // 按需创建的全局参考地图发布器（transient local）
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr global_map_pub_;
  // world→imu 的 TF 广播器
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // 上次追加轨迹点时的机器人位置，用于 0.1 m 距离抽稀
  BASIC::V3 last_path_point_ = BASIC::V3(0, 0, -100);

  // ==================== 输出发布器 ====================
 private:
  // LiDAR 频率的 IMU 位姿里程计发布器 /lio/odom
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  // IMU 频率的 IMU 位姿外推发布器 /lio/imu/odom
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_imu_odom_;
  // IMU 频率的机器人位姿外推发布器 /lio/robo/odom
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_robo_odom_;
  // world 系轨迹发布器 /lio/path
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  // world 系扫描发布器 /lio/cloud_world
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_world_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr jet_cloud_;
  // 完整去畸变扫描发布器 /lio/cloud_world_dense
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_world_dense_;
  // 局部体素地图点云发布器 /lio/local_map
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr local_map_pub_;
};

}  // namespace weg_lio

#endif
