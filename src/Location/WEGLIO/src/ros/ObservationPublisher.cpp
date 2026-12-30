#include "ros/ObservationPublisher.h"
#include "ros/JetColor.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <sensor_msgs/point_cloud2_iterator.hpp>
using namespace BASIC;
namespace weg_lio {
ObservationPublisher::ObservationPublisher(rclcpp::Node& node) {
  points_ = node.create_publisher<sensor_msgs::msg::PointCloud2>("/lio/observation/points",
                                                                 rclcpp::SensorDataQoS());
  metrics_ = node.create_publisher<std_msgs::msg::Float64MultiArray>("/lio/observation/metrics",
                                                                     rclcpp::SensorDataQoS());
  counts_ = node.create_publisher<weg_lio::msg::ObservationCount>("/lio/observation/count",
                                                                         rclcpp::QoS(100));
}
bool ObservationPublisher::wanted() const {
  return points_->get_subscription_count() > 0 || metrics_->get_subscription_count() > 0;
}
void ObservationPublisher::publishIteration(const ObservationIteration& event) {
  weg_lio::msg::ObservationCount count;
  count.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(event.stamp * 1e9)));
  count.header.frame_id = "world";
  count.scan_id = event.scan_id;
  count.iteration = event.iteration;
  count.input_points = event.input_points;
  count.observation_count = event.observation_count;
  count.min_eigenvalue = event.min_eigenvalue;
  counts_->publish(count);
}
void ObservationPublisher::publish(const LioFrontend& frontend) {
  const auto& work = frontend.observations().workspace();
  const auto& config = frontend.config();
  const auto& measurements = frontend.measurements();
  const auto& adaptive = frontend.adaptiveStats();
  const auto& prior_pose = frontend.observationPrior();
  const auto state = frontend.filter().GetNavState();
  const SE3 pose = frontend.filter().GetSE3();
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "world";
  cloud.header.stamp =
      rclcpp::Time(static_cast<int64_t>(std::llround(frontend.frame().stamp * 1e9)));
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  using Field = sensor_msgs::msg::PointField;
  // 残差与 J 属于更新前的最后线性化；xyz 和 residual_after 用更新后位姿重算，匹配目标保持不变。
  modifier.setPointCloud2Fields(
      17, "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32, "z", 1, Field::FLOAT32, "rgb", 1,
      Field::FLOAT32, "residual", 1, Field::FLOAT32, "residual_after", 1, Field::FLOAT32,
      "information", 1, Field::FLOAT32, "nearest_distance", 1, Field::FLOAT32, "jrx", 1,
      Field::FLOAT32, "jry", 1, Field::FLOAT32, "jrz", 1, Field::FLOAT32, "jtx", 1, Field::FLOAT32,
      "jty", 1, Field::FLOAT32, "jtz", 1, Field::FLOAT32, "kind", 1, Field::UINT32, "source_index",
      1, Field::UINT32, "intensity", 1, Field::FLOAT32);
  modifier.resize(work.plane_count);
  std::size_t output_index = 0;
  for (std::size_t i = 0; i < work.samples.size(); ++i) {
    const auto& s = work.samples[i];
    if (s.kind == 0)
      continue;
    const V3 world = pose * work.body_points[i];
    const double nearest = (world - work.nearest_targets[i]).norm();
    const auto& plane = work.planes[i];
    const double after =
        plane[0] * world.x() + plane[1] * world.y() + plane[2] * world.z() + plane[3];
    const uint32_t rgb = jetColor(s.intensity);
    float packed_rgb;
    std::memcpy(&packed_rgb, &rgb, sizeof(rgb));
    const float values[14] = {world.x(),
                              world.y(),
                              world.z(),
                              packed_rgb,
                              static_cast<float>(s.residual),
                              static_cast<float>(after),
                              static_cast<float>(s.information),
                              static_cast<float>(nearest),
                              static_cast<float>(s.jacobian[0]),
                              static_cast<float>(s.jacobian[1]),
                              static_cast<float>(s.jacobian[2]),
                              static_cast<float>(s.jacobian[3]),
                              static_cast<float>(s.jacobian[4]),
                              static_cast<float>(s.jacobian[5])};
    auto* record = cloud.data.data() + output_index * cloud.point_step;
    std::memcpy(record, values, sizeof(values));
    std::memcpy(record + 56, &s.kind, sizeof(s.kind));
    const uint32_t source = static_cast<uint32_t>(i);
    std::memcpy(record + 60, &source, sizeof(source));
    std::memcpy(record + 64, &s.intensity, sizeof(s.intensity));
    ++output_index;
  }
  cloud.is_dense = true;
  points_->publish(cloud);
  std_msgs::msg::Float64MultiArray metrics;
  metrics.layout.dim.resize(1);
  metrics.layout.dim[0].label =
      "weg_lio_observation_v1:stamp,input,planes,points,leaf_m,scale_m,target_points,"
      "x,y,z,correction_m,correction_deg,speed_mps,pose_cov_trace,map_resolution_m,imu_acc_norm,"
      "imu_gyro_norm";
  const M3 delta = prior_pose.R_.transpose() * pose.R_;
  const double angle =
      std::acos(std::clamp(0.5 * (static_cast<double>(delta.trace()) - 1.0), -1.0, 1.0)) * 180.0 /
      M_PI;
  metrics.data = {frontend.frame().stamp,
                  static_cast<double>(frontend.frame().estimation->size()),
                  static_cast<double>(work.plane_count),
                  0.0,  // v1 协议保留 points 列，恒为 0。
                  config.downsample.adaptive ? adaptive.leaf : config.downsample.voxel_size_m,
                  config.downsample.adaptive ? adaptive.scale : 0.0,
                  config.downsample.adaptive ? adaptive.target : 0.0,
                  pose.t_.x(),
                  pose.t_.y(),
                  pose.t_.z(),
                  (pose.t_ - prior_pose.t_).norm(),
                  angle,
                  state.v.norm(),
                  frontend.filter().GetCov().topLeftCorner<6, 6>().trace(),
                  config.local_map.resolution_m,
                  measurements.imu.empty() ? 0.0 : measurements.imu.back().acc.norm(),
                  measurements.imu.empty() ? 0.0 : measurements.imu.back().gyr.norm()};
  metrics.layout.dim[0].size = metrics.layout.dim[0].stride = metrics.data.size();
  metrics_->publish(metrics);
}

}  // namespace weg_lio
