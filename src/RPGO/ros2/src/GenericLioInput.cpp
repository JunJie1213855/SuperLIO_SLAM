#include "rpgo_ros/LoopBackendNode.hpp"
#include <algorithm>
#include <cmath>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

namespace rpgo_ros
{
  // Generic input uses ordinary PointCloud2 + Odometry. Interpolate odometry at
  // the cloud's exact sensor stamp; never pair differing timestamps as if equal.
  // Both subscribers use the default mutually-exclusive ROS callback group.
  void LoopBackendNode::onOdometry(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    try
    {
      const auto time = stampNs(msg->header.stamp);
      if (msg->header.frame_id != odom_frame_ ||
          msg->child_frame_id != body_frame_)
        throw std::invalid_argument(
            "odometry frame IDs differ from odom_frame_id/body_frame_id");
      // 位姿转换
      poseFromMsg(msg->pose.pose);
      rememberDataStamp(msg->header.stamp);
      if (!odom_buffer_.empty() &&
          time <= stampNs(odom_buffer_.back()->header.stamp))
        return;
      odom_buffer_.push_back(msg);
      while (odom_buffer_.size() > sync_capacity_)
        odom_buffer_.pop_front();
      processClouds();
    }
    catch (const std::exception &e)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                           "RPGO odometry input: %s", e.what());
    }
  }
  void LoopBackendNode::onCloud(
      const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    try
    {
      const auto time = stampNs(msg->header.stamp);
      const auto &expected =
          cloud_coordinates_ == "odom"
              ? odom_frame_
              : (cloud_coordinates_ == "sensor" ? sensor_frame_ : body_frame_);
      if (msg->header.frame_id != expected)
        throw std::invalid_argument(
            "cloud frame_id differs from the configured cloud_coordinates frame");
      if ((last_cloud_stamp_ && time <= *last_cloud_stamp_) ||
          (!cloud_buffer_.empty() &&
           time <= stampNs(cloud_buffer_.back()->header.stamp)))
        return;
      // 点云缓冲区
      cloud_buffer_.push_back(msg);
      if (cloud_buffer_.size() > sync_capacity_)
      {
        cloud_buffer_.pop_front();
        RCLCPP_WARN_THROTTLE(
            get_logger(), diagnostics_clock_, 5000,
            "RPGO cloud sync queue full; dropping oldest unmatched scan");
      }
      processClouds();
    }
    catch (const std::exception &e)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), diagnostics_clock_, 5000,
                           "RPGO cloud input: %s", e.what());
    }
  }
  void LoopBackendNode::processClouds()
  {
    while (!cloud_buffer_.empty() && !odom_buffer_.empty())
    {
      const auto message = cloud_buffer_.front();
      const auto time = stampNs(message->header.stamp);
      // 查找一个点云数据时间戳小的里程计位姿
      auto hi = std::lower_bound(odom_buffer_.begin(), odom_buffer_.end(), time,
                                 [](const auto &odom, std::int64_t t)
                                 {
                                   return stampNs(odom->header.stamp) < t;
                                 });
      if (hi == odom_buffer_.end())
        return; // Wait for an upper bracketing odometry sample.

      // 采集点云对应位姿
      Eigen::Isometry3d odom_from_body;
      std::optional<rpgo::PoseCovariance> pose_covariance;
      if (stampNs((*hi)->header.stamp) == time) // 如果时间戳一致，直接保存
      {
        odom_from_body = poseFromMsg((*hi)->pose.pose);
        const Eigen::Map<const Eigen::Matrix<double, 6, 6, Eigen::RowMajor>> ros_cov(
            (*hi)->pose.covariance.data());
        // Rotate odom-frame fixed axes into body-local right perturbations and
        // swap the ROS [translation, rotation] ordering to GTSAM's ordering.
        rpgo::PoseCovariance to_body = rpgo::PoseCovariance::Zero();
        to_body.topRightCorner<3, 3>() = odom_from_body.linear().transpose();
        to_body.bottomLeftCorner<3, 3>() = odom_from_body.linear().transpose();
        pose_covariance = to_body * ros_cov * to_body.transpose();
      }
      else                                      // 如果时间戳不一致，进行差值
      {
        if (hi == odom_buffer_.begin())
        {
          cloud_buffer_.pop_front();
          RCLCPP_WARN_THROTTLE(
              get_logger(), diagnostics_clock_, 5000,
              "RPGO scan predates retained odometry; cannot interpolate");
          continue;
        }
        // 获取 hi 位姿的前一个位姿
        const auto lo = std::prev(hi);
        const auto lower = stampNs((*lo)->header.stamp),
                   upper = stampNs((*hi)->header.stamp);
        if ((time - lower) * 1e-9 > sync_tolerance_s_ ||
            (upper - time) * 1e-9 > sync_tolerance_s_)
        {
          cloud_buffer_.pop_front();
          RCLCPP_WARN_THROTTLE(
              get_logger(), diagnostics_clock_, 5000,
              "RPGO odometry bracket exceeds sync_tolerance_s; dropping scan");
          continue;
        }

        // 将 hi 和 lo 的位姿进行转换
        const auto a = poseFromMsg((*lo)->pose.pose),
                   b = poseFromMsg((*hi)->pose.pose);
        // 差值比例
        const double alpha = static_cast<double>(time - lower) /
                             static_cast<double>(upper - lower);
        odom_from_body = Eigen::Isometry3d::Identity();
        // 平移差值
        odom_from_body.translation() =
            (1 - alpha) * a.translation() + alpha * b.translation();
        // 旋转 slerp 差值
        odom_from_body.linear() =
            Eigen::Quaterniond(a.rotation())
                .slerp(alpha, Eigen::Quaterniond(b.rotation()))
                .toRotationMatrix();
      }
      cloud_buffer_.pop_front();
      last_cloud_stamp_ = time;
      if (last_keyframe_pose_)
      {
        // 计算当前里程计和上一帧关键帧的平移距离
        const double distance =
            (odom_from_body.translation() - last_keyframe_pose_->translation())
                .norm();
        // 计算当前里程计和上一帧关键帧的旋转距离
        const double angle =
            Eigen::AngleAxisd(last_keyframe_pose_->rotation().transpose() *
                              odom_from_body.rotation())
                .angle();
        // 看是否能够满足关键帧要求
        if (distance < keyframe_distance_ && angle < keyframe_angle_ &&
            (time - *last_keyframe_stamp_) * 1e-9 < keyframe_interval_)
          continue;
      }
      try
      {
        CloudPtr cloud(new Cloud);
        pcl::fromROSMsg(*message, *cloud);
        // World/odom clouds must be put back in the matching body frame so PGO
        // can reposition each historical frame independently. Sensor clouds use
        // the explicit fixed T_body_sensor, never an assumed identity extrinsic.
        if (cloud_coordinates_ != "body")
        {
          const Eigen::Isometry3d transform = cloud_coordinates_ == "odom"
                                                  ? odom_from_body.inverse()
                                                  : body_from_sensor_;
          CloudPtr local(new Cloud);
          pcl::transformPointCloud(*cloud, *local,
                                   transform.matrix().cast<float>().eval());
          cloud = local;
        }
        // Interpolated poses have no corresponding marginal from the frontend.
        const auto result = backend_->ingest(
            {next_keyframe_id_, time, odom_from_body, cloud, pose_covariance});
        if (result.accepted)
        {
          ++next_keyframe_id_;
          last_keyframe_pose_ = odom_from_body;
          last_keyframe_stamp_ = time;
        }
      }
      catch (const std::exception &e)
      {
        RCLCPP_WARN(get_logger(), "Ignoring synchronized RPGO scan: %s",
                    e.what());
      }
      while (odom_buffer_.size() > 2 &&
             stampNs(odom_buffer_[1]->header.stamp) < time)
        odom_buffer_.pop_front();
    }
  }
} // namespace rpgo_ros
