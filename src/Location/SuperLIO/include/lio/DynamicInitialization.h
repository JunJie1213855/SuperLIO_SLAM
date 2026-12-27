#pragma once
#include "common/ds.h"
#include <Eigen/Geometry>
#include <deque>
#include <string>

namespace LI2Sup {
// Metric LiDAR odometry defines a free local frame. IMU factors estimate the
// velocities, gravity and biases in that frame, with an explicit accel-bias prior.
struct DynamicInitializationResult {
  bool ready = false;
  std::string reason;
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
  Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();
  double position_rms = 0, velocity_rms = 0, rotation_rms = 0;
};
struct DynamicInitializationFrame {
  double stamp;
  Eigen::Isometry3d pose;
};
// Also exposed independently for deterministic inertial-alignment tests.
DynamicInitializationResult
alignDynamicInitialization(const std::deque<DynamicInitializationFrame> &frames,
                           const std::deque<IMUData> &imu, double gravity,
                           const Eigen::Vector3d &accel_bias_prior);

class DynamicInitialization {
public:
  double min_duration = 3.0;
  int min_frames = 12;
  double voxel = 0.5;
  DynamicInitializationResult add(const MeasureGroup &measures,
                                  const Eigen::Isometry3d &body_from_sensor, double gravity,
                                  const Eigen::Vector3d &accel_bias_prior);
  BASIC::CloudPtr bodyCloud() const { return previous_; }
  std::size_t frames() const { return frames_.size(); }

private:
  std::deque<DynamicInitializationFrame> frames_;
  std::deque<IMUData> imu_;
  BASIC::CloudPtr previous_;
  Eigen::Vector3d last_velocity_ = Eigen::Vector3d::Zero();
};
} // namespace LI2Sup
