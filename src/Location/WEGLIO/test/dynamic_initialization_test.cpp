#include "lio/DynamicInitialization.h"
#include <iostream>
#include <stdexcept>
using namespace weg_lio;
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
M rotation(double t) {
  return (Eigen::AngleAxisd(.15 * t, V::UnitZ()) *
          Eigen::AngleAxisd(.12 * std::sin(t), V::UnitY()) *
          Eigen::AngleAxisd(.1 * std::cos(.8 * t), V::UnitX()))
      .toRotationMatrix();
}
V position(double t) {
  return V(.8 * t + .1 * std::sin(1.2 * t), .3 * std::cos(.7 * t), .15 * std::sin(.9 * t));
}
V velocity(double t) {
  return V(.8 + .12 * std::cos(1.2 * t), -.21 * std::sin(.7 * t), .135 * std::cos(.9 * t));
}
V acceleration(double t) {
  return V(-.144 * std::sin(1.2 * t), -.147 * std::cos(.7 * t), -.1215 * std::sin(.9 * t));
}
void require(bool ok, const std::string &reason) {
  if (!ok)
    throw std::runtime_error(reason);
}
int main() {
  try {
    const V gravity(.4, -.3, -std::sqrt(9.81 * 9.81 - .25));
    const V bg(.012, -.008, .005), ba(.05, -.03, .02);
    std::deque<IMUData> imu;
    for (int i = 0; i <= 600; ++i) {
      const double t = i * .01;
      IMUData sample;
      sample.secs = t;
      const Eigen::AngleAxisd increment(rotation(t - .0001).transpose() * rotation(t + .0001));
      sample.gyr = (increment.axis() * increment.angle() / .0002 + bg).cast<float>();
      sample.acc = (rotation(t).transpose() * (acceleration(t) - gravity) + ba).cast<float>();
      imu.push_back(sample);
    }
    std::deque<DynamicInitializationFrame> frames;
    for (int i = 0; i <= 30; ++i) {
      const double t = i * .2;
      Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
      pose.linear() = rotation(t);
      pose.translation() = position(t);
      frames.push_back({t, pose});
    }
    const auto result = alignDynamicInitialization(frames, imu, 9.81, V::Zero());
    require(result.ready, result.reason);
    const M align = Eigen::Quaterniond::FromTwoVectors(gravity, V(0, 0, -9.81)).toRotationMatrix();
    const Eigen::AngleAxisd error(result.rotation.transpose() * align * rotation(6));
    require(std::abs(error.angle()) < .03, "initial attitude error");
    require((result.velocity - align * velocity(6)).norm() < .15, "initial moving velocity error");
    require((result.gyro_bias - bg).norm() < .003, "gyro bias error");
    require((result.accel_bias - ba).norm() < .15, "accel bias error");
    require(result.velocity.norm() > .4, "moving start incorrectly initialized with zero velocity");
    auto gap = imu;
    gap.erase(gap.begin() + 250, gap.begin() + 270);
    require(!alignDynamicInitialization(frames, gap, 9.81, V::Zero()).ready, "accepted IMU gap");
    auto bad = frames;
    bad[10].pose.translation() += V(20, 0, 0);
    require(!alignDynamicInitialization(bad, imu, 9.81, V::Zero()).ready,
            "accepted inconsistent LiDAR trajectory");
    bad = frames;
    bad[1].stamp = bad[0].stamp;
    require(!alignDynamicInitialization(bad, imu, 9.81, V::Zero()).ready,
            "accepted duplicate stamp");
    std::cout << "PASS dynamic inertial alignment: rotation_error=" << error.angle()
              << " velocity_error=" << (result.velocity - align * velocity(6)).norm()
              << " gyro_bias_error=" << (result.gyro_bias - bg).norm() << std::endl;
  } catch (const std::exception &e) {
    std::cerr << e.what() << std::endl;
    return 1;
  }
}
