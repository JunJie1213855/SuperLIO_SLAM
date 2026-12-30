#include "lio/DynamicInitialization.h"
#include "lio/Registration.h"
#include <Eigen/Cholesky>
#include <Eigen/QR>
#include <algorithm>
#include <cmath>
#include <pcl/filters/voxel_grid.h>

namespace weg_lio {
namespace {
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
M exp(const V &w) {
  const double a = w.norm();
  return a < 1e-12 ? M::Identity() : Eigen::AngleAxisd(a, w / a).toRotationMatrix();
}
V log(const M &r) {
  const Eigen::AngleAxisd a(r);
  return a.axis() * a.angle();
}
struct Integral {
  M r = M::Identity(), jp = M::Zero(), jv = M::Zero();
  V p = V::Zero(), v = V::Zero();
};
bool integrate(const std::deque<IMUData> &imu, double start, double end, const V &bg,
               Integral &out) {
  if (imu.size() < 2 || start < imu.front().secs || end > imu.back().secs + .02 || end <= start)
    return false;
  double t = start;
  auto k = std::upper_bound(imu.begin(), imu.end(), t,
                            [](double s, const auto &u) { return s < u.secs; });
  std::size_t i = std::max<std::size_t>(1, k - imu.begin());
  while (t < end - 1e-9) {
    while (i < imu.size() && imu[i].secs <= t + 1e-9)
      ++i;
    const auto &a = imu[std::min(i - 1, imu.size() - 1)];
    const auto &b = imu[std::min(i, imu.size() - 1)];
    const double next = i < imu.size() ? std::min(end, b.secs) : end, dt = next - t;
    if (dt <= 0 || dt > .05 || b.secs - a.secs > .05)
      return false;
    const double weight =
        b.secs > a.secs ? std::clamp(((t + next) * .5 - a.secs) / (b.secs - a.secs), 0., 1.) : 0.;
    const V acceleration = (1 - weight) * a.acc.cast<double>() + weight * b.acc.cast<double>();
    const V w = (1 - weight) * a.gyr.cast<double>() + weight * b.gyr.cast<double>() - bg;
    const M mid = out.r * exp(w * (dt * .5));
    out.p += out.v * dt + .5 * mid * acceleration * dt * dt;
    out.jp += out.jv * dt + .5 * mid * dt * dt;
    out.v += mid * acceleration * dt;
    out.jv += mid * dt;
    out.r = out.r * exp(w * dt);
    t = next;
  }
  return true;
}
} // namespace
DynamicInitializationResult
alignDynamicInitialization(const std::deque<DynamicInitializationFrame> &frames,
                           const std::deque<IMUData> &imu, double gravity, const V &bias_prior) {
  DynamicInitializationResult result;
  const int n = frames.size();
  if (n < 6 || !std::isfinite(gravity) || gravity <= 0 || !bias_prior.allFinite()) {
    result.reason = "insufficient_or_invalid_alignment_input";
    return result;
  }
  for (int i = 0; i < n; ++i) {
    if (!frames[i].pose.matrix().allFinite() || (i && frames[i].stamp <= frames[i - 1].stamp)) {
      result.reason = "invalid_lidar_trajectory";
      return result;
    }
  }
  V bg = V::Zero();
  std::vector<Integral> pre(n - 1);
  // Align integrated angular increments with independent LiDAR rotations.
  for (int iteration = 0; iteration < 5; ++iteration) {
    M h = M::Zero();
    V b = V::Zero();
    double error = 0;
    for (int i = 0; i < n - 1; ++i) {
      Integral z;
      if (!integrate(imu, frames[i].stamp, frames[i + 1].stamp, bg, z)) {
        result.reason = "imu_gap_or_missing_coverage";
        return result;
      }
      const M observed = frames[i].pose.rotation().transpose() * frames[i + 1].pose.rotation();
      const V residual = log(z.r.transpose() * observed);
      M j;
      for (int axis = 0; axis < 3; ++axis) {
        V perturbed = bg;
        perturbed[axis] += 1e-5;
        Integral q;
        if (!integrate(imu, frames[i].stamp, frames[i + 1].stamp, perturbed, q))
          return result;
        j.col(axis) = (log(q.r.transpose() * observed) - residual) / 1e-5;
      }
      h += j.transpose() * j;
      b -= j.transpose() * residual;
      error += residual.squaredNorm();
    }
    const V step = h.ldlt().solve(b);
    if (!step.allFinite()) {
      result.reason = "gyro_alignment_singular";
      return result;
    }
    bg += step;
    result.rotation_rms = std::sqrt(error / (n - 1));
    if (step.norm() < 1e-6)
      break;
  }
  if (bg.norm() > .2 || result.rotation_rms > .04) {
    result.reason = "gyro_alignment_inconsistent";
    return result;
  }
  // Position/velocity equations retain metric LiDAR scale. An accel-bias prior
  // regularizes unobservable bias components, including straight-line motion.
  const int columns = 3 * n + 6, rows = 6 * (n - 1) + 3;
  Eigen::MatrixXd a = Eigen::MatrixXd::Zero(rows, columns);
  Eigen::VectorXd b = Eigen::VectorXd::Zero(rows);
  for (int i = 0; i < n - 1; ++i) {
    if (!integrate(imu, frames[i].stamp, frames[i + 1].stamp, bg, pre[i])) {
      result.reason = "imu_gap_or_missing_coverage";
      return result;
    }
    const double dt = frames[i + 1].stamp - frames[i].stamp;
    const M r = frames[i].pose.rotation();
    a.block<3, 3>(6 * i, 3 * i) = M::Identity() * dt;
    a.block<3, 3>(6 * i, 3 * n) = M::Identity() * (.5 * dt * dt);
    a.block<3, 3>(6 * i, 3 * n + 3) = -r * pre[i].jp;
    b.segment<3>(6 * i) =
        frames[i + 1].pose.translation() - frames[i].pose.translation() - r * pre[i].p;
    a.block<3, 3>(6 * i + 3, 3 * i) = -M::Identity();
    a.block<3, 3>(6 * i + 3, 3 * (i + 1)) = M::Identity();
    a.block<3, 3>(6 * i + 3, 3 * n) = -M::Identity() * dt;
    a.block<3, 3>(6 * i + 3, 3 * n + 3) = r * pre[i].jv;
    b.segment<3>(6 * i + 3) = r * pre[i].v;
    a.middleRows(6 * i, 3) /= .05;
    b.segment<3>(6 * i) /= .05;
    a.middleRows(6 * i + 3, 3) /= .2;
    b.segment<3>(6 * i + 3) /= .2;
  }
  a.bottomRightCorner<3, 3>() = M::Identity() / .3;
  b.tail<3>() = bias_prior / .3;
  auto qr = a.colPivHouseholderQr();
  if (qr.rank() < columns) {
    result.reason = "inertial_alignment_singular";
    return result;
  }
  Eigen::VectorXd x = qr.solve(b);
  V g = x.segment<3>(3 * n);
  if (!x.allFinite() || g.norm() < 7 || g.norm() > 12) {
    result.reason = "invalid_gravity_estimate";
    return result;
  }
  g = g.normalized() * gravity;
  x.segment<3>(3 * n) = g;
  for (int iteration = 0; iteration < 5; ++iteration) {
    const V u = g.unitOrthogonal(), v = g.normalized().cross(u);
    Eigen::Matrix<double, 3, 2> tangent;
    tangent << u, v;
    Eigen::MatrixXd lift = Eigen::MatrixXd::Zero(columns, columns - 1);
    lift.topLeftCorner(3 * n, 3 * n).setIdentity();
    lift.block<3, 2>(3 * n, 3 * n) = tangent;
    lift.bottomRightCorner<3, 3>().setIdentity();
    const Eigen::VectorXd dx = (a * lift).colPivHouseholderQr().solve(b - a * x);
    if (!dx.allFinite()) {
      result.reason = "gravity_refinement_failed";
      return result;
    }
    x += lift * dx;
    g = x.segment<3>(3 * n).normalized() * gravity;
    x.segment<3>(3 * n) = g;
    if (dx.norm() < 1e-5)
      break;
  }
  const Eigen::VectorXd residual = a * x - b;
  double pe = 0, ve = 0;
  for (int i = 0; i < n - 1; ++i) {
    pe += residual.segment<3>(6 * i).squaredNorm() * .05 * .05;
    ve += residual.segment<3>(6 * i + 3).squaredNorm() * .2 * .2;
  }
  result.position_rms = std::sqrt(pe / (n - 1));
  result.velocity_rms = std::sqrt(ve / (n - 1));
  result.accel_bias = x.tail<3>();
  result.gyro_bias = bg;
  if (result.position_rms > .15 || result.velocity_rms > .5 || result.accel_bias.norm() > 1.) {
    result.reason = "inertial_alignment_residual_exceeded";
    return result;
  }
  const M alignment = Eigen::Quaterniond::FromTwoVectors(g, V(0, 0, -gravity)).toRotationMatrix();
  result.rotation = alignment * frames.back().pose.rotation();
  result.velocity = alignment * x.segment<3>(3 * (n - 1));
  if (!result.rotation.allFinite() || !result.velocity.allFinite() || result.velocity.norm() > 30) {
    result.reason = "invalid_initial_state";
    return result;
  }
  result.ready = true;
  result.reason = "lidar_imu_alignment_pass";
  return result;
}
DynamicInitializationResult DynamicInitialization::add(const MeasureGroup &measurements,
                                                       const Eigen::Isometry3d &extrinsic,
                                                       double gravity, const V &bias_prior) {
  for (const auto &sample : measurements.imu)
    if (sample.acc.allFinite() && sample.gyr.allFinite() &&
        (imu_.empty() || sample.secs > imu_.back().secs))
      imu_.push_back(sample);
  DynamicInitializationResult result;
  if (imu_.size() < 2) {
    result.reason = "collecting_imu";
    return result;
  }
  BASIC::CloudPtr cloud(new BASIC::PointCloudType);
  V angular = imu_.back().gyr.cast<double>();
  const double end = measurements.lidar.end_time;
  for (const auto &p : *measurements.lidar.pc) {
    if (!p.getVector3fMap().allFinite())
      continue;
    V body = extrinsic * p.getVector3fMap().cast<double>();
    const double offset = measurements.lidar.start_time + static_cast<double>(p.offset_time) - end;
    // Point timestamps are converted to seconds by ROSWrapper.
    body = exp(angular * offset) * body + last_velocity_ * offset;
    BASIC::PointType q;
    q.getVector3fMap() = body.cast<float>();
    q.intensity = p.intensity;
    cloud->push_back(q);
  }
  BASIC::CloudPtr sampled(new BASIC::PointCloudType);
  pcl::VoxelGrid<BASIC::PointType> filter;
  filter.setLeafSize(voxel, voxel, voxel);
  filter.setInputCloud(cloud);
  filter.filter(*sampled);
  if (sampled->size() < 200) {
    result.reason = "insufficient_lidar_points";
    return result;
  }
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  if (previous_) {
    rpgo::RegistrationSettings settings;
    settings.algorithm = "gicp";
    settings.num_threads = 2;
    settings.voxel = voxel;
    settings.min_points = 100;
    settings.max_source = 10000;
    settings.max_target = 10000;
    settings.max_iterations = 30;
    settings.correspondence_distance = 2.;
    settings.quality_radius = .6;
    settings.min_overlap = .5;
    settings.min_current_overlap = .5;
    settings.min_inliers = 150;
    settings.max_mse = .15;
    settings.min_information_ratio = 1e-6;
    settings.max_translation = 3.;
    settings.max_rotation_deg = 30.;
    rpgo::RegistrationResult guess;
    guess.accepted = true;
    Integral delta;
    if (integrate(imu_, frames_.back().stamp, end, V::Zero(), delta))
      guess.transform.topLeftCorner<3, 3>() = delta.r;
    guess.transform.topRightCorner<3, 1>() = last_velocity_ * (end - frames_.back().stamp);
    const auto checked = rpgo::refineRegister(sampled, previous_, sampled, settings, guess);
    if (!checked.accepted) {
      frames_.clear();
      last_velocity_.setZero();
      result.reason = "lidar_odometry_" + checked.reason;
    } else {
      pose = frames_.back().pose * Eigen::Isometry3d(checked.transform);
      last_velocity_ = pose.rotation().transpose() *
                       (pose.translation() - frames_.back().pose.translation()) /
                       (end - frames_.back().stamp);
    }
  }
  previous_ = sampled;
  frames_.push_back({end, pose});
  while (frames_.size() > 1000 || (frames_.size() > 1 && end - frames_.front().stamp > 10.))
    frames_.pop_front();
  while (imu_.size() > 2 && imu_[1].secs < frames_.front().stamp - .05)
    imu_.pop_front();
  if (result.reason.empty())
    result.reason = "collecting_lidar_imu_window";
  if (frames_.size() < static_cast<std::size_t>(min_frames) ||
      end - frames_.front().stamp < min_duration)
    return result;
  std::deque<DynamicInitializationFrame> keyframes;
  for (const auto &frame : frames_) {
    if (keyframes.empty() || frame.stamp - keyframes.back().stamp >= 0.25)
      keyframes.push_back(frame);
  }
  if (keyframes.back().stamp != frames_.back().stamp)
    keyframes.push_back(frames_.back());
  return alignDynamicInitialization(keyframes, imu_, gravity, bias_prior);
}
} // namespace weg_lio
