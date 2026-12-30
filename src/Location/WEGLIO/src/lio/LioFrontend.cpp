#include "lio/LioFrontend.h"

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

using namespace BASIC;
namespace weg_lio {
LioFrontend::LioFrontend(LioConfig config)
    : config_(std::move(config)), observations_(config_.dalio) {
  config_.validate();
  reset();
}
void LioFrontend::reset() {
  filter_ = ESKF(config_.filter);

  // 局部体素地图
  map_ = std::make_shared<LocalVoxelMap>(
      LocalVoxelMap::Options{config_.local_map.resolution_m, config_.local_map.capacity});
  frame_ = {};
  measurements_ = {};
  observations_.reset();
  propagation_states_.clear();
  world_points_.clear();
  world_points_.reserve(21000);
  initial_pose_ = {};
  observation_prior_ = {};
  voxel_filter_.setLeafSize(config_.downsample.voxel_size_m);
  adaptive_filter_.reset();
  if (config_.downsample.adaptive)
    adaptive_filter_ = std::make_unique<AdaptiveVoxelFilter>(config_.downsample.controller,
                                                             config_.downsample.voxel_size_m);
  adaptive_stats_ = {};
  stage_ = Stage::InitializingImu;
  frame_index_ = seed_frames_ = 0;
  initialization_samples_ = 0;
  initialization_gyro_.setZero();
  initialization_accel_.setZero();
  timer_.Clear();
}
void LioFrontend::acceptMeasurements(MeasureGroup measurements) {
  measurements_ = std::move(measurements);
  frame_.stamp = measurements_.lidar.end_time;
  ++frame_index_;
}
bool LioFrontend::processFrame(MeasureGroup measurements, bool capture_diagnostics) {
  acceptMeasurements(std::move(measurements));
  switch (stage_) {
    case Stage::InitializingImu:
      if (initializeStationary())
        stage_ = Stage::SeedingMap;
      return false;
    case Stage::SeedingMap:
      if (seedMap()) {
        filter_.setPredictionEnabled(true);
        stage_ = Stage::Tracking;
      }
      return false;
    case Stage::Tracking:
      break;
  }
  ScopedTimer frame_timer(timer_, "[StateProcess]", config_.timing);
  {
    ScopedTimer timer(timer_, "[undistort]", config_.timing);
    propagateAndDeskew();
  }
  {
    ScopedTimer timer(timer_, "[downsample_avg]", config_.timing);
    downsample();
  }
  {
    ScopedTimer timer(timer_, "[Observe]", config_.timing);
    observe(capture_diagnostics);
  }
  {
    ScopedTimer timer(timer_, "[map_update]", config_.timing);
    updateMap();
  }
  return true;
}
void LioFrontend::observe(bool capture_diagnostics) {
  observation_prior_ = filter_.GetSE3();
  observations_.update(filter_, *map_, frame_.estimation, frame_.mapping, frame_.stamp,
                       capture_diagnostics, config_.timing, timer_);
}
bool LioFrontend::predictImu(const IMUData& sample, DynamicState& imu, DynamicState& robot) {
  return filter_.Predict(sample, imu, robot, config_.extrinsic.odom_from_robot);
}
void LioFrontend::setMap(LocalVoxelMap::Ptr map) {
  if (!map)
    throw std::invalid_argument("Tracking map must not be null");
  map_ = std::move(map);
}
void LioFrontend::changeReferenceFrame(const SE3& transform, double position_variance,
                                       double rotation_variance) {
  filter_.ChangeReferenceFrame(transform, position_variance, rotation_variance);
  initial_pose_ = transform * initial_pose_;
  propagation_states_.clear();
  world_points_.clear();
}
void LioFrontend::limitEstimationPoints(std::size_t maximum) {
  if (maximum == 0)
    throw std::invalid_argument("Scan limit must be positive");
  if (config_.downsample.adaptive || frame_.estimation->size() <= maximum)
    return;
  auto capped = std::make_shared<PointCloudType>();
  capped->reserve(maximum);
  for (std::size_t i = 0; i < maximum; ++i)
    capped->push_back((*frame_.estimation)[i * frame_.estimation->size() / maximum]);
  frame_.estimation = std::move(capped);
  frame_.mapping = frame_.estimation;
}
bool LioFrontend::initializeStationary() {
  // 启动阶段假设静止/低动态：均值陀螺作为零偏，均值加速度用于重力对齐和尺度归一化。
  // 重力只能约束横滚/俯仰；下面的偏航处理是局部参考系约定，并非绝对航向测量。

  for (auto& imu : measurements_.imu) {
    initialization_samples_++;
    initialization_gyro_ += (imu.gyr - initialization_gyro_) / initialization_samples_;
    initialization_accel_ += (imu.acc - initialization_accel_) / initialization_samples_;
  }

  // Collect at least 50 IMU samples before gravity alignment.
  if (initialization_samples_ < 50) {
    return false;
  }

  if (!initialization_accel_.allFinite() || initialization_accel_.norm() < 1e-6)
    return false;
  V3 gravity = -initialization_accel_ * config_.sensor.gravity / initialization_accel_.norm();
  V3 ref_gravity(0, 0, -config_.sensor.gravity);
  M3 init_rot = Quat::FromTwoVectors(gravity, ref_gravity).toRotationMatrix();
  V3 n = init_rot.col(0);
  double yaw = atan2(n(1), n(0));

  M3 R_yaw_inv = Eigen::AngleAxis<scalar>(-yaw, V3::UnitZ()).toRotationMatrix();

  // init_rot represents the IMU orientation after gravity alignment (level orientation).
  // Perform LiDAR leveling correction, then transform the orientation into the robot frame.
  M3 rot = config_.extrinsic.robot_yaw * R_yaw_inv * init_rot;

  ESKF::Options options;
  options.gyro_var_ = config_.filter.gyro_var_;
  options.acce_var_ = config_.filter.acce_var_;
  options.bias_gyro_var_ = config_.filter.bias_gyro_var_;
  options.bias_acce_var_ = config_.filter.bias_acce_var_;
  options.num_iterations_ = config_.filter.num_iterations_;
  options.quit_eps_ = config_.filter.quit_eps_;

  float imu_scale = config_.sensor.gravity / initialization_accel_.norm();
  filter_.SetInitialConditions(options, initialization_gyro_, V3::Zero(), imu_scale, ref_gravity,
                               config_.sensor.gravity);
  auto state = filter_.GetSysState();
  state.R = SO3(rot);
  state.p = config_.extrinsic.odom_from_robot
                .t_;  // By default, the robot frame is used as the reference origin.
  state.timestamp = measurements_.imu.back().secs;
  filter_.SetX(state);
  initial_pose_ = filter_.GetSE3();
  return true;
}

bool LioFrontend::seedMap() {
  // 尚无地图可供匹配时，使用初始位姿与 LiDAR->IMU 外参把启动点云放入前端参考系。
  if (!measurements_.lidar.pc || measurements_.lidar.pc->empty())
    return false;
  seed_frames_++;

  std::size_t ptsize = measurements_.lidar.pc->size();
  world_points_.resize(ptsize);

  const SE3 transform = initial_pose_ * config_.extrinsic.imu_from_lidar;

  tbb::parallel_for(tbb::blocked_range<size_t>(0, ptsize),
                    [&](const tbb::blocked_range<size_t>& r) {
                      for (size_t idx = r.begin(); idx < r.end(); ++idx) {
                        auto& point_pcl = measurements_.lidar.pc->points[idx];
                        V3 point_body(point_pcl.x, point_pcl.y, point_pcl.z);
                        world_points_[idx] = transform * point_body;
                      }
                    });

  map_->insert(world_points_);
  filter_.SetLastObsTime(measurements_.lidar.end_time);

  // Preserve the existing four-scan map bootstrap.
  if (seed_frames_ > 3) {
    return true;
  }
  return false;
}

void LioFrontend::propagateAndDeskew() {
  // 每个点按自己的采样时间补偿，最终统一到本帧结束时刻的 IMU 系 I_end。
  // 保存中间 IMU 状态供插值；扫描末时刻也是后续点到面更新使用的状态时刻。
  frame_.stamp = measurements_.lidar.end_time;
  propagation_states_.clear();
  propagation_states_.emplace_back(filter_.GetDynamicState());
  filter_.SetObsTime(measurements_.lidar.end_time);
  // std::cout << "size of imu :" << measurements_.imu.size() << std::endl;

  // 收集前向传播的状态
  for (auto& imu : measurements_.imu) {
    filter_.Predict(imu);
    propagation_states_.emplace_back(filter_.GetDynamicState());
  }

  // 多前向传播一个 imu 数据，并且收集该状态，用来插值
  if (!measurements_.imu.empty() && filter_.GetTime() < measurements_.lidar.end_time) {
    auto end_imu = measurements_.imu.back();
    end_imu.secs = measurements_.lidar.end_time;
    filter_.Predict(end_imu);
    propagation_states_.emplace_back(filter_.GetDynamicState());
  }

  // 外参获取
  const M3 TLI_R = config_.extrinsic.imu_from_lidar.R_;
  const V3 TLI_t = config_.extrinsic.imu_from_lidar.t_;
  const SE3 T_end = filter_.GetSE3();
  const M3 R_inv = T_end.R_.transpose();
  const V3 T_end_t = T_end.t_;
  const double start_time = measurements_.lidar.start_time;
  auto& raw_pc = measurements_.lidar.pc;

  std::size_t ptsize = raw_pc->points.size();
  frame_.deskewed->resize(ptsize);

  // 并行去畸变
  tbb::parallel_for(
      tbb::blocked_range<size_t>(0, ptsize), [&](const tbb::blocked_range<size_t>& r) {
        M3 R_h, R_t;
        V3 p_h, v_h, acc_t, w_t;
        for (size_t idx = r.begin(); idx < r.end(); ++idx) {
          auto& pt_full = frame_.deskewed->points[idx];
          const auto& pt = raw_pc->points[idx];
          pt_full.intensity = pt.intensity;
          double query_time = start_time + pt.offset_time;
          auto upper = std::upper_bound(
              propagation_states_.begin(), propagation_states_.end(), query_time,
              [](double time, const DynamicState& state) { return time < state.time; });
          const DynamicState* left;
          const DynamicState* right;
          if (upper == propagation_states_.begin()) {
            left = right = &propagation_states_.front();
          } else if (upper == propagation_states_.end()) {
            left = right = &propagation_states_.back();
          } else {
            right = &*upper;
            left = &*std::prev(upper);
          }
          M3 R_i = left->R;
          V3 p_i = left->p;
          const double dt = right->time - left->time;
          if (dt > 1e-9) {
            const double tau = std::clamp(query_time - left->time, 0.0, dt);
            // 旋转 slerp 插值
            R_i = Quat(left->R).slerp(tau / dt, Quat(right->R)).toRotationMatrix();

            // 平移线性插值
            p_i = left->p + left->v * tau + .5f * right->a * tau * tau;
          }
          V3 t_ei = p_i - T_end_t;
          V3 raw(pt.x, pt.y, pt.z);
          // p_Iend = R_end^T [R_i (R_IL p_L + t_IL) + p_i - p_end]。
          // 先经外参进入采样时刻的 IMU 系，再经运动补偿进入统一的帧末 IMU 系。
          V3 eigen_point = R_inv * (R_i * (TLI_R * raw + TLI_t) + t_ei);
          pt_full.x = eigen_point[0];
          pt_full.y = eigen_point[1];
          pt_full.z = eigen_point[2];
        }
      });
  // std::cout << "point size : " << frame_.deskewed->points.size() << "\n";
}

void LioFrontend::downsample() {
  if (!config_.downsample.adaptive) {
    voxel_filter_.setInputCloud(frame_.deskewed);
    voxel_filter_.filter(frame_.estimation);
    frame_.mapping = frame_.estimation;
    return;
  }
  auto output = adaptive_filter_->process(frame_.deskewed, measurements_.lidar.end_time,
                                          config_.extrinsic.imu_from_lidar);
  frame_.estimation = std::move(output.estimation);
  frame_.mapping = std::move(output.mapping);
  adaptive_stats_ = output.stats;
}

void LioFrontend::updateMap() {
  // 使用观测更新后的位姿变换降采样点，地图与 ESKF 始终处于同一个当前参考系。
  const size_t ptsize = frame_.mapping->size();
  if (ptsize == 0)
    return;

  const auto pose = filter_.GetSE3();
  world_points_.resize(ptsize);

  const auto R = pose.R_;
  const auto t = pose.t_;

  for (size_t i = 0; i < ptsize; ++i) {
    // 入图点与观测点的质心通常不同，必须独立读取，不能复用观测缓存的索引。
    const auto& pt = (*frame_.mapping)[i];
    world_points_[i] = R * V3(pt.x, pt.y, pt.z) + t;
  }

  map_->insert(world_points_);
}

}  // namespace weg_lio
