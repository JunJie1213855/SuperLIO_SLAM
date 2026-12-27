#include "lio/super_lio.h"

#include <pcl/common/transforms.h>

#include <stdexcept>

using namespace BASIC;
namespace LI2Sup {
namespace {
const LioConfig& requireConfig(const ROSWrapper::Ptr& adapter) {
  if (!adapter)
    throw std::invalid_argument("SuperLIO requires a ROS adapter");
  return adapter->config();
}
}  // namespace
SuperLIO::SuperLIO(ROSWrapper::Ptr adapter)
    : adapter_(std::move(adapter)),
      frontend_(std::make_shared<LioFrontend>(requireConfig(adapter_))),
      diagnostics_(std::make_shared<ObservationPublisher>(*adapter_)),
      recorder_(frontend_->config().recorder) {
  const std::weak_ptr<LioFrontend> weak_frontend = frontend_;
  adapter_->setImuPredictor(
      [weak_frontend](const IMUData& sample, DynamicState& imu, DynamicState& robot) {
        const auto frontend = weak_frontend.lock();
        return frontend && frontend->predictImu(sample, imu, robot);
      });
  const std::weak_ptr<ObservationPublisher> weak_diagnostics = diagnostics_;
  frontend_->observations().setIterationSink([weak_diagnostics](const ObservationIteration& event) {
    if (const auto publisher = weak_diagnostics.lock())
      publisher->publishIteration(event);
  });
  RCLCPP_INFO(adapter_->get_logger(), "LIO downsample: mode=%s initial_leaf=%.3f m",
              frontend_->config().downsample.adaptive ? "adaptive" : "fixed",
              frontend_->config().downsample.voxel_size_m);
}
void SuperLIO::process() {
  MeasureGroup measurements;
  if (!adapter_->sync_measure(measurements))
    return;
  ScopedTimer frame_timer(
      frontend_->timer(), "[frame_total]",
      frontend_->config().timing && frontend_->stage() == LioFrontend::Stage::Tracking);
  // 核心处理 frontend 其实做了所有的事情，包括初始化、去畸变、观测更新 这些事情
  if (!frontend_->processFrame(std::move(measurements), diagnostics_->wanted()))
    return;
  publishObservationDiagnostics();
  reportDownsample();
  ScopedTimer timer(frontend_->timer(), "[Output]", frontend_->config().timing);
  publishOutput();
  const auto saved = recorder_.record(frontend_->frame(), frontend_->filter().GetNavState());
  if (!saved)
    RCLCPP_ERROR(adapter_->get_logger(), "Map recording failed: %s", saved.error.c_str());
}
void SuperLIO::publishObservationDiagnostics() {
  if (diagnostics_->wanted())
    diagnostics_->publish(*frontend_);
  const auto& summary = frontend_->observations().workspace();
  if (frontend_->config().dalio.enabled && summary.input_points > 0)
    RCLCPP_INFO_THROTTLE(
        adapter_->get_logger(), *adapter_->get_clock(), 2000,
        "DALIO: pool=%zu selected=%zu valid=%zu dense=%d lambda_min=%.6f weak=%d threshold=%.3f",
        summary.input_points, summary.selected_points, summary.plane_count, summary.dense,
        summary.min_eigenvalue, summary.weak_dimensions, frontend_->config().dalio.min_eigenvalue);
}
void SuperLIO::reportDownsample() {
  if (!frontend_->config().downsample.adaptive)
    return;
  const auto& s = frontend_->adaptiveStats();
  if (s.time_reset)
    RCLCPP_WARN(adapter_->get_logger(),
                "Adaptive voxel history reset: invalid/repeated/backward scan time");
  if (s.updated && (last_adaptive_log_time_ < 0 || s.time_reset ||
                    frontend_->frame().stamp - last_adaptive_log_time_ >= 5.0)) {
    // 用传感器时间限频；即使未启用 /clock 也能稳定观察控制器工作状态。
    RCLCPP_INFO(
        adapter_->get_logger(),
        "Adaptive voxel: input=%zu probe=%zu estimation=%zu mapping=%zu skipped=%zu "
        "median=%.2f scale=%.2f target=%.0f leaf=%.3f->%.3f m dt=%.4f filter=%.2f ms clamped=%d",
        s.input, s.probe, s.estimation, s.mapping, s.skipped, s.median, s.scale, s.target,
        s.previous_leaf, s.leaf, s.dt, s.filter_ms, s.clamped);
    last_adaptive_log_time_ = frontend_->frame().stamp;
  }
}
SaveResult SuperLIO::saveMap() {
  auto result = recorder_.finish();
  if (!result)
    RCLCPP_ERROR(adapter_->get_logger(), "Map save failed: %s", result.error.c_str());
  return result;
}
void SuperLIO::printTimeRecord() {
  RCLCPP_INFO(adapter_->get_logger(), "LIO frames: synchronized=%llu observations=%llu",
              static_cast<unsigned long long>(frontend_->frameIndex()),
              static_cast<unsigned long long>(frontend_->observations().scanCount()));
  if (frontend_->config().timing)
    frontend_->timer().PrintAll();
}
void SuperLIO::publishOutput() {
  const auto& config_ = frontend_->config();
  const auto& frame = frontend_->frame();
  auto state = frontend_->filter().GetNavState();
  adapter_->pub_odom(state);
  if (adapter_->localMapWanted() &&
      (last_local_map_stamp_ < 0 || state.timestamp < last_local_map_stamp_ ||
       state.timestamp - last_local_map_stamp_ >= 1.0)) {
    std::vector<float> xyz;
    frontend_->map()->getMap(xyz);
    adapter_->publishLocalMap(xyz, state.timestamp);
    last_local_map_stamp_ = state.timestamp;
  }

  Eigen::Matrix4f transformation = Eigen::Matrix4f::Identity();
  transformation.block<3, 3>(0, 0) = state.R.R_.cast<float>();
  transformation.block<3, 1>(0, 3) = state.p.cast<float>();

  // Keep this full, deskewed scan separate from the voxel-filtered points
  // used by Observe().
  CloudPtr dense_world(new PointCloudType());
  if (config_.output.dense && frame.deskewed && !frame.deskewed->empty()) {
    pcl::transformPointCloud(*frame.deskewed, *dense_world, transformation);
    adapter_->pub_cloud_world_dense(dense_world, state.timestamp);
  }

  if (config_.output.map) {
    int& count = output_count_;
    count++;
    if (count % config_.output.publish_step != 0) {
      return;
    }
    count = 0;
    if (config_.output.dense) {
      if (!dense_world->empty()) {
        adapter_->pub_cloud_world(dense_world, state.timestamp);
      }
    } else {
      CloudPtr world_pc(new PointCloudType());
      pcl::transformPointCloud(*frame.estimation, *world_pc, transformation);
      adapter_->pub_cloud_world(world_pc, state.timestamp);
    }
  }
}

}  // namespace LI2Sup
