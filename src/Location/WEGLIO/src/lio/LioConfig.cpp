#include "lio/LioConfig.h"

#include <cmath>
#include <stdexcept>
#include <string_view>

namespace weg_lio {
namespace {
void require(bool valid, std::string_view name) {
  if (!valid)
    throw std::invalid_argument(std::string("Invalid parameter: ") + std::string(name));
}
bool positive(double value) {
  return std::isfinite(value) && value > 0.0;
}
bool nonnegative(double value) {
  return std::isfinite(value) && value >= 0.0;
}
}  // namespace

void LioConfig::validate() const {
  require(sensor.lidar_type >= 1 && sensor.lidar_type <= 9, "lio.sensor.lidar_type");
  require(sensor.timestamp_unit >= 0 && sensor.timestamp_unit <= 3, "lio.sensor.timestamp_unit");
  require(sensor.filter_rate > 0, "lio.sensor.filter_rate");
  require(nonnegative(sensor.blind_squared) && positive(sensor.max_range_squared) &&
              sensor.max_range_squared > sensor.blind_squared,
          "lio.sensor.blind/maxrange");
  require(positive(sensor.gravity), "lio.sensor.gravity_norm");
  require(positive(sensor.scan_period_s), "lio.sensor.scan_period");
  for (const auto* transform : {&extrinsic.imu_from_lidar, &extrinsic.odom_from_robot}) {
    const auto& rotation = transform->R_;
    require(rotation.allFinite() && transform->t_.allFinite() &&
                (rotation.transpose() * rotation - BASIC::M3::Identity()).norm() < 1e-2 &&
                std::abs(rotation.determinant() - 1.0f) < 1e-2,
            "lio.extrinsic");
  }
  require(filter.num_iterations_ > 0, "lio.kf.kf_max_iterations");
  require(nonnegative(filter.quit_eps_), "lio.kf.kf_quit_eps");
  for (const auto noise :
       {filter.gyro_var_, filter.acce_var_, filter.bias_gyro_var_, filter.bias_acce_var_})
    require(nonnegative(noise), "lio.sensor.imu_noise");
  require(positive(downsample.voxel_size_m), "lio.sensor.voxel_fliter_size");
  if (downsample.adaptive) {
    // Use the same validation as the production controller.
    const AdaptiveVoxelFilter checked(downsample.controller, downsample.voxel_size_m);
  }
  require(dalio.batch_size > 0 && dalio.dense_max_points > 0 && positive(dalio.min_eigenvalue),
          "lio.dalio");
  require(dalio.min_gain >= 0 && dalio.min_gain < 1 && dalio.patience > 0 &&
              dalio.min_batches > 0 && (!dalio.monitor_gain || dalio.enabled) &&
              (!dalio.stop_on_plateau || dalio.monitor_gain), "lio.dalio.weak_gain");
  require(local_map.capacity > 0 && positive(local_map.resolution_m), "lio.hash_map");
  require(output.publish_step > 0, "lio.output.pub_step");
  require(positive(recorder.voxel_size_m), "lio.map.ds_size");
  if (recorder.enabled) {
    require(recorder.save_interval != 0, "lio.map.save_interval");
    require(!recorder.directory.empty(), "lio.map.save_map_dir");
    require(!recorder.filename.empty() &&
                std::filesystem::path(recorder.filename).filename() == recorder.filename &&
                recorder.filename != "." && recorder.filename != "..",
            "lio.map.map_name");
  }
  require(!imu_topic.empty() && !lidar_topic.empty(), "lio.ros.topics");
}
}  // namespace weg_lio
