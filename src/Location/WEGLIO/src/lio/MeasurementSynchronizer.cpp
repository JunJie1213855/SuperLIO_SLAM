#include "lio/MeasurementSynchronizer.h"

#include <cmath>
#include <utility>

namespace weg_lio {
MeasurementSynchronizer::InputStatus MeasurementSynchronizer::pushImu(IMUData sample) {
  if (!std::isfinite(sample.secs) || sample.secs < 0 || !sample.acc.allFinite() ||
      !sample.gyr.allFinite())
    return InputStatus::Invalid;
  const bool rollback = sample.secs < last_imu_time_;
  if (rollback)
    imu_.clear();
  last_imu_time_ = sample.secs;
  imu_.push_back(std::move(sample));
  return rollback ? InputStatus::TimeRollback : InputStatus::Accepted;
}
bool MeasurementSynchronizer::pushLidar(LidarData scan) {
  if (!scan.pc || !std::isfinite(scan.start_time) || !std::isfinite(scan.end_time) ||
      scan.start_time < 0 || scan.end_time < scan.start_time)
    return false;
  lidar_.push_back(std::move(scan));
  return true;
}
bool MeasurementSynchronizer::tryPop(MeasureGroup& measurements) {
  if (lidar_.empty() || imu_.empty())
    return false;
  const auto& scan = lidar_.front();
  if (scan.end_time < last_lidar_time_) {
    lidar_.pop_front();
    return false;
  }
  if (last_imu_time_ < scan.end_time)
    return false;
  measurements.lidar = scan;
  measurements.imu.clear();
  while (!imu_.empty() && imu_.front().secs <= scan.end_time) {
    measurements.imu.push_back(std::move(imu_.front()));
    imu_.pop_front();
  }
  last_lidar_time_ = scan.end_time;
  lidar_.pop_front();
  return true;
}
void MeasurementSynchronizer::reset() {
  imu_.clear();
  lidar_.clear();
  last_imu_time_ = last_lidar_time_ = -1.0;
}
}  // namespace weg_lio
