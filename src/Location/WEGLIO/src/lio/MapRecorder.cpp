#include "lio/MapRecorder.h"

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>

#include <chrono>
#include <stdexcept>
#include <system_error>

namespace weg_lio {
namespace {
void savePcd(const std::filesystem::path& path, const BASIC::PointCloudType& cloud) {
  if (pcl::io::savePCDFileBinary(path.string(), cloud) < 0)
    throw std::runtime_error("Cannot write PCD: " + path.string());
}
}  // namespace
MapRecorder::MapRecorder(MapRecorderConfig config) : config_(std::move(config)) {
  if (config_.enabled && config_.save_interval == 0)
    throw std::invalid_argument("lio.map.save_interval must be positive or negative (in-memory)");
}
SaveResult MapRecorder::record(const FrameData& frame, const NavState& state) {
  if (!config_.enabled)
    return {};
  if (finished_)
    return {false, "Cannot record after finalizing the map"};
  try {
    BASIC::PointCloudType world;
    pcl::transformPointCloud(*(config_.filter ? frame.mapping : frame.deskewed), world,
                             state.GetSE3().matrix());
    if (!world.empty()) {
      *pending_ += world;
      ++pending_scans_;
    }
    if (config_.save_interval > 0 &&
        pending_scans_ >= static_cast<std::size_t>(config_.save_interval))
      flush();
    return {};
  } catch (const std::exception& error) {
    return {false, error.what()};
  }
}
void MapRecorder::flush() {
  if (pending_->empty())
    return;
  if (fragments_directory_.empty()) {
    // A private session directory avoids deleting or merging another run's fragments.
    const auto base = config_.directory / "PCD";
    std::filesystem::create_directories(base);
    const auto token = std::chrono::steady_clock::now().time_since_epoch().count();
    for (std::size_t suffix = 0;; ++suffix) {
      const auto candidate = base / ("run_" + std::to_string(token) + "_" + std::to_string(suffix));
      if (std::filesystem::create_directory(candidate)) {
        fragments_directory_ = candidate;
        break;
      }
    }
  }
  const auto path = fragments_directory_ / ("scans_" + std::to_string(fragments_.size()) + ".pcd");
  savePcd(path, *pending_);
  fragments_.push_back(path);
  pending_->clear();
  pending_scans_ = 0;
}
void MapRecorder::writeFinal(const BASIC::CloudPtr& cloud, bool filter) {
  BASIC::PointCloudType output;
  if (filter) {
    pcl::VoxelGrid<BASIC::PointType> voxel;
    voxel.setLeafSize(config_.voxel_size_m, config_.voxel_size_m, config_.voxel_size_m);
    voxel.setInputCloud(cloud);
    voxel.filter(output);
  } else
    output = *cloud;
  if (output.empty())
    return;
  output.width = output.size();
  output.height = 1;
  output.is_dense = false;
  std::filesystem::create_directories(config_.directory);
  const auto target = config_.directory / config_.filename;
  const auto temporary = config_.directory / (config_.filename + ".tmp.pcd");
  savePcd(temporary, output);
  std::filesystem::rename(temporary, target);
}
SaveResult MapRecorder::finish() {
  if (!config_.enabled || finished_)
    return {};
  try {
    if (config_.save_interval > 0) {
      flush();
      auto merged = std::make_shared<BASIC::PointCloudType>();
      for (const auto& path : fragments_) {
        BASIC::PointCloudType fragment;
        if (pcl::io::loadPCDFile<BASIC::PointType>(path.string(), fragment) < 0)
          throw std::runtime_error("Cannot read PCD fragment: " + path.string());
        *merged += fragment;
      }
      writeFinal(merged, config_.filter);
    } else {
      // Preserve the legacy in-memory final-save voxel filtering.
      writeFinal(pending_, true);
    }
    finished_ = true;
    return {};
  } catch (const std::exception& error) {
    return {false, error.what()};
  }
}
}  // namespace weg_lio
