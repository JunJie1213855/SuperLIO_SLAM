#pragma once

#include "rpgo/core/Backend.hpp"
#include "solid/extractor.hpp"
#include "Scancontext.h"
#include <filesystem>
#include <map>

namespace rpgo
{
  using LoopMeasurements = std::map<std::pair<std::size_t, std::size_t>, Eigen::Isometry3d>;
  solid::Config solidConfig(const Settings &settings);
  SCManager scanContext(const Settings &settings);
  solid::Descriptor describeSolid(const solid::Extractor &extractor, const Cloud &cloud);

  class SessionRecorder
  {
  public:
    explicit SessionRecorder(const Settings &settings);
    void add(std::size_t index, const Cloud &body_cloud);
    void finish(const Snapshot &state, const LoopMeasurements &measurements, double map_voxel_size) const;

  private:
    const Settings &settings_;
    const std::filesystem::path directory_;
    solid::Extractor extractor_;
  };
}
