#pragma once

#include "lio/RelocationRegistration.h"
#include <filesystem>
#include <memory>
#include <vector>

namespace super_lio_slam
{
  struct RelocationCandidate
  {
    std::size_t id;
    double similarity;
    Eigen::Isometry3d world_from_sensor;
    double yaw;
    std::filesystem::path scan;
  };

  class RelocationSession
  {
  public:
    explicit RelocationSession(const std::filesystem::path &directory);
    ~RelocationSession();
    std::size_t size() const;
    std::vector<RelocationCandidate> retrieve(const RegistrationCloud &sensor_scan,
                                              std::size_t limit, double separation) const;

  private:
    struct Data;
    std::unique_ptr<Data> data_;
  };
}
