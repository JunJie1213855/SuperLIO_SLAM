#pragma once
#include "rpgo/core/Registration.hpp"
#include <functional>
#include <string_view>

namespace rpgo {
struct LoopRegistrationCallbacks {
  std::function<void(std::string_view, const Eigen::Matrix4d &, const RegistrationResult &)> fine;
  std::function<void(std::string_view, const RegistrationResult &)> coarse;
  std::function<void(double)> fine_timing; // One sample for each refinement attempt.
};
// Shared online/offline verification. Source/current are expressed in query
// body coordinates, target in historical body coordinates. Returns T_H_Q.
// A configured coarse registrar supplies the only initial transform for refinement.
RegistrationResult registerLoopCandidate(const RegistrationCloud::ConstPtr &source,
                                         const RegistrationCloud::ConstPtr &target,
                                         const RegistrationCloud::ConstPtr &current,
                                         const RegistrationSettings &settings,
                                         const Eigen::Matrix4d &odom, double descriptor_yaw,
                                         bool solid, const Eigen::Isometry3d &body_from_sensor,
                                         const LoopRegistrationCallbacks &callbacks = {});
} // namespace rpgo
