#pragma once

#include "rpgo/core/Registration.hpp"
#include <string_view>

namespace rpgo::detail {
struct RegistrationLogContext {
  std::size_t historical;
  std::size_t query;
  std::string_view initial;
  Eigen::Matrix4d initial_transform;
  std::size_t source_points;
  std::size_t target_points;
  std::size_t current_points;
};
// ANSI colors are intentional even under ros2 launch/tee, which capture stdout.
std::string formatRegistrationLog(const RegistrationLogContext& context,
                                  const RegistrationResult& result,
                                  const RegistrationSettings& settings);
}  // namespace rpgo::detail
