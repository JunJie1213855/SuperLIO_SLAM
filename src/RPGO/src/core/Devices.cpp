#include "rpgo/core/CoarseRegistration.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <thread>

namespace rpgo {
DeviceInfo detectDevices() {
  DeviceInfo result;
  result.cpu_threads = std::max(1u, std::thread::hardware_concurrency());
  result.cuda_status = "small_gicp uses the CPU";
  return result;
}
void validateRegistrationSettings(const RegistrationSettings &s) {
  const auto &method = s.coarse_registration_method;
  if (method != "none" && method != "kiss_matcher")
    throw std::invalid_argument("coarse_registration_method must be none or kiss_matcher");
  if (method != "none" &&
      (s.coarse_min_inliers < 3 || !std::isfinite(s.coarse_min_ratio) ||
       s.coarse_min_ratio <= 0 || s.coarse_min_ratio > 1 ||
       !std::isfinite(s.coarse_radius) || s.coarse_radius <= 0 ||
       !std::isfinite(s.coarse_max_rmse) || s.coarse_max_rmse <= 0))
    throw std::invalid_argument("Invalid coarse registration quality limits");
  if (method == "kiss_matcher") {
    if (!kissMatcherAvailable())
      throw std::invalid_argument("kiss_matcher requires RPGO_WITH_KISS_MATCHER=ON at build time");
    if (!std::isfinite(s.kiss_matcher_voxel) || s.kiss_matcher_voxel < 0.005 ||
        s.kiss_matcher_max_correspondences < s.coarse_min_inliers ||
        s.kiss_matcher_max_correspondences > 10000)
      throw std::invalid_argument("Invalid KISS-Matcher voxel size or correspondence limits");
  }
  if (s.algorithm != "gicp" && s.algorithm != "gicp_st" && s.algorithm != "vgicp")
    throw std::invalid_argument("registration_algorithm must be gicp, gicp_st or vgicp");
  if (s.device != "cpu")
    throw std::invalid_argument("registration_device must be cpu for small_gicp");
  if (s.num_threads < 1 || s.covariance_neighbors < 4 || s.min_points < 3 ||
      s.max_iterations < 1 || s.min_inliers < 3 || s.max_source < 0 ||
      s.max_target < 0)
    throw std::invalid_argument(
        "Invalid registration point/iteration/thread limits");
  for (const double value :
       {s.voxel, s.voxel_resolution, s.transformation_epsilon,
        s.rotation_epsilon, s.correspondence_distance, s.quality_radius,
        s.max_mse, s.min_information_ratio, s.max_translation,
        s.max_rotation_deg})
    if (!std::isfinite(value) || value <= 0)
      throw std::invalid_argument(
          "Registration scales/quality limits must be finite and positive");
  if (!std::isfinite(s.min_overlap) || !std::isfinite(s.min_current_overlap) ||
      s.min_overlap <= 0 || s.min_overlap >= 1 || s.min_current_overlap <= 0 ||
      s.min_current_overlap >= 1)
    throw std::invalid_argument(
        "Strict overlap limits must be between zero and one");
}
} // namespace rpgo
