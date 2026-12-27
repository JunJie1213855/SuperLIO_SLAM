#include "rpgo/core/CoarseRegistration.hpp"

#ifdef RPGO_HAS_KISS_MATCHER
#include <kiss_matcher/KISSMatcher.hpp>
#include <chrono>
#include <cmath>
#include <limits>
#endif

namespace rpgo {

bool kissMatcherAvailable() {
#ifdef RPGO_HAS_KISS_MATCHER
  return true;
#else
  return false;
#endif
}

RegistrationResult KissMatcherCoarseRegistration::align(
    const RegistrationCloud::ConstPtr &source, const RegistrationCloud::ConstPtr &target,
    const RegistrationSettings &settings) const {
  RegistrationResult result;
#ifndef RPGO_HAS_KISS_MATCHER
  (void)source;
  (void)target;
  (void)settings;
  result.reason = "kiss_matcher_not_built";
  return result;
#else
  const auto start = std::chrono::steady_clock::now();
  auto finish = [&](const char *reason) {
    result.reason = reason;
    result.coarse_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();
    return result;
  };

  const auto points = [](const RegistrationCloud::ConstPtr &cloud) {
    std::vector<Eigen::Vector3f> xyz;
    if (cloud) {
      xyz.reserve(cloud->size());
      for (const auto &point : *cloud)
        if (point.getVector3fMap().allFinite())
          xyz.push_back(point.getVector3fMap());
    }
    return xyz;
  };
  const auto source_xyz = points(source), target_xyz = points(target);
  const auto minimum = static_cast<std::size_t>(settings.min_points);
  if (source_xyz.size() < minimum || target_xyz.size() < minimum)
    return finish("few_points");

  kiss_matcher::KISSMatcherConfig config(static_cast<float>(settings.kiss_matcher_voxel),
      true, false, 1.0f, settings.kiss_matcher_max_correspondences);
  // A fresh solver prevents a sparse match from returning a previous candidate's state.
  kiss_matcher::KISSMatcher matcher(config);
  const auto &[source_matches, target_matches] = matcher.match(source_xyz, target_xyz);
  result.pairs = source_matches.size();
  const auto min_inliers = static_cast<std::size_t>(settings.coarse_min_inliers);
  if (result.pairs < min_inliers)
    return finish("few_kiss_matcher_pairs");

  Eigen::Matrix<double, 3, Eigen::Dynamic> src(3, result.pairs), dst(3, result.pairs);
  for (std::size_t i = 0; i < result.pairs; ++i) {
    src.col(i) = source_matches[i].cast<double>();
    dst.col(i) = target_matches[i].cast<double>();
  }
  const auto solution = matcher.solve(src, dst);
  result.transform.block<3, 3>(0, 0) = solution.rotation;
  result.transform.block<3, 1>(0, 3) = solution.translation;
  if (!solution.valid || !validRigidTransform(result.transform))
    return finish("invalid_kiss_matcher_transform");

  double squared_error = 0;
  const double radius2 = settings.coarse_radius * settings.coarse_radius;
  for (Eigen::Index i = 0; i < src.cols(); ++i) {
    const double error = (solution.rotation * src.col(i) + solution.translation - dst.col(i)).squaredNorm();
    if (error <= radius2) {
      ++result.coarse_inliers;
      squared_error += error;
    }
  }
  result.coarse_rmse = result.coarse_inliers ? std::sqrt(squared_error / result.coarse_inliers)
                                            : std::numeric_limits<double>::infinity();
  if (matcher.getNumFinalInliers() < min_inliers || result.coarse_inliers < min_inliers ||
      static_cast<double>(result.coarse_inliers) / result.pairs < settings.coarse_min_ratio)
    return finish("few_coarse_inliers");
  if (result.coarse_rmse > settings.coarse_max_rmse)
    return finish("coarse_rmse_exceeded");
  result.accepted = true;
  return finish("coarse_pass");
#endif
}

} // namespace rpgo
