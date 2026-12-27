#include "lio/Registration.h"
#include "lio/RelocationRegistration.h"
#include "rpgo/core/CoarseRegistration.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <pcl/common/transforms.h>
#include <random>
#include <stdexcept>

using namespace super_lio_slam;
void require(bool ok, const char *message) {
  if (!ok)
    throw std::runtime_error(message);
}
Eigen::Isometry3d pose(double yaw, double x, double y) {
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() =
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  t.translation() = Eigen::Vector3d(x, y, 0);
  return t;
}
RegistrationCloud::Ptr one(float x) {
  RegistrationCloud::Ptr cloud(new RegistrationCloud);
  pcl::PointXYZI p;
  p.x = x;
  p.y = 0;
  p.z = 0;
  cloud->push_back(p);
  return cloud;
}
int main() {
  try {
    RegistrationCloud::Ptr target(new RegistrationCloud);
    std::mt19937 rng(47);
    std::uniform_real_distribution<float> random(0, 1);
    for (int box = 0; box < 5; ++box)
      for (int face = 0; face < 6; ++face)
        for (int j = 0; j < 500; ++j) {
          pcl::PointXYZI p;
          Eigen::Vector3f low(box * 2.3f - 5, box % 2 * 3.1f - 3, 0),
              extent(1.5f + box * .2f, 2.1f, 1.0f + box * .4f);
          Eigen::Vector3f v = low + extent.cwiseProduct(Eigen::Vector3f(
                                        random(rng), random(rng), random(rng)));
          v[face / 2] = low[face / 2] + (face % 2) * extent[face / 2];
          p.getVector3fMap() = v;
          target->push_back(p);
        }
    const auto truth = pose(.35, .7, -.4);
    RegistrationCloud::Ptr source(new RegistrationCloud);
    pcl::transformPointCloud(*target, *source,
                             truth.inverse().matrix().cast<float>().eval());
    RegistrationSettings settings;
    settings.voxel = .3;
    settings.min_inliers = 50;
    settings.quality_radius = .6;
    settings.max_mse = .05;
    auto kiss_settings = settings;
    kiss_settings.coarse_registration_method = "kiss_matcher";
    kiss_settings.kiss_matcher_voxel = .3;
    const rpgo::KissMatcherCoarseRegistration matcher;
    if (rpgo::kissMatcherAvailable()) {
      RelocationSnapshot indexed;
      indexed.local_map = source;
      indexed.current_cloud = source;
      indexed.reference = target;
      indexed.coarse_reference = target;
      indexed.world_from_local_guess = truth.matrix();
      const auto relocated = registerRelocation(indexed, kiss_settings, 15, 10);
      require(relocated.registration.accepted && (relocated.registration.transform - truth.matrix()).norm() < .12,
              "Retrieved keyframe did not initialize PCD crop refinement");
      indexed.coarse_reference = one(0);
      const auto rejected = registerRelocation(indexed, kiss_settings, 15, 10);
      require(!rejected.registration.accepted && rejected.registration.reason == "few_points" &&
                  rejected.registration.fine_ms == 0,
              "Sparse retrieved keyframe bypassed coarse validation");
      indexed.coarse_reference.reset();
      require(registerRelocation(indexed, kiss_settings, 15, 10).registration.reason ==
                  "invalid_relocation_candidate",
              "Missing candidate should fail without searching the reference map");
      require(!matcher.align(one(0), one(0), kiss_settings).accepted,
              "KISS accepted sparse input");
    } else {
      require(matcher.align(source, target, kiss_settings).reason == "kiss_matcher_not_built",
              "Missing KISS library was not reported");
    }
    std::cout
        << "PASS: reference-map coarse/fine registration and quality gates"
        << std::endl;
  } catch (const std::exception &error) {
    std::cerr << "FAIL: " << error.what() << std::endl;
    return 1;
  }
}
