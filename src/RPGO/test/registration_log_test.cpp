#include "rpgo/utils/RegistrationLog.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
const std::string red = "\033[1;31m", green = "\033[1;32m", reset = "\033[0m";
void check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}
}
int main() {
  try {
    rpgo::RegistrationSettings settings;
    settings.min_overlap = settings.min_current_overlap = .9;
    rpgo::detail::RegistrationLogContext context{
        50, 435, "odom", Eigen::Matrix4d::Identity(), 1000, 2000, 500};
    rpgo::RegistrationResult result;
    result.reason = "low_overlap";
    result.mse = .1696;
    result.overlap = .259;
    result.current_overlap = .257;
    result.inliers = 378;
    result.information_ratio = std::numeric_limits<double>::quiet_NaN();
    auto line = rpgo::detail::formatRegistrationLog(context, result, settings);
    check(line.find(red + "Rejected" + reset) != line.npos, "Rejected status lacks red color");
    check(line.find(red + "Overlap=0.259(>0.900)" + reset) != line.npos, "Failed overlap not red");
    check(line.find(red + "CurrentOverlap=0.257(>0.900)" + reset) != line.npos, "Current overlap not red");
    check(line.find(red + "MSE=0.1696m2(<0.1000)" + reset) != line.npos, "Measured high MSE not red");
    check(line.find(red + "Inliers=") == line.npos, "Passing inlier count incorrectly red");
    check(line.find("InfoRatio=N/A") != line.npos && line.find(red + "InfoRatio=") == line.npos,
          "Unevaluated information ratio presented as failure");
    check(line.find("Initial=Odom") != line.npos && line.find("Stage=LowOverlap") != line.npos,
          "Fields not title-cased");
    std::cout << line << '\n';

    result.accepted = true;
    result.reason = "accepted";
    result.mse = .01;
    result.overlap = .99;
    result.current_overlap = .98;
    result.information_ratio = .2;
    context.initial = "sc_yaw";
    line = rpgo::detail::formatRegistrationLog(context, result, settings);
    check(line.find(green + "Accept" + reset) != line.npos, "Accept status lacks green color");
    check(line.find(green + "Overlap=") != line.npos && line.find(green + "CurrentOverlap=") != line.npos,
          "Accepted coverage lacks green color");
    check(line.find(red) == line.npos && line.find("Initial=SCYaw") != line.npos,
          "Accepted result has false failure or wrong initial label");
    std::cout << line << '\n';

    result.accepted = false;
    result.reason = "low_overlap";
    result.overlap = settings.min_overlap;
    result.inliers = settings.min_inliers;
    line = rpgo::detail::formatRegistrationLog(context, result, settings);
    check(line.find(red + "Overlap=") != line.npos && line.find(red + "Inliers=") == line.npos,
          "Strict overlap or inclusive count boundary formatted incorrectly");
    result.reason = "high_inlier_mse";
    result.mse = settings.max_mse;
    line = rpgo::detail::formatRegistrationLog(context, result, settings);
    check(line.find(red + "MSE=") != line.npos, "Strict MSE boundary not highlighted");

    result.reason = "few_gicp_points";
    context.source_points = 10;
    context.current_points = 0;
    line = rpgo::detail::formatRegistrationLog(context, result, settings);
    check(line.find(red + "SourcePoints=") != line.npos && line.find(red + "CurrentPoints=") != line.npos,
          "Sparse input failures not highlighted");
    check(line.find("MSE=N/A") != line.npos && line.find("Stage=FewGICPPoints") != line.npos,
          "Sparse input invents quality scores or wrong stage");

    result.reason = "excessive_refinement";
    result.transform(0, 3) = settings.max_translation + 1;
    line = rpgo::detail::formatRegistrationLog(context, result, settings);
    check(line.find(red + "RefinementTranslation=") != line.npos && line.find(red + "RefinementRotation=") == line.npos,
          "Refinement limits highlighted incorrectly");
    result.reason = "degenerate_geometry";
    result.information_ratio = 0;
    line = rpgo::detail::formatRegistrationLog(context, result, settings);
    check(line.find(red + "InfoRatio=") != line.npos, "Measured degenerate information not highlighted");
    std::cout << "PASS colors, strict thresholds, sparse/refinement diagnostics and unavailable scores\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
