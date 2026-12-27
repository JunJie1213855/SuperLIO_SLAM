#include "rpgo/utils/RegistrationLog.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace rpgo::detail {
namespace {
constexpr auto red = "\033[1;31m";
constexpr auto green = "\033[1;32m";
constexpr auto reset = "\033[0m";
std::string color(const std::string& text, const char* code) {
  return *code ? code + text + reset : text;
}
std::string number(double value, int precision) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(precision) << value;
  return out.str();
}
std::string title(std::string_view value) {
  if (value == "kiss_matcher") return "KISS-Matcher";
  std::string output;
  std::size_t start = 0;
  while (start < value.size()) {
    const auto end = value.find('_', start);
    std::string part(value.substr(start, end == value.npos ? end : end - start));
    if (part == "gicp" || part == "vgicp" || part == "ndt" || part == "mse" || part == "sc" || part == "st")
      for (auto& c : part) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    else if (!part.empty()) part[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(part[0])));
    output += part;
    if (end == value.npos) break;
    start = end + 1;
  }
  return output;
}
}  // namespace

std::string formatRegistrationLog(const RegistrationLogContext& c,
                                  const RegistrationResult& r,
                                  const RegistrationSettings& s) {
  std::ostringstream out;
  out << "GICP " << c.historical << " -> " << c.query << ' '
      << color(r.accepted ? "Accept" : "Rejected", r.accepted ? green : red) << ':';
  const auto field = [&](const char* label, const std::string& text, const char* code = "") {
    out << ' ' << color(std::string(label) + '=' + text, code);
  };
  field("Initial", title(c.initial), r.reason == "invalid_initial_transform" ? red : "");
  // Quality is computed before these exits; earlier failures have no scores.
  const bool quality = r.accepted || r.reason == "low_overlap" ||
                       r.reason == "high_inlier_mse" || r.reason == "degenerate_geometry";
  field("MSE", quality ? number(r.mse, 4) + "m2(<" + number(s.max_mse, 4) + ')' : "N/A",
        quality && !(r.mse < s.max_mse) ? red : "");
  field("Overlap", quality ? number(r.overlap, 3) + "(>" + number(s.min_overlap, 3) + ')' : "N/A",
        r.accepted ? green : quality && !(r.overlap > s.min_overlap) ? red : "");
  field("CurrentOverlap", quality ? number(r.current_overlap, 3) + "(>" + number(s.min_current_overlap, 3) + ')' : "N/A",
        r.accepted ? green : quality && !(r.current_overlap > s.min_current_overlap) ? red : "");
  field("Inliers", quality ? std::to_string(r.inliers) + "(>=" + std::to_string(s.min_inliers) + ')' : "N/A",
        quality && r.inliers < static_cast<std::size_t>(s.min_inliers) ? red : "");
  const bool information = quality && std::isfinite(r.information_ratio);
  field("InfoRatio", information ? number(r.information_ratio, 6) + "(>=" + number(s.min_information_ratio, 6) + ')' : "N/A",
        information && r.information_ratio < s.min_information_ratio ? red : "");
  if (r.reason == "few_gicp_points") {
    const auto minimum = std::max(s.min_points, s.covariance_neighbors + 1);
    field("SourcePoints", std::to_string(c.source_points) + "(>=" + std::to_string(minimum) + ')',
          c.source_points < static_cast<std::size_t>(minimum) ? red : "");
    field("TargetPoints", std::to_string(c.target_points) + "(>=" + std::to_string(minimum) + ')',
          c.target_points < static_cast<std::size_t>(minimum) ? red : "");
    field("CurrentPoints", std::to_string(c.current_points) + "(>0)", c.current_points == 0 ? red : "");
  }
  if (r.reason == "excessive_refinement") {
    const Eigen::Matrix4d delta = c.initial_transform.inverse() * r.transform;
    const double translation = delta.block<3, 1>(0, 3).norm();
    const double rotation = Eigen::AngleAxisd(delta.block<3, 3>(0, 0)).angle() * 180 / std::acos(-1.0);
    field("RefinementTranslation", number(translation, 3) + "m(<=" + number(s.max_translation, 3) + ')',
          translation > s.max_translation ? red : "");
    field("RefinementRotation", number(rotation, 3) + "deg(<=" + number(s.max_rotation_deg, 3) + ')',
          rotation > s.max_rotation_deg ? red : "");
  }
  field("FineMs", number(r.fine_ms, 1));
  field("Stage", r.accepted ? "Accept" : title(r.reason), r.accepted ? "" : red);
  field("Algorithm", title(s.algorithm));
  std::string device = s.device;
  for (auto& ch : device) ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
  field("Device", device);
  return out.str();
}
}  // namespace rpgo::detail
