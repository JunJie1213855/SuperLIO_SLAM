#include "lio/RelocationSession.h"
#include "solid/extractor.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace super_lio_slam
{
  struct RelocationSession::Data
  {
    explicit Data(const solid::Config &config) : extractor(config) {}
    solid::Extractor extractor;
    std::filesystem::path directory;
    std::vector<Eigen::Isometry3d> poses;
    std::vector<solid::Descriptor> descriptors;
  };

  namespace
  {
    std::string scanStem(std::size_t index)
    {
      std::ostringstream out;
      out << std::setw(6) << std::setfill('0') << index;
      return out.str();
    }

    Eigen::VectorXd readVector(std::istream &stream, int count)
    {
      std::string line;
      std::getline(stream, line);
      std::istringstream row(line);
      Eigen::VectorXd values(count);
      for (Eigen::Index i = 0; i < values.size(); ++i)
        if (!(row >> values[i]) || !std::isfinite(values[i]))
          throw std::runtime_error("Invalid row in relocation Session");
      if (row >> line)
        throw std::runtime_error("Unexpected columns in relocation Session");
      return values;
    }
  }

  RelocationSession::RelocationSession(const std::filesystem::path &directory)
  {
    for (const auto *marker : {"session.incomplete", "recheck.incomplete"})
      if (std::filesystem::exists(directory / marker))
        throw std::runtime_error("Incomplete relocation Session: " + directory.string());
    const auto manifest = YAML::LoadFile((directory / "session.yaml").string());
    if (manifest["scan_frame"].as<std::string>() != "sensor" ||
        manifest["descriptor_frame"].as<std::string>() != "sensor" ||
        manifest["pose_convention"].as<std::string>() != "parent_from_sensor")
      throw std::runtime_error("Relocation Session must use sensor scans, sensor descriptors and parent_from_sensor poses");
    const auto spec = manifest["solid"];
    solid::Config config;
    config.num_range = spec["num_range"].as<int>();
    config.num_angle = spec["num_angle"].as<int>();
    config.num_height = spec["num_height"].as<int>();
    config.fov_down = spec["fov_down"].as<float>();
    config.fov_up = spec["fov_up"].as<float>();
    config.min_range = spec["min_range"].as<float>();
    config.max_range = spec["max_range"].as<float>();
    config.voxel_size = spec["voxel_size"].as<float>();
    if (config.num_range <= 0 || config.num_angle <= 0 || config.num_height <= 0 ||
        !(config.fov_down < config.fov_up) || !(config.min_range >= 0 && config.min_range < config.max_range) ||
        !std::isfinite(config.voxel_size))
      throw std::runtime_error("Invalid SOLiD geometry in relocation Session");

    data_ = std::make_unique<Data>(config);
    data_->directory = directory;
    std::ifstream poses(directory / "optimized_poses.txt");
    const auto count = manifest["keyframes"].as<std::size_t>();
    if (!poses || !count)
      throw std::runtime_error("Missing optimized poses in relocation Session: " + directory.string());
    for (std::size_t i = 0; i < count; ++i)
    {
      const auto values = readVector(poses, 12);
      Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
      pose.matrix().topRows<3>() = Eigen::Map<const Eigen::Matrix<double, 3, 4, Eigen::RowMajor>>(values.data());
      if (!rpgo::validRigidTransform(pose.matrix()))
        throw std::runtime_error("Invalid optimized pose in relocation Session: " + scanStem(i));
      std::ifstream descriptor(directory / "SOLiDs" / (scanStem(i) + ".txt"));
      if (!descriptor)
        throw std::runtime_error("Missing SOLiD descriptor in relocation Session: " + scanStem(i));
      data_->poses.push_back(pose);
      data_->descriptors.push_back({readVector(descriptor, config.num_range), readVector(descriptor, config.num_angle)});
    }
    std::string extra;
    if (poses >> extra)
      throw std::runtime_error("Unexpected optimized poses after the last relocation Session keyframe");
  }

  RelocationSession::~RelocationSession() = default;
  std::size_t RelocationSession::size() const { return data_->poses.size(); }

  std::vector<RelocationCandidate> RelocationSession::retrieve(const RegistrationCloud &sensor_scan,
                                                              std::size_t limit, double separation) const
  {
    std::vector<Eigen::Vector3f> points;
    points.reserve(sensor_scan.size());
    for (const auto &point : sensor_scan)
      if (point.getVector3fMap().allFinite())
        points.push_back(point.getVector3fMap());
    const auto query = data_->extractor.extract(points);
    if (query.rsolid.norm() == 0 || !limit)
      return {};

    std::vector<std::pair<double, std::size_t>> ranked;
    ranked.reserve(size());
    for (std::size_t i = 0; i < size(); ++i)
    {
      const double similarity = solid::Extractor::loop_similarity(query.rsolid, data_->descriptors[i].rsolid);
      if (std::isfinite(similarity) && similarity > 0)
        ranked.emplace_back(-similarity, i);
    }
    std::sort(ranked.begin(), ranked.end());
    std::vector<RelocationCandidate> candidates;
    for (const auto &[negative_score, id] : ranked)
    {
      const auto &pose = data_->poses[id];
      if (std::any_of(candidates.begin(), candidates.end(), [&](const auto &candidate) {
            return (candidate.world_from_sensor.translation() - pose.translation()).squaredNorm() < separation * separation;
          }))
        continue;
      const double sector = 360.0 / query.asolid.size();
      const double yaw = (solid::Extractor::pose_yaw_deg(query.asolid, data_->descriptors[id].asolid) - sector) * std::numbers::pi / 180.0;
      candidates.push_back({id, -negative_score, pose, yaw, data_->directory / "Scans" / (scanStem(id) + ".pcd")});
      if (candidates.size() == limit)
        break;
    }
    return candidates;
  }
}
