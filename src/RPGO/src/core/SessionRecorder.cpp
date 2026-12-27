#include "SessionRecorder.hpp"
#include "rpgo/core/MapWriter.hpp"
#include "Scancontext.h"

#include <fstream>
#include <iomanip>
#include <sstream>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>

namespace rpgo
{
  namespace fs = std::filesystem;

  solid::Config solidConfig(const Settings &s)
  {
    solid::Config cfg;
    cfg.num_range = s.solid_num_range;
    cfg.num_angle = s.solid_num_angle;
    cfg.num_height = s.solid_num_height;
    cfg.fov_up = s.solid_fov_up;
    cfg.fov_down = s.solid_fov_down;
    cfg.min_range = s.solid_min_range;
    cfg.max_range = s.solid_max_range;
    cfg.voxel_size = s.solid_voxel_size;
    return cfg;
  }

  SCManager scanContext(const Settings &s)
  {
    return SCManager(s.sc_num_rings, s.sc_num_sectors,
                     s.sc_max_radius, s.sc_lidar_height);
  }

  solid::Descriptor describeSolid(const solid::Extractor &extractor, const Cloud &cloud)
  {
    std::vector<Eigen::Vector3f> points;
    points.reserve(cloud.size());
    for (const auto &point : cloud)
      points.emplace_back(point.x, point.y, point.z);
    return extractor.extract(points);
  }

  namespace
  {
    std::ofstream output(const fs::path &path)
    {
      std::ofstream stream;
      stream.exceptions(std::ios::failbit | std::ios::badbit);
      stream.open(path);
      stream << std::setprecision(17);
      return stream;
    }

    void pose(std::ostream &out, const Eigen::Isometry3d &transform)
    {
      const Eigen::Quaterniond q(transform.rotation());
      out << transform.translation().x() << ' ' << transform.translation().y() << ' '
          << transform.translation().z() << ' ' << q.x() << ' ' << q.y() << ' '
          << q.z() << ' ' << q.w();
    }

    void kitti(std::ostream &out, const Eigen::Isometry3d &transform)
    {
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c)
          out << transform.matrix()(r, c) << (r == 2 && c == 3 ? '\n' : ' ');
    }
  }

  SessionRecorder::SessionRecorder(const Settings &settings)
      : settings_(settings), directory_(fs::absolute(settings.session_dir)),
        extractor_(solidConfig(settings))
  {
    fs::create_directories(directory_.parent_path());
    if (!fs::create_directory(directory_))
      throw std::runtime_error("Session output directory already exists: " + directory_.string());
    output(directory_ / "session.incomplete").close();
    for (const auto *name : {"Scans", "SCs", "SOLiDs"})
      fs::create_directory(directory_ / name);
    fs::create_directory_symlink("SCs", directory_ / "SCDs");
    fs::create_symlink("posegraph.g2o", directory_ / "singlesession_posegraph.g2o");
  }

  void SessionRecorder::add(std::size_t index, const Cloud &body_cloud)
  {
    std::ostringstream name;
    name << std::setw(6) << std::setfill('0') << index;
    const auto stem = name.str();
    Cloud cloud;
    pcl::transformPointCloud(body_cloud, cloud,
        settings_.body_from_sensor.inverse().matrix().cast<float>().eval());
    if (pcl::io::savePCDFileBinary((directory_ / "Scans" / (stem + ".pcd")).string(), cloud) != 0)
      throw std::runtime_error("Cannot save session scan " + stem);
    auto sc = scanContext(settings_);
    auto scd = output(directory_ / "SCs" / (stem + ".scd"));
    scd << sc.makeScancontext(cloud).format(Eigen::IOFormat(9, Eigen::DontAlignCols)) << '\n';
    scd.close();
    const auto descriptor = describeSolid(extractor_, cloud);
    auto sd = output(directory_ / "SOLiDs" / (stem + ".txt"));
    sd << descriptor.rsolid.transpose() << '\n' << descriptor.asolid.transpose() << '\n';
    sd.close();
  }

  void SessionRecorder::finish(const Snapshot &state, const LoopMeasurements &measurements, double map_voxel_size) const
  {
    if (state.frames.empty())
      throw std::runtime_error("No accepted keyframes for session " + directory_.string());
    if (!fs::exists(directory_ / "session.incomplete"))
      return;
    auto graph = output(directory_ / "posegraph.g2o.tmp");
    auto odom = output(directory_ / "odom_poses.txt");
    auto optimized = output(directory_ / "optimized_poses.txt");
    auto times = output(directory_ / "times.txt");
    const auto &extrinsic = settings_.body_from_sensor;
    for (std::size_t i = 0; i < state.frames.size(); ++i)
    {
      const auto &f = state.frames[i];
      graph << "VERTEX_SE3:QUAT " << i << ' ';
      pose(graph, f.map_pose * extrinsic);
      graph << '\n';
      kitti(odom, f.odom_pose * extrinsic);
      kitti(optimized, f.map_pose * extrinsic);
      times << f.stamp_ns / 1000000000LL << '.' << std::setw(9) << std::setfill('0')
            << f.stamp_ns % 1000000000LL << '\n';
    }
    auto edge = [&](std::size_t from, std::size_t to, const Eigen::Isometry3d &delta,
                    double translation_sigma, double rotation_sigma)
    {
      graph << "EDGE_SE3:QUAT " << from << ' ' << to << ' ';
      pose(graph, extrinsic.inverse() * delta * extrinsic);
      // g2o orders translation before rotation. Both current offline aligners
      // apply their own configured noise when reading these edges.
      for (int r = 0; r < 6; ++r)
        for (int c = r; c < 6; ++c)
          graph << ' ' << (r == c ? 1.0 / std::pow(r < 3 ? translation_sigma : rotation_sigma, 2) : 0.0);
      graph << '\n';
    };
    for (std::size_t i = 1; i < state.frames.size(); ++i)
      edge(i - 1, i, state.frames[i - 1].odom_pose.inverse() * state.frames[i].odom_pose,
           settings_.odom_translation_sigma, settings_.odom_rotation_sigma);
    for (const auto &pair : state.loops)
      edge(pair.first, pair.second, measurements.at(pair),
           settings_.loop_translation_sigma, settings_.loop_rotation_sigma);
    graph.close();
    odom.close();
    optimized.close();
    times.close();
    auto manifest = output(directory_ / "session.yaml");
    manifest << "version: 1\nkeyframes: " << state.frames.size()
             << "\nscan_frame: sensor\nscan_kind: single\npose_convention: parent_from_sensor"
             << "\nloop_descriptor: " << settings_.descriptor
             << "\ndescriptor_frame: sensor"
             << "\nscan_context:"
             << "\n  num_rings: " << settings_.sc_num_rings
             << "\n  num_sectors: " << settings_.sc_num_sectors
             << "\n  max_radius: " << settings_.sc_max_radius
             << "\n  lidar_height: " << settings_.sc_lidar_height
             << "\nsolid:"
             << "\n  num_range: " << settings_.solid_num_range
             << "\n  num_angle: " << settings_.solid_num_angle
             << "\n  num_height: " << settings_.solid_num_height
             << "\n  fov_up: " << settings_.solid_fov_up
             << "\n  fov_down: " << settings_.solid_fov_down
             << "\n  min_range: " << settings_.solid_min_range
             << "\n  max_range: " << settings_.solid_max_range
             << "\n  voxel_size: " << settings_.solid_voxel_size
             << "\nmap: optimized_map.pcd\ngraph_solver: " << settings_.graph_solver
             << "\n";
    manifest.close();
    std::vector<OptimizedMapFrame> map_frames;
    map_frames.reserve(state.frames.size());
    for (const auto &frame : state.frames)
      map_frames.push_back({frame.map_pose, frame.cloud});
    writeOptimizedMap(map_frames, (directory_ / "optimized_map.pcd").string(), map_voxel_size);
    fs::rename(directory_ / "posegraph.g2o.tmp", directory_ / "posegraph.g2o");
    fs::remove(directory_ / "session.incomplete");
  }
}
