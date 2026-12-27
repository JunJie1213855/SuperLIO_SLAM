#include "OfflineSession.hpp"
#include "Scancontext.h"
#include "rpgo/core/Backend.hpp"
#include "StageTiming.hpp"
#include "rpgo/core/CoarseRegistration.hpp"
#include "rpgo/core/GraphOptimizer.hpp"
#include "rpgo/core/LoopRegistration.hpp"
#include "rpgo/core/MapWriter.hpp"
#include "rpgo/utils/RegistrationLog.hpp"
#include "solid/extractor.hpp"
#include <algorithm>
#include <Eigen/Cholesky>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <gtsam/geometry/Pose3.h>
#include <iomanip>
#include <iostream>
#include <map>
#include <deque>
#include <tuple>
#include <sys/stat.h>
#include <optional>
#include <omp.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <set>
#include <sstream>
#include <yaml-cpp/yaml.h>

namespace fs = std::filesystem;
using namespace rpgo;
using Clock = std::chrono::steady_clock;
namespace {
void require(bool ok, const std::string &error) {
  if (!ok)
    throw std::runtime_error(error);
}
double elapsed(Clock::time_point t) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}
template <class T> void field(const YAML::Node &n, const char *name, T &v) {
  if (n[name])
    v = n[name].as<T>();
}
YAML::Node parameters(const fs::path &p) {
  auto n = YAML::LoadFile(p.string())["loop_backend_node"]["ros__parameters"];
  require(n.IsMap(), "Missing loop_backend_node/ros__parameters: " + p.string());
  return n;
}
Settings settings(const fs::path &root, YAML::Node provenance) {
  Settings s;
  auto b = parameters(root / "backend/nclt.yaml"), r = parameters(root / "registration/nclt.yaml"),
       a = parameters(root / "adapter/se3_lio_nclt.yaml"),
       d = parameters(root / "descriptor/nclt.yaml");
  provenance["backend"] = YAML::Clone(b);
  provenance["registration"] = YAML::Clone(r);
  provenance["adapter"] = YAML::Clone(a);
  provenance["descriptor"] = YAML::Clone(d);
#define B(member, name) field(b, name, s.member)
  B(candidate_radius_m, "loop_candidate_radius_m");
  B(loop_min_time_separation_s, "loop_min_time_separation_s");
  B(loop_min_interval, "loop_min_interval");
  B(cloud_voxel_size, "keyframe_cloud_voxel_size");
  B(cloud_max_points, "keyframe_cloud_max_points");
  B(graph_solver, "graph_solver");
  if (b["enable_pcm"])
    s.graph_solver = b["enable_pcm"].as<bool>() ? "kimera_pcm" : "isam2";
  B(pcm_odom_threshold, "pcm_odom_threshold");
  B(pcm_lc_threshold, "pcm_lc_threshold");
  B(prior_translation_sigma, "graph_prior_translation_sigma");
  B(prior_rotation_sigma, "graph_prior_rotation_sigma");
  B(odom_translation_sigma, "graph_odom_translation_sigma");
  B(odom_rotation_sigma, "graph_odom_rotation_sigma");
  B(loop_translation_sigma, "graph_loop_translation_sigma");
  B(loop_rotation_sigma, "graph_loop_rotation_sigma");
  B(loop_huber_k, "graph_loop_huber_k");
#undef B
  field(r, "registration_target_window", s.target_window);
  field(r, "registration_soft_budget_ms", s.registration_budget_ms);
  field(r, "registration_top_k", s.registration_top_k);
  field(r, "registration_submap_max_keyframes", s.submap.max_frames);
  field(r, "registration_submap_max_duration_s", s.submap.max_duration);
  field(r, "registration_submap_max_travel_distance_m", s.submap.max_travel);
  auto &v = s.registration;
  v.coarse_min_inliers = 6;
  v.coarse_min_ratio = .05;
  v.coarse_max_rmse = .5;
#define R(member, name) field(r, name, v.member)
  R(coarse_registration_method, "coarse_registration_method");
  R(kiss_matcher_voxel, "kiss_matcher_voxel_size_m");
  R(kiss_matcher_max_correspondences, "kiss_matcher_max_correspondences");
  R(algorithm, "registration_algorithm");
  R(device, "registration_device");
  R(num_threads, "registration_num_threads");
  R(voxel_resolution, "registration_voxel_resolution_m");
  R(voxel, "registration_voxel_size_m");
  R(min_points, "registration_min_points");
  R(max_source, "registration_max_source_points");
  R(max_target, "registration_max_target_points");
  R(max_iterations, "gicp_max_iterations");
  R(covariance_neighbors, "gicp_correspondence_randomness");
  R(correspondence_distance, "gicp_max_correspondence_distance_m");
  R(transformation_epsilon, "gicp_transformation_epsilon_m");
  R(rotation_epsilon, "gicp_rotation_epsilon");
  R(quality_radius, "quality_nn_radius_m");
  R(min_overlap, "quality_min_source_overlap");
  R(min_current_overlap, "quality_min_current_frame_overlap");
  R(min_inliers, "quality_min_inlier_count");
  R(max_mse, "quality_max_inlier_mse_m2");
  R(min_information_ratio, "quality_min_information_ratio");
  R(max_translation, "quality_max_refinement_translation_m");
  R(max_rotation_deg, "quality_max_refinement_rotation_deg");
  R(coarse_radius, "coarse_residual_threshold_m");
  R(coarse_min_inliers, "coarse_min_inliers");
  R(coarse_min_ratio, "coarse_min_inlier_ratio");
  R(coarse_max_rmse, "coarse_max_inlier_rmse_m");
#undef R
#define D(member, name) field(d, name, s.member)
  D(descriptor, "descriptor");
  D(sc_num_rings, "sc_num_rings");
  D(sc_num_sectors, "sc_num_sectors");
  D(sc_max_radius, "sc_max_radius");
  D(sc_lidar_height, "sc_lidar_height");
  D(sc_candidate_count, "sc_candidate_count");
  D(sc_distance_threshold, "sc_distance_threshold");
  D(solid_candidate_count, "solid_candidate_count");
  D(solid_min_similarity, "solid_min_similarity");
  D(solid_num_range, "solid_num_range");
  D(solid_num_angle, "solid_num_angle");
  D(solid_num_height, "solid_num_height");
  D(solid_fov_up, "solid_fov_up");
  D(solid_fov_down, "solid_fov_down");
  D(solid_min_range, "solid_min_range");
  D(solid_max_range, "solid_max_range");
  D(solid_voxel_size, "solid_voxel_size");
#undef D
  if (a["body_from_sensor"]) {
    auto t = a["body_from_sensor"].as<std::vector<double>>();
    require(t.size() == 6, "Invalid body_from_sensor");
    s.body_from_sensor.translation() << t[0], t[1], t[2];
    const double rad = std::acos(-1.) / 180;
    s.body_from_sensor.linear() = (Eigen::AngleAxisd(t[5] * rad, Eigen::Vector3d::UnitZ()) *
                                   Eigen::AngleAxisd(t[4] * rad, Eigen::Vector3d::UnitY()) *
                                   Eigen::AngleAxisd(t[3] * rad, Eigen::Vector3d::UnitX()))
                                      .toRotationMatrix();
  }
  return s;
}
std::vector<std::vector<double>> rows(const fs::path &p) {
  std::ifstream f(p);
  require(bool(f), "Cannot read " + p.string());
  std::vector<std::vector<double>> out;
  std::string line;
  while (std::getline(f, line)) {
    std::istringstream in(line);
    std::vector<double> row;
    double x;
    while (in >> x) {
      require(std::isfinite(x), "Nonfinite numeric input: " + p.string());
      row.push_back(x);
    }
    require(in.eof(), "Invalid numeric input: " + p.string());
    if (!row.empty())
      out.push_back(std::move(row));
  }
  return out;
}
std::vector<Eigen::Isometry3d> poses(const fs::path &p) {
  std::vector<Eigen::Isometry3d> out;
  for (const auto &row : rows(p)) {
    require(row.size() == 12, "Expected KITTI 12-column poses: " + p.string());
    auto t = Eigen::Isometry3d::Identity();
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 4; ++c)
        t.matrix()(r, c) = row[4 * r + c];
    require(validRigidTransform(t.matrix()), "Nonrigid pose: " + p.string());
    out.push_back(t);
  }
  require(!out.empty(), "Empty poses");
  return out;
}
std::vector<int64_t> stamps(const fs::path &p) {
  std::ifstream f(p);
  require(bool(f), "Cannot read times.txt");
  std::vector<int64_t> out;
  std::string t;
  while (f >> t) {
    const auto dot = t.find('.');
    auto fraction = dot == t.npos ? std::string() : t.substr(dot + 1);
    require(fraction.size() <= 9 && fraction.find_first_not_of("0123456789") == fraction.npos,
            "Invalid timestamp");
    fraction.resize(9, '0');
    const auto sec = std::stoll(t.substr(0, dot));
    require(sec >= 0 && sec < 9223372036LL, "Timestamp outside ns range");
    const int64_t ns = sec * 1000000000LL + std::stoll(fraction);
    // Offline merged sessions retain independent source clocks. Timestamps are
    // recording metadata, not ordering or candidate-selection criteria.
    out.push_back(ns);
  }
  return out;
}
std::string stem(size_t i) {
  std::ostringstream s;
  s << std::setw(6) << std::setfill('0') << i;
  return s.str();
}
struct Descriptor {
  Eigen::VectorXd key;
  Eigen::MatrixXd context;
};
struct Edge {
  size_t h, q;
  Eigen::Matrix4d transform;
  PoseCovariance information;
  std::string record;
  bool odometry = false;
};
void sourceBoundaries(const fs::path& session, const YAML::Node& meta,
                      size_t offset, size_t count, std::vector<bool>& starts, int depth=0) {
  require(depth < 32, "Cyclic or excessively nested source Session metadata");
  const auto sources=meta["source_sessions"];
  if (!sources || !sources.size()) { starts.at(offset)=true; return; }
  size_t cursor=0;
  for (const auto& item:sources) {
    const auto entry=item.second;
    if (!entry["aligned"].as<bool>()) continue;
    const auto begin=entry["first_keyframe"].as<size_t>(), n=entry["keyframes"].as<size_t>();
    require(begin==cursor && n>0 && n<=count-cursor,"Invalid source Session ranges");
    fs::path path=entry["session_dir"].as<std::string>();
    if (path.is_relative()) path=session/path;
    YAML::Node child;
    if (fs::is_regular_file(path/"session.yaml")) child=YAML::LoadFile((path/"session.yaml").string());
    sourceBoundaries(path,child,offset+begin,n,starts,depth+1);
    cursor+=n;
  }
  require(cursor==count,"Source Session ranges do not cover graph");
}
std::vector<Edge> readGraph(const fs::path &p, size_t count, const Settings& s, const OfflineSession::Log &notify) {
  std::ifstream f(p);
  require(bool(f), "Missing saved pose graph");
  std::vector<Edge> out;
  std::vector<bool> seen(count);
  std::map<std::pair<size_t,size_t>,std::vector<double>> records;
  size_t duplicate_records=0;
  std::string line;
  const auto ext=s.body_from_sensor;
  const auto A=gtsam::Pose3(ext.matrix()).AdjointMap().inverse().eval();
  while (std::getline(f,line)) {
    std::istringstream in(line);
    std::string tag; in>>tag;
    if (tag.empty() || tag[0]=='#') continue;
    if (tag=="VERTEX_SE3:QUAT") {
      size_t i; in>>i;
      require(bool(in) && i<count && !seen[i],"Invalid/duplicate graph vertex"); seen[i]=true;
    } else if (tag=="EDGE_SE3:QUAT") {
      size_t h,q; double x,y,z,qx,qy,qz,qw;
      in>>h>>q>>x>>y>>z>>qx>>qy>>qz>>qw;
      require(bool(in) && h<count && q<count && q>h,"Invalid saved edge");
      Eigen::Quaterniond quat(qw,qx,qy,qz);
      require(std::isfinite(quat.norm()) && std::abs(quat.norm()-1)<1e-3,"Invalid edge quaternion");
      auto t=Eigen::Isometry3d::Identity(); t.linear()=quat.normalized().toRotationMatrix();t.translation()<<x,y,z;
      require(validRigidTransform(t.matrix()),"Invalid edge transform");
      std::vector<double> record{x,y,z,qx,qy,qz,qw};
      std::string rest; std::getline(in,rest,'#'); std::istringstream fields(rest);
      while (fields>>std::ws && !fields.eof()) {
        double value;require(bool(fields>>value)&&std::isfinite(value),"Invalid saved loop information");record.push_back(value);
      }
      require(record.size()==28,"Saved edges require 21 information matrix entries");
      auto found=records.find({h,q});
      if (found!=records.end()) {
        require(found->second==record,"Conflicting saved loop "+std::to_string(h)+" -> "+std::to_string(q)+
          ": repeated edge has different measurement or information");++duplicate_records;continue;
      }
      records.emplace(std::pair{h,q},record);
      PoseCovariance sensor=PoseCovariance::Zero(); size_t k=7;
      for(int r=0;r<6;++r)for(int c=r;c<6;++c) sensor(r,c)=sensor(c,r)=record[k++];
      PoseCovariance reordered;
      for(int r=0;r<6;++r)for(int c=0;c<6;++c) reordered(r,c)=sensor((r+3)%6,(c+3)%6);
      const PoseCovariance info=A.transpose()*reordered*A;
      require(Eigen::LLT<PoseCovariance>(info).info()==Eigen::Success,"Saved edge information is not positive definite");
      out.push_back({h,q,(ext*t*ext.inverse()).matrix(),info,line,false});
    } else throw std::runtime_error("Unsupported graph record: "+tag);
  }
  require(std::all_of(seen.begin(),seen.end(),[](bool x){return x;}),"Graph/pose vertex count mismatch");
  if (duplicate_records) notify("Skipped " + std::to_string(duplicate_records) + " duplicate saved loop records");
  return out;
}
void writePoses(const fs::path &p, const std::vector<Eigen::Isometry3d> &v,
                const Eigen::Isometry3d &ext) {
  std::ofstream f(p);
  f.exceptions(std::ios::badbit | std::ios::failbit);
  f << std::setprecision(17);
  for (const auto &b : v) {
    const auto t = b * ext;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 4; ++c)
        f << t.matrix()(r, c) << (r == 2 && c == 3 ? '\n' : ' ');
  }
}
void graphFile(const fs::path &p, const std::vector<Eigen::Isometry3d> &v,
               const std::vector<Edge> &saved_edges,
               const std::map<std::pair<size_t, size_t>, Eigen::Matrix4d> &measurements,
               const std::vector<std::pair<size_t, size_t>> &active, const Settings &s) {
  std::ofstream f(p);
  f.exceptions(std::ios::badbit | std::ios::failbit);
  f << std::setprecision(17);
  auto pose = [&](const Eigen::Isometry3d &t) {
    Eigen::Quaterniond q(t.linear());
    f << t.translation().transpose() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' '
      << q.w();
  };
  for (size_t i = 0; i < v.size(); ++i) {
    f << "VERTEX_SE3:QUAT " << i << ' ';
    pose(v[i] * s.body_from_sensor);
    f << '\n';
  }
  auto edge = [&](size_t h, size_t q, const Eigen::Matrix4d &m, double ts, double rs) {
    f << "EDGE_SE3:QUAT " << h << ' ' << q << ' ';
    pose(s.body_from_sensor.inverse() * Eigen::Isometry3d(m) * s.body_from_sensor);
    for (int r = 0; r < 6; ++r)
      for (int c = r; c < 6; ++c)
        f << ' ' << (r == c ? 1 / std::pow(r < 3 ? ts : rs, 2) : 0);
    f << '\n';
  };
  std::set<std::pair<size_t,size_t>> written;
  for (const auto& e:saved_edges) {
    if (e.odometry || std::find(active.begin(),active.end(),std::pair{e.h,e.q})!=active.end()) {
      f<<e.record<<'\n';written.emplace(e.h,e.q);
    }
  }
  for(auto [h,q]:active)
    if(!written.count({h,q}))
      edge(h,q,measurements.at({h,q}),s.loop_translation_sigma,s.loop_rotation_sigma);
}
void saveSessionData(const fs::path &session, const fs::path &output, size_t count,
                     const YAML::Node &source_manifest, const Settings &s, bool incremental) {
  if (!incremental) {
    for (const auto &[directory, extension] :
         {std::pair{"Scans", ".pcd"}, std::pair{"SCs", ".scd"}, std::pair{"SOLiDs", ".txt"}}) {
      const auto input = session / directory;
      if (input.filename() != "Scans" && !fs::exists(input))
        continue;
      fs::create_directory(output / directory);
      for (size_t i = 0; i < count; ++i) {
        const auto name = stem(i) + extension;
        fs::copy_file(input / name, output / directory / name);
      }
    }
    for (const auto *name : {"odom_poses.txt", "times.txt"})
      fs::copy_file(session / name, output / name);
  }

  auto manifest = YAML::Clone(source_manifest);
  manifest["version"] = 1;
  manifest["loop_descriptor"] = s.descriptor;
  manifest["graph_solver"] = s.graph_solver;
  std::ofstream file;
  file.exceptions(std::ios::badbit | std::ios::failbit);
  file.open(output / "session.yaml");
  file << manifest << '\n';
  file.close();
}
struct Attempt {
  size_t h, q;
  double distance, yaw;
  RegistrationResult result;
  std::string initial, coarse_reason;
  bool inserted = false, selected = false;
};

using FileVersion = std::tuple<ino_t, off_t, time_t, long>;
FileVersion fileVersion(const fs::path &path) {
  struct stat value {};
  require(::stat(path.c_str(), &value) == 0, "Cannot stat " + path.string());
  return {value.st_ino, value.st_size, value.st_mtim.tv_sec, value.st_mtim.tv_nsec};
}

auto graphSettings(const Settings &s) {
  return std::tuple{s.graph_solver, s.pcm_odom_threshold, s.pcm_lc_threshold,
                    s.prior_translation_sigma, s.prior_rotation_sigma,
                    s.loop_translation_sigma, s.loop_rotation_sigma, s.loop_huber_k};
}
} // namespace

struct OfflineSession::Impl {
  fs::path session;
  std::pair<FileVersion, FileVersion> version;
  YAML::Node manifest;
  std::vector<Eigen::Isometry3d> raw, saved;
  std::vector<int64_t> times;
  std::map<std::string, std::vector<Descriptor>> descriptor_cache;
  std::map<size_t, Cloud::Ptr> scans;
  std::deque<size_t> scan_order;
  size_t scan_points = 0;
  std::optional<Settings> settings;
  std::vector<Edge> saved_edges;
  std::vector<size_t> tracks, track_begin, track_end;
  std::map<std::pair<size_t, size_t>, Eigen::Matrix4d> measurements;
  std::unique_ptr<GraphOptimizer> graph;
  bool pending = false;
};

OfflineSession::OfflineSession() : impl_(std::make_unique<Impl>()) {}
OfflineSession::~OfflineSession() = default;

std::string rpgo::offlineCapabilities() {
  const auto d = detectDevices();
  std::ostringstream out;
  out << "{\"kiss_matcher\":" << (kissMatcherAvailable() ? "true" : "false")
      << ",\"query_ids\":true,\"incremental_output\":true,\"cuda\":"
      << (d.cuda_compiled ? "true" : "false")
      << ",\"gpu_count\":" << d.cuda_device_count
      << ",\"cpu_threads\":" << d.cpu_threads << "}";
  return out.str();
}

void OfflineSession::discard() {
  impl_->graph.reset();
  impl_->pending = false;
}

void OfflineSession::commit(const std::string &result) {
  auto &state = *impl_;
  require(state.pending, "No pending RPGO correction");
  const auto path = fs::canonical(result);
  const auto version = std::pair{fileVersion(path / "posegraph.g2o"),
                                 fileVersion(path / "optimized_poses.txt")};
  state.session = path;
  state.version = version;
  state.pending = false;
}

std::vector<double> OfflineSession::run(const std::map<std::string, std::string> &args,
                                       bool save_map, bool incremental,
                                       const Log &notify, const Cancel &cancel) {
  require(!impl_->pending, "Publish or discard the pending correction first");
  auto checkpoint = [&] {
    if (cancel && cancel()) throw std::runtime_error("Correction cancelled");
  };
  auto message = [&](const auto &... parts) {
    std::ostringstream line;
    (line << ... << parts);
    notify(line.str());
  };
  try {
    checkpoint();
    const auto session = fs::canonical(args.at("--session"));
    const auto output = fs::weakly_canonical(args.at("--output"));
    require(!fs::exists(output), "Output already exists; refusing overwrite: " + output.string());
    auto relative = output.lexically_relative(session);
    require(!relative.empty() && *relative.begin() == "..",
            "Output must be outside the source Session");
    require(!fs::exists(session / "session.incomplete"), "Session not finalized");
    YAML::Node report;
    auto s = settings(fs::canonical(args.at("--config-root")), report["configuration"]);
    report["pcm_enabled"] = s.graph_solver == "kimera_pcm";
    s.loop_min_time_separation_s = 0;
    s.submap.max_duration = 0;
    report["timestamp_policy"] = "record_only";
    report["time_filter_enabled"] = false;
    report["submap_time_limit_enabled"] = false;
    if (args.count("--descriptor"))
      s.descriptor = args.at("--descriptor");
    if (args.count("--coarse-registration-method"))
      s.registration.coarse_registration_method = args.at("--coarse-registration-method");
    validateRegistrationSettings(s.registration);
    // KISS-Matcher uses OpenMP in the calling worker. Keep its thread budget
    // aligned with the configured CPU registration threads.
    omp_set_num_threads(s.registration.num_threads);
    require(s.descriptor == "solid" || s.descriptor == "sc", "Descriptor must be solid or sc");
    require(s.target_window == "past" || s.target_window == "auto", "Invalid target window");
    require(s.submap.max_frames > 0 && s.submap.max_travel > 0 &&
                s.registration_top_k > 0 && s.registration_budget_ms > 0 &&
                s.loop_min_interval >= 0 && s.candidate_radius_m > 0,
            "Invalid query/window limits");
    require(s.sc_candidate_count > 0 && s.solid_candidate_count > 0 && s.sc_num_rings > 0 &&
                s.sc_num_rings <= 1000 && s.sc_num_sectors > 0 && s.sc_num_sectors <= 1000 &&
                s.solid_num_range > 0 && s.solid_num_angle > 0 && s.solid_num_height > 0 &&
                std::isfinite(s.solid_min_similarity) && s.solid_min_similarity >= 0 &&
                s.solid_min_similarity <= 1 && s.sc_distance_threshold > 0 &&
                s.sc_distance_threshold <= 2 && std::isfinite(s.candidate_radius_m) &&
                std::isfinite(s.loop_min_time_separation_s),
            "Invalid descriptor retrieval parameters");
    for (double sigma :
         {s.prior_translation_sigma, s.prior_rotation_sigma, s.odom_translation_sigma,
          s.odom_rotation_sigma, s.loop_translation_sigma, s.loop_rotation_sigma})
      require(std::isfinite(sigma) && sigma > 0, "Graph noise must be finite and positive");
    const auto version = std::pair{fileVersion(session / "posegraph.g2o"),
                                   fileVersion(session / "optimized_poses.txt")};
    const bool same_session = impl_->session == session && impl_->version == version;
    if (!same_session)
      impl_ = std::make_unique<Impl>();
    auto &state = *impl_;
    auto &raw = state.raw;
    auto &saved = state.saved;
    auto &times = state.times;
    auto &manifest = state.manifest;
    const auto ext = s.body_from_sensor.matrix();
    const bool same_extrinsic = state.settings &&
        state.settings->body_from_sensor.matrix().isApprox(ext, 0.0);
    const bool reuse_graph = state.graph && same_extrinsic &&
        graphSettings(*state.settings) == graphSettings(s);
    if (!same_session) {
      times = stamps(session / "times.txt");
      manifest = YAML::LoadFile((session / "session.yaml").string());
      if (manifest["source_sessions"] && fs::is_regular_file(session/"summary.yaml")) {
        const auto previous=YAML::LoadFile((session/"summary.yaml").string());
        require(previous["graph_restore_policy"] && previous["graph_restore_policy"].as<std::string>()=="saved_edges_multitrack",
                "Legacy merged correction may contain synthetic boundary edges; use the original merged Session");
      }
      state.session = session;
      state.version = version;
    }
    if (!same_extrinsic || raw.empty()) {
      raw = poses(session / "odom_poses.txt");
      for (auto &pose : raw) pose = pose * s.body_from_sensor.inverse();
    }
    if (!reuse_graph) {
      state.graph.reset();
      saved = poses(session / "optimized_poses.txt");
      for (auto &pose : saved) pose = pose * s.body_from_sensor.inverse();
    }
    if (!same_extrinsic || state.settings->cloud_voxel_size != s.cloud_voxel_size ||
        state.settings->cloud_max_points != s.cloud_max_points) {
      state.scans.clear();
      state.scan_order.clear();
      state.scan_points = 0;
    }
    state.settings = s;
    size_t n = raw.size();
    require(saved.size() == n && times.size() == n && manifest["keyframes"].as<size_t>() == n,
            "Session count mismatch");
    require(manifest["scan_frame"].as<std::string>() == "sensor" &&
                manifest["descriptor_frame"].as<std::string>() == "sensor" &&
                manifest["pose_convention"].as<std::string>() == "parent_from_sensor",
            "Expected sensor scans/descriptors and parent_from_sensor poses");
    auto geometry = [&](const char *group, const char *key, double expected) {
      require(manifest[group] && manifest[group][key] &&
                  std::abs(manifest[group][key].as<double>() - expected) < 1e-6,
              "Cached descriptor geometry mismatch: " + std::string(group) + "/" + key);
    };
    if (s.descriptor == "solid") {
      geometry("solid", "num_range", s.solid_num_range);
      geometry("solid", "num_angle", s.solid_num_angle);
      geometry("solid", "num_height", s.solid_num_height);
      geometry("solid", "fov_up", s.solid_fov_up);
      geometry("solid", "fov_down", s.solid_fov_down);
      geometry("solid", "min_range", s.solid_min_range);
      geometry("solid", "max_range", s.solid_max_range);
      geometry("solid", "voxel_size", s.solid_voxel_size);
    } else {
      geometry("scan_context", "num_rings", s.sc_num_rings);
      geometry("scan_context", "num_sectors", s.sc_num_sectors);
      geometry("scan_context", "max_radius", s.sc_max_radius);
      geometry("scan_context", "lidar_height", s.sc_lidar_height);
    }
    size_t begin = args.count("--query-begin") ? std::stoull(args.at("--query-begin")) : 0,
           end = args.count("--query-end") ? std::stoull(args.at("--query-end")) : n - 1;
    require(begin <= end && end < n, "Invalid inclusive query range");
    std::set<size_t> query_ids;
    if (args.count("--query-ids")) {
      require(!args.count("--query-begin") && !args.count("--query-end"),
              "Choose --query-ids or a query range, not both");
      std::ifstream ids(args.at("--query-ids"));
      require(bool(ids), "Cannot read query ID file");
      std::string token;
      while (ids >> token) {
        require(token.find_first_not_of("0123456789") == token.npos,
                "Query IDs must be nonnegative integers");
        const auto id = std::stoull(token);
        require(id < n, "Query ID outside Session");
        query_ids.insert(id);
      }
      require(!query_ids.empty(), "Query ID list is empty; refusing a full-session fallback");
      begin = *query_ids.begin();
      end = *query_ids.rbegin();
    } else
      for (size_t q = begin; q <= end; ++q)
        query_ids.insert(q);
    const double map_voxel = args.count("--map-voxel") ? std::stod(args.at("--map-voxel")) : .2;
    require(std::isfinite(map_voxel) && map_voxel >= 0, "Invalid map voxel");
    SCManager sc(s.sc_num_rings, s.sc_num_sectors, s.sc_max_radius, s.sc_lidar_height);
    std::vector<double> descriptor_load_ms(n);
    const bool reused_descriptors = state.descriptor_cache.contains(s.descriptor);
    if (!reused_descriptors) {
      std::vector<Descriptor> descriptors(n);
      for (size_t i = 0; i < n; ++i) {
        checkpoint();
        const auto load_begin = Clock::now();
        require(fs::is_regular_file(session / "Scans" / (stem(i) + ".pcd")),
                "Missing scan " + stem(i));
        auto &d = descriptors[i];
        if (s.descriptor == "solid") {
          auto r = rows(session / "SOLiDs" / (stem(i) + ".txt"));
          require(r.size() == 2 && r[0].size() == size_t(s.solid_num_range) &&
                      r[1].size() == size_t(s.solid_num_angle),
                  "Invalid cached SOLiD shape");
          d.key = Eigen::Map<Eigen::VectorXd>(r[0].data(), r[0].size());
          d.context = Eigen::Map<Eigen::VectorXd>(r[1].data(), r[1].size());
        } else {
          auto r = rows(session / "SCs" / (stem(i) + ".scd"));
          require(r.size() == size_t(s.sc_num_rings), "Invalid cached SC rows");
          d.context.resize(s.sc_num_rings, s.sc_num_sectors);
          for (int j = 0; j < s.sc_num_rings; ++j) {
            require(r[j].size() == size_t(s.sc_num_sectors), "Invalid cached SC columns");
            for (int k = 0; k < s.sc_num_sectors; ++k)
              d.context(j, k) = r[j][k];
          }
          d.key = sc.makeRingkeyFromScancontext(d.context);
        }
        descriptor_load_ms[i] = elapsed(load_begin);
      }
      state.descriptor_cache.emplace(s.descriptor, std::move(descriptors));
    }
    auto &descriptors = state.descriptor_cache.at(s.descriptor);
    auto &saved_edges = state.saved_edges;
    auto &tracks = state.tracks;
    auto &track_begin = state.track_begin;
    auto &track_end = state.track_end;
    auto &measurements = state.measurements;
    std::vector<GraphOptimizer::SavedEdge> factors;
    if (!reuse_graph) {
      saved_edges=readGraph(session/"posegraph.g2o",n,s,notify);
      std::vector<bool> starts(n,false);
      sourceBoundaries(session,manifest,0,n,starts);
      std::set<std::pair<size_t,size_t>> adjacency;
      for(const auto& e:saved_edges)if(e.q==e.h+1)adjacency.emplace(e.h,e.q);
      tracks.assign(n, 0);
      track_begin.resize(n);
      track_end.resize(n);
      for(size_t i=1;i<n;++i)
        tracks[i]=tracks[i-1]+(starts[i] || !adjacency.count({i-1,i}));
      for(size_t i=0;i<n;++i)track_begin[i]=(i && tracks[i]==tracks[i-1])?track_begin[i-1]:i;
      for(size_t i=n;i-->0;)track_end[i]=(i+1<n && tracks[i]==tracks[i+1])?track_end[i+1]:i+1;
      measurements.clear();
      for(auto& e:saved_edges) {
        e.odometry=e.q==e.h+1 && tracks[e.h]==tracks[e.q];
        factors.push_back({e.h,e.q,e.transform,e.information,e.odometry});
        if (!e.odometry) measurements.emplace(std::pair{e.h, e.q}, e.transform);
      }
    }
    report["graph_restore_policy"] = "saved_edges_multitrack";
    report["source_tracks"] = tracks.back() + 1;
    report["saved_graph_edges"] = saved_edges.size();
    report["restored_odometry_edges"] = std::count_if(saved_edges.begin(), saved_edges.end(),
                                                      [](const Edge &edge) { return edge.odometry; });
    report["synthetic_boundary_edges"] = 0;
    report["reused_optimizer"] = reuse_graph;
    report["reused_descriptors"] = reused_descriptors;
    const auto existing_loops = measurements.size();
    fs::create_directories(output.parent_path());
    require(fs::create_directory(output), "Cannot exclusively create output");
    for (const auto *name : {"recheck.incomplete", "session.incomplete"}) {
      std::ofstream marker(output / name);
      marker.close();
      require(bool(marker), "Cannot mark output as incomplete: " + (output / name).string());
    }
    std::ofstream log(output / "registration.log");
    log.exceptions(std::ios::badbit | std::ios::failbit);
    StageTiming timing(output / "timing");
    if (!reused_descriptors)
      for (size_t i = 0; i < n; ++i)
        timing.add("descriptor_load", i, times[i], descriptor_load_ms[i]);
    if (!reuse_graph) {
      message("Loaded ", n, " cached ", s.descriptor, " descriptors and ", existing_loops,
              " existing loops; restoring graph");
      const auto restore_begin = Clock::now();
      auto graph = std::make_unique<GraphOptimizer>(s);
      graph->restoreSavedGraph(saved, factors, tracks);
      const auto restore_ms = elapsed(restore_begin);
      size_t loop_index = 0;
      const auto active_count = graph->activeLoops().size();
      for (const auto &e : saved_edges)
        if (!e.odometry)
          timing.add("pgo_restore", e.q, times[e.q], restore_ms / std::max<size_t>(1, existing_loops),
                     e.h, ++loop_index, active_count);
      state.graph = std::move(graph);
      message("Restored saved graph: tracks=", tracks.back() + 1, " edges=", saved_edges.size(),
              " odometry=", saved_edges.size() - existing_loops, " active_loops=", active_count,
              " synthetic_boundary_edges=0");
    } else {
      message("Reusing resident RPGO graph and Session data");
    }
    auto &graph = *state.graph;
    const auto original_active = graph.activeLoops();
    auto original_loops = original_active;
    if (!reuse_graph) {
      original_loops.clear();
      for (const auto &edge : saved_edges)
        if (!edge.odometry) original_loops.emplace_back(edge.h, edge.q);
    }
    auto estimate = [&]() {
      auto values = graph.estimate();
      std::vector<Eigen::Isometry3d> v;
      v.reserve(n);
      for (size_t i = 0; i < n; ++i)
        v.emplace_back(values.at<gtsam::Pose3>(i).matrix());
      return v;
    };
    const auto baseline_begin = Clock::now();
    const auto baseline = estimate();
    timing.add("baseline_pose_estimate", n - 1, times.back(), elapsed(baseline_begin));
    writePoses(output / "baseline_poses.txt", baseline, s.body_from_sensor);
    report["source_session"] = session.string();
    report["query_begin"] = begin;
    report["query_end"] = end;
    for (auto q : query_ids)
      report["query_ids"].push_back(q);
    report["query_count"] = query_ids.size();
    report["keyframes"] = n;
    report["descriptor"] = s.descriptor;
    report["candidate_pose_source"] = reuse_graph ? "resident_previous_result" : "optimized_poses.txt";
    report["cached_descriptors_used"] = true;
    report["coarse_registration_method"] = s.registration.coarse_registration_method;
    report["existing_loop_measurements"] = existing_loops;
    report["baseline_active_loops"] = graph.activeLoops().size();
    report["graph_noise_source"] = "current backend YAML; saved loop measurements retained";
    double baseline_max = 0;
    for (size_t i = 0; i < n; ++i)
      baseline_max =
          std::max(baseline_max, (baseline[i].translation() - saved[i].translation()).norm());
    report["baseline_vs_saved_max_translation_m"] = baseline_max;
    size_t scan_cache_hits = 0;
    auto cloud = [&](size_t i, bool cache_miss = true) {
      checkpoint();
      if (const auto found = state.scans.find(i); found != state.scans.end()) {
        ++scan_cache_hits;
        return found->second;
      }
      const auto load_begin = Clock::now();
      Cloud::Ptr sensor(new Cloud), body(new Cloud);
      require(pcl::io::loadPCDFile((session / "Scans" / (stem(i) + ".pcd")).string(), *sensor) == 0,
              "Cannot load scan");
      Cloud finite;
      for (auto p : *sensor)
        if (p.getVector3fMap().allFinite()) {
          if (!std::isfinite(p.intensity))
            p.intensity = 0;
          finite.push_back(p);
        }
      pcl::transformPointCloud(finite, *body, s.body_from_sensor.matrix().cast<float>().eval());
      auto result = downsample(body, s.cloud_voxel_size, s.cloud_max_points);
      timing.add("scan_load", i, times[i], elapsed(load_begin));
      constexpr size_t cache_limit = 4'000'000;
      if (cache_miss && result->size() <= cache_limit) {
        while (state.scan_points + result->size() > cache_limit) {
          const auto oldest = state.scan_order.front();
          state.scan_points -= state.scans.at(oldest)->size();
          state.scans.erase(oldest);
          state.scan_order.pop_front();
        }
        state.scans.emplace(i, result);
        state.scan_order.push_back(i);
        state.scan_points += result->size();
      }
      return result;
    };
    auto window = [&](size_t anchor, bool forward, size_t query) {
      SubmapWindow w(s.submap);
      const size_t max = s.submap.max_frames,
                   first = forward ? anchor : std::max(track_begin[anchor],anchor + 1 > max ? anchor + 1 - max : 0),
                   last = forward ? std::min(track_end[anchor]-1,anchor + std::min(max, query-anchor)-1) : anchor;
      double travel = 0;
      for (size_t j = first; j <= last; ++j) {
        if (forward && j > first) {
          travel += (raw[j].translation() - raw[j - 1].translation()).norm();
          if (travel > s.submap.max_travel)
            break;
        }
        // The shared online window requires an ordered stamp. Use frame order
        // internally, with its duration limit disabled; keep times.txt unchanged.
        w.append({j, static_cast<double>(j), raw[j], cloud(j)});
      }
      return w;
    };
    std::optional<size_t> last_loop;
    auto consider_loop = [&](size_t q) {
      if (q < begin && (!last_loop || q > *last_loop))
        last_loop = q;
    };
    if (reuse_graph) {
      for (const auto &edge : original_active) consider_loop(edge.second);
    } else {
      for (const auto &edge : saved_edges)
        if (!edge.odometry) consider_loop(edge.q);
    }
    std::vector<Attempt> attempts;
    std::map<std::string, size_t> query_outcomes;
    auto record_query = [&](size_t q, const char *reason, Clock::time_point started) {
      timing.add("query_total", q, times[q], elapsed(started));
      ++query_outcomes[reason];
      message("QueryStatus query=", q, " reason=", reason);
    };
    size_t processed_queries = 0, cooldown_skipped = 0;
    for (size_t q : query_ids) {
      checkpoint();
      message("Progress ", ++processed_queries, '/', query_ids.size(), " query=", q);
      const auto started = Clock::now();
      if (last_loop && q - *last_loop < size_t(s.loop_min_interval)) {
        ++cooldown_skipped;
        record_query(q, "cooldown", started);
        continue;
      }
      struct Match {
        size_t h;
        double key, score, yaw;
      };
      std::vector<Match> matches;
      auto &query = descriptors[q];
      if (query.context.squaredNorm() == 0 ||
          (s.descriptor == "solid" && query.key.squaredNorm() == 0)) {
        record_query(q, "empty_query_descriptor", started);
        continue;
      }
      bool has_history = false, inside_radius = false, has_unused_pair = false;
      for (size_t h = 0; h + 1 < q; ++h) {
        has_history = true;
        const double distance = (saved[h].translation() - saved[q].translation()).norm();
        if (!(distance <= s.candidate_radius_m))
          continue;
        inside_radius = true;
        if (measurements.count({h, q}))
          continue;
        has_unused_pair = true;
        if ((s.descriptor == "solid" && !(descriptors[h].key.squaredNorm() > 0)) ||
            !(descriptors[h].context.squaredNorm() > 0))
          continue;
        matches.push_back({h, (descriptors[h].key - query.key).squaredNorm(), 0, 0});
      }
      if (matches.empty()) {
        const char *reason = "empty_history_descriptors";
        if (!has_history)
          reason = "no_history";
        else if (!inside_radius)
          reason = "outside_optimized_radius";
        else if (!has_unused_pair)
          reason = "existing_loops_only";
        timing.add("candidate_search", q, times[q], elapsed(started));
        record_query(q, reason, started);
        continue;
      }
      auto less = [](const Match &a, const Match &b) {
        return std::pair{a.key, a.h} < std::pair{b.key, b.h};
      };
      std::sort(matches.begin(), matches.end(), less);
      matches.resize(std::min(
          matches.size(),
          size_t(s.descriptor == "solid" ? s.solid_candidate_count : s.sc_candidate_count)));
      for (auto &m : matches) {
        if (s.descriptor == "solid") {
          m.score = 1 - solid::Extractor::loop_similarity(query.key, descriptors[m.h].key);
          m.yaw = std::remainder(
                      solid::Extractor::pose_yaw_deg(query.context, descriptors[m.h].context) -
                          360. / s.solid_num_angle,
                      360.) *
                  std::acos(-1.) / 180;
        } else {
          auto [distance, shift] =
              sc.distanceBtnScanContext(descriptors[m.h].context, query.context);
          m.score = distance;
          m.yaw = shift * (2 * std::acos(-1.) / s.sc_num_sectors);
        }
      }
      std::erase_if(matches, [&](const Match &m) {
        return !std::isfinite(m.score) || !std::isfinite(m.yaw) ||
               (s.descriptor == "solid" ? m.score > 1 - s.solid_min_similarity
                                        : m.score >= s.sc_distance_threshold);
      });
      std::sort(matches.begin(), matches.end(), [](const Match &a, const Match &b) {
        return std::pair{a.score, a.h} < std::pair{b.score, b.h};
      });
      timing.add("candidate_search", q, times[q], elapsed(started));
      if (matches.empty()) {
        record_query(q, "descriptor_threshold", started);
        continue;
      }
      const auto source_begin = Clock::now();
      auto source_window = window(q, false, q + 1);
      const auto source = source_window.cloud(s.registration.voxel, s.registration.max_source),
                 current = downsample(cloud(q), s.registration.voxel, s.registration.max_source);
      timing.add("source_submap", q, times[q], elapsed(source_begin));
      std::vector<size_t> chosen;
      bool passed_registration = false, selected_at_insert = false;
      for (const auto &m : matches) {
        if (chosen.size() >= size_t(s.registration_top_k))
          break;
        if (std::any_of(chosen.begin(), chosen.end(),
                        [&](size_t h) { return std::max(h, m.h) - std::min(h, m.h) <= 2; }))
          continue;
        const auto relative =
            (raw[m.h] * s.body_from_sensor).inverse() * (raw[q] * s.body_from_sensor);
        const bool forward = s.target_window == "auto" && relative.linear()(0, 0) < 0;
        const auto target_begin = Clock::now();
        auto target_window = window(m.h, forward, q);
        if (source_window.sharesFrames(target_window))
          continue;
        chosen.push_back(m.h);
        const auto target =
            target_window.cloudAt(raw[m.h], s.registration.voxel, s.registration.max_target);
        timing.add("target_submap", q, times[q], elapsed(target_begin), m.h);
        Attempt a{m.h, q, m.score, m.yaw, {}, {}, {}};
        LoopRegistrationCallbacks cb;
        cb.fine_timing = [&](double duration) {
          timing.add("fine_registration", q, times[q], duration, m.h);
        };
        cb.fine = [&](std::string_view initial, const Eigen::Matrix4d &seed,
                      const RegistrationResult &r) {
          a.initial = initial;
          log << detail::formatRegistrationLog(
                     {m.h, q, initial, seed, source->size(), target->size(), current->size()}, r,
                     s.registration)
              << '\n';
        };
        cb.coarse = [&](std::string_view, const RegistrationResult &r) {
          a.coarse_reason = r.reason;
          timing.add("coarse_registration", q, times[q], r.coarse_ms, m.h);
          log << "KISS-Matcher "
              << m.h << " -> " << q << " Stage=" << r.reason << " Pairs=" << r.pairs
              << " Inliers=" << r.coarse_inliers << " RMSE=" << r.coarse_rmse
              << " TargetWindow=" << (forward ? "Forward" : "Past") << '\n';
        };
        checkpoint();
        message("Stage registration");
        a.result = registerLoopCandidate(source, target, current, s.registration,
                                         (raw[m.h].inverse() * raw[q]).matrix(), m.yaw,
                                         s.descriptor == "solid", s.body_from_sensor, cb);
        checkpoint();
        if (a.result.accepted) {
          passed_registration = true;
          message("Stage optimization");
          const auto graph_begin = Clock::now();
          graph.addLoop(m.h, q, a.result.transform);
          const double graph_ms = elapsed(graph_begin);
          measurements.emplace(std::pair{m.h, q}, a.result.transform);
          a.inserted = true;
          const auto active = graph.activeLoops();
          timing.add("pgo", q, times[q], graph_ms, m.h, measurements.size(), active.size());
          a.selected = std::find(active.begin(), active.end(), std::pair{m.h, q}) != active.end();
          selected_at_insert = a.selected;
          log << "Loop " << m.h << " -> " << q
              << " Stage=" << (a.selected ? "GraphSelected" : "PCMNotSelected") << '\n';
          if (a.selected)
            last_loop = q;
        }
        std::ostringstream detail;
        detail << "Query " << q << " <- " << m.h << " " << a.result.reason;
        if (!a.initial.empty())
          detail << " overlap=" << a.result.overlap << " current=" << a.result.current_overlap;
        detail << " graph=" << (a.selected ? "selected" : "not_selected");
        notify(detail.str());
        attempts.push_back(a);
        log.flush();
        if (a.selected || elapsed(started) > s.registration_budget_ms)
          break;
      }
      const char *reason = "registration_rejected";
      if (selected_at_insert)
        reason = "graph_selected";
      else if (passed_registration)
        reason = "graph_not_selected";
      else if (chosen.empty())
        reason = "overlapping_submaps";
      record_query(q, reason, started);
    }
    message("Stage finalizing");
    const auto estimate_begin = Clock::now();
    const auto final = estimate();
    timing.add("pose_update", n - 1, times.back(), elapsed(estimate_begin));
    const auto active = graph.activeLoops();
    writePoses(output / "optimized_poses.txt", final, s.body_from_sensor);
    graphFile(output / "posegraph.g2o", final, saved_edges, measurements, active, s);
    std::ofstream csv(output / "candidates.csv");
    csv.exceptions(std::ios::badbit | std::ios::failbit);
    csv << "historical,query,descriptor_distance,initial,coarse_stage,fine_stage,source_overlap,"
           "current_overlap,mse,inserted,selected_at_insert,selected_final,before_translation_"
           "residual_m,after_translation_residual_m\n";
    csv << std::setprecision(12);
    size_t geometric = 0, new_active = 0;
    for (const auto &a : attempts) {
      const bool selected =
          std::find(active.begin(), active.end(), std::pair{a.h, a.q}) != active.end();
      geometric += a.result.accepted;
      new_active += selected;
      const bool quality = a.result.accepted || a.result.reason == "low_overlap" ||
                           a.result.reason == "high_inlier_mse" ||
                           a.result.reason == "degenerate_geometry";
      csv << a.h << ',' << a.q << ',' << a.distance << ',' << a.initial << ',' << a.coarse_reason
          << ',';
      if (!a.initial.empty())
        csv << a.result.reason;
      csv << ',';
      if (quality)
        csv << a.result.overlap << ',' << a.result.current_overlap << ',' << a.result.mse;
      else
        csv << ",,";
      csv << ',' << a.inserted << ',' << a.selected << ',' << selected << ',';
      if (a.inserted) {
        const auto before = Eigen::Isometry3d(a.result.transform).inverse() *
                            baseline[a.h].inverse() * baseline[a.q];
        const auto after =
            Eigen::Isometry3d(a.result.transform).inverse() * final[a.h].inverse() * final[a.q];
        csv << before.translation().norm() << ',' << after.translation().norm();
      } else
        csv << ',';
      csv << '\n';
    }
    size_t original_retained = 0;
    for (const auto &e : original_loops)
      original_retained += std::find(active.begin(), active.end(), e) != active.end();
    report["original_loops_retained_final"] = original_retained;
    report["original_loops_removed_final"] = original_loops.size() - original_retained;
    report["attempted_candidates"] = attempts.size();
    report["query_outcomes"] = query_outcomes;
    report["cooldown_skipped_queries"] = cooldown_skipped;
    report["geometric_passes"] = geometric;
    report["new_final_selected_loops"] = new_active;
    report["final_active_loops"] = active.size();
    double shift = 0;
    for (size_t i = 0; i < n; ++i)
      shift = std::max(shift, (final[i].translation() - baseline[i].translation()).norm());
    report["max_translation_change_m"] = shift;
    if (save_map) {
      message("Exporting full corrected map");
      std::vector<OptimizedMapFrame> frames;
      for (size_t i = 0; i < n; ++i)
        frames.push_back({final[i], cloud(i, false)});
      const auto export_begin = Clock::now();
      report["map_points"] =
          writeOptimizedMap(frames, (output / "optimized_map.pcd").string(), map_voxel);
      timing.add("map_export", n - 1, times.back(), elapsed(export_begin));
      report["map_voxel_m"] = map_voxel;
    }
    csv.close();
    log.close();
    checkpoint();
    message("Saving reusable Session");
    const auto save_begin = Clock::now();
    saveSessionData(session, output, n, manifest, s, incremental);
    timing.add("session_finalize", n - 1, times.back(), elapsed(save_begin));
    timing.finish();
    report["scan_cache_hits"] = scan_cache_hits;
    report["scope"] =
        "Offline loop supplementation with all original graph nodes and saved loop measurements; "
        "current YAML noise; no LIO rerun and no ground-truth accuracy claim";
    std::ofstream summary(output / "summary.yaml");
    summary.exceptions(std::ios::badbit | std::ios::failbit);
    summary << report;
    summary.close();
    if (!incremental)
      fs::remove(output / "session.incomplete");
    fs::remove(output / "recheck.incomplete");
    checkpoint();
    message("Completed: ", output.string(), "; new selected loops=", new_active,
            "; geometric passes=", geometric);
    state.saved = final;
    std::vector<double> result;
    result.reserve(n * 12);
    for (const auto &pose : final) {
      const auto sensor = pose * s.body_from_sensor;
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c)
          result.push_back(sensor.matrix()(r, c));
    }
    state.pending = true;
    return result;
  } catch (...) {
    discard();
    throw;
  }
}

