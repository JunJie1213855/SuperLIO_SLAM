#pragma once

#include "rpgo/core/Registration.hpp"
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace rpgo
{

  using Cloud = RegistrationCloud;
  using PoseCovariance = Eigen::Matrix<double, 6, 6>;

  // T_A_B maps points in B into A. Both the pose and deskewed body cloud must
  // describe the same sensor instant. Input odometry must remain continuous.
  struct Keyframe
  {
    std::uint64_t id = 0;
    std::int64_t stamp_ns = 0;
    Eigen::Isometry3d odom_from_body = Eigen::Isometry3d::Identity();
    Cloud::ConstPtr cloud;
    // Odom pose marginal, expressed as a right perturbation in the body
    // frame, with GTSAM ordering [rotation, translation].
    std::optional<PoseCovariance> odom_pose_covariance = std::nullopt;
  };

  struct Frame
  {
    std::uint64_t input_id = 0;
    std::int64_t stamp_ns = 0;
    Eigen::Isometry3d odom_pose = Eigen::Isometry3d::Identity(); // 里程计位姿，计算位姿差。
    Eigen::Isometry3d map_pose = Eigen::Isometry3d::Identity();  // 回环优化后的位姿。
    Cloud::ConstPtr cloud;
  };

  struct Snapshot
  {
    std::uint64_t revision = 0;
    std::vector<Frame> frames;
    // Currently selected graph loops; PCM may remove previously selected ones.
    std::vector<std::pair<std::size_t, std::size_t>> loops;
    Eigen::Isometry3d map_from_odom = Eigen::Isometry3d::Identity();
  };

  struct Settings
  {
    double candidate_radius_m = 15.0;  // Distance gate in the optimized map frame.
    int sc_candidate_count = 10;
    double sc_distance_threshold = 0.13;
    int sc_num_rings = 20, sc_num_sectors = 60;
    double sc_max_radius = 80.0, sc_lidar_height = 2.0;
    double loop_min_time_separation_s = 30.0;
    int loop_min_interval = 20;
    SubmapLimits submap;
    std::string target_window = "past"; // past or auto (forward for opposite headings)
    RegistrationSettings registration;
    int registration_top_k = 3;
    double registration_budget_ms = 500.0;
    std::size_t registration_queue_capacity = 2;
    double cloud_voxel_size = 0.25;
    std::size_t cloud_max_points = 30000;
    double prior_translation_sigma = 0.001;
    double prior_rotation_sigma = 0.001;
    double odom_translation_sigma = 0.10;
    double odom_rotation_sigma = 0.03;
    std::string odom_covariance_mode = "fixed";  // fixed or pose_marginals
    double loop_translation_sigma = 0.25;
    double loop_rotation_sigma = 0.05;
    double loop_huber_k = 1.5;  // Legacy isam2 mode only.
    std::string graph_solver = "kimera_pcm";  // Online: PCM3D + iSAM2 or Huber + iSAM2.
    double pcm_odom_threshold = -1.0;  // Negative disables raw-odometry consistency gate.
    double pcm_lc_threshold = 5.0;  // Mahalanobis distance, not meters/radians.
    std::string descriptor = "sc";  // sc or solid
    bool enable_loop_closing = true;
    int solid_candidate_count = 30;
    int solid_num_range = 40, solid_num_angle = 60, solid_num_height = 32;
    double solid_min_similarity = 0.99;
    double solid_fov_up = 2.0, solid_fov_down = -24.8;
    double solid_min_range = 3.0, solid_max_range = 80.0, solid_voxel_size = 0.4;
    Eigen::Isometry3d body_from_sensor = Eigen::Isometry3d::Identity();
    std::string session_dir;
    std::string timing_dir; // Empty records under session_dir/timing when a Session is saved.
  };

  enum class LogLevel
  {
    Debug,
    Info,
    Warning,
    Error
  };
  struct Callbacks
  {
    // Updates are serialized and delivered outside the graph lock. A callback
    // may inspect snapshot(), but must not call ingest(), wait(), saveMap() or destroy the
    // backend. Keep it short; expensive map assembly belongs on a separate
    // worker.
    // graph_update=false: new keyframe; true: loop-processing graph refresh,
    // including rejected hypotheses. Inspect Snapshot.loops for selected edges.
    std::function<void(const Snapshot &, bool graph_update)> on_update;
    // May run concurrently on the ingest and registration threads; do not reenter the backend.
    std::function<void(LogLevel, const std::string &)> log;
  };

  struct IngestResult
  {
    bool accepted = false;
    std::size_t index = 0;
    std::string reason;
  };

  // No ROS, SuperLIO, IMU filter or frontend state is required by this API.
  // The implementation owns its filtered cloud copies and an asynchronous,
  // bounded detection queue. Queue eviction never removes graph nodes.
  class Backend
  {
  public:
    explicit Backend(Settings settings = {}, Callbacks callbacks = {});
    ~Backend();
    Backend(const Backend &) = delete;
    Backend &operator=(const Backend &) = delete;
    IngestResult ingest(const Keyframe &keyframe);
    Snapshot snapshot() const;
    void wait(); // Drain queued/running registrations; stop producers first.
    std::size_t saveMap(const std::string &path, double voxel_size = 0.2);
    void finishSession();
    void finishSession(double map_voxel_size);  // Stop producers first; waits for all queued registration.

  private:
    class Impl;
    std::unique_ptr<Impl> impl_;
  };
  // 点云体素滤波降采样
  Cloud::Ptr downsample(const Cloud::ConstPtr &cloud, double voxel_size,
                        std::size_t cap = 0);
  // 利用多帧的位姿和点云，构造一个地图
  Cloud::Ptr buildMap(const Snapshot &snapshot, double voxel_size,
                      std::size_t max_frames = 0,
                      std::size_t points_per_frame = 0);

} // namespace rpgo
