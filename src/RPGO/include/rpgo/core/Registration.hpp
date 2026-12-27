#pragma once

#include <Eigen/Geometry>
#include <deque>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <string>
#include <vector>

namespace rpgo {
using RegistrationCloud = pcl::PointCloud<pcl::PointXYZI>;

// 回环使用有限多帧子图，与重定位的固定 S 系累积地图是两种不同的数据组织方式。
struct WindowEntry // 每个窗口记录位姿和点云
{
  std::size_t index;                 // 索引
  double stamp;                      // 时间戳
  Eigen::Isometry3d odom_pose;       // 里程计位姿
  RegistrationCloud::ConstPtr cloud; // 点云
  double distance = 0.0;             // 距离值
};

struct SubmapLimits // 子图限制
{
  int max_frames = 4;        // 最多帧数
  double max_duration = 6.0; // 最长时间
  double max_travel = 6.0;   // 最长旅行距离
};

// Single-owner deque. Copies are small and share immutable single-frame clouds.
class SubmapWindow {
public:
  explicit SubmapWindow(SubmapLimits limits = {}) : limits_(limits) {}
  void append(WindowEntry entry);
  const std::deque<WindowEntry> &entries() const { return entries_; }
  RegistrationCloud::Ptr cloud(double voxel, std::size_t cap) const;
  // A forward historical window still measures poses relative to its original
  // candidate, rather than changing the loop endpoint to the last member.
  RegistrationCloud::Ptr cloudAt(const Eigen::Isometry3d &anchor,
                                 double voxel, std::size_t cap) const;
  bool sharesFrames(const SubmapWindow &other) const;

private:
  SubmapLimits limits_;
  std::deque<WindowEntry> entries_; // 多个窗口入口
};

struct RegistrationSettings {
  std::string algorithm = "gicp"; // gicp, gicp_st, vgicp
  std::string device = "cpu";
  int num_threads = 4;
  double transformation_epsilon = 5e-4; // metres of translational update
  double rotation_epsilon = 2e-3;       // radians of rotational update
  double voxel_resolution =
      1.0; // VGICP voxel edge, independent of scan downsampling
  double voxel = 0.5;
  int min_points = 100;
  int max_source = 10000;
  int max_target = 50000;
  double coarse_radius = 0.6;
  int coarse_min_inliers = 6;
  double coarse_min_ratio = 0.3;
  double coarse_max_rmse = 0.3;
  int max_iterations = 40;
  int covariance_neighbors = 20;
  double correspondence_distance = 2.0;
  double quality_radius = 1.0;
  double min_overlap = 0.8;         // strict lower bound
  double min_current_overlap = 0.8; // strict lower bound
  int min_inliers = 100;
  double max_mse = 0.1; // strict upper bound, m^2
  double min_information_ratio = 1e-5;
  double max_translation = 5.0;
  double max_rotation_deg = 20.0;
  std::string coarse_registration_method = "none"; // none, kiss_matcher
  double kiss_matcher_voxel = 0.5;
  int kiss_matcher_max_correspondences = 1000;
};

struct RegistrationResult {
  // source -> target
  // 的完整刚体变换；粗/精配准均沿用此方向，精配准结果已包含粗初值。
  bool accepted = false;
  std::string reason;
  Eigen::Matrix4d transform =
      Eigen::Matrix4d::Identity(); // historical <- current
  std::size_t pairs = 0;
  std::size_t coarse_inliers = 0;
  double coarse_rmse = 0.0; // 米；对应点经过粗变换后的内点残差均方根
  std::size_t inliers = 0;
  double mse = 0.0; // 平方米；精配准后源点在目标中找到半径内近邻的平均平方距离
  double overlap = 0.0;
  double current_overlap = 0.0;
  double coarse_ms = 0.0;
  double fine_ms = 0.0;
  double information_ratio = 0.0;
};

struct DeviceInfo {
  unsigned cpu_threads = 1;
  bool cuda_compiled = false;
  int cuda_device_count = 0;
  std::string cuda_status;
};
DeviceInfo detectDevices();
void validateRegistrationSettings(const RegistrationSettings &settings);

bool validRigidTransform(const Eigen::Matrix4d &transform);
RegistrationResult refineRegister(const RegistrationCloud::ConstPtr &source,
                                  const RegistrationCloud::ConstPtr &target,
                                  const RegistrationCloud::ConstPtr &current,
                                  const RegistrationSettings &settings,
                                  RegistrationResult coarse);
// initial is the rigid transform from the current submap anchor into the
// historical anchor.
RegistrationResult registerSubmaps(const RegistrationCloud::ConstPtr &source,
                                   const RegistrationCloud::ConstPtr &target,
                                   const RegistrationCloud::ConstPtr &current,
                                   const RegistrationSettings &settings,
                                   const Eigen::Matrix4d &initial);
} // namespace rpgo
