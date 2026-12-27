#pragma once

#include <filesystem>
#include <memory>
#include <vector>

#include "lio/RelocationRegistration.h"

namespace super_lio_slam {
/**
 * @brief 地点检索得到的参考关键帧候选值。
 *
 * @par 核心 API / 数据
 * id/similarity 标识关键帧与相似度；world_from_sensor 是 T_W_L。
 * yaw 为相对朝向估计（弧度），scan 拥有候选点云文件路径。
 *
 * @par 职责与约定
 * 由 retrieve() 填充，调用方按需加载候选点云；描述子相似度仅用于排序。
 *
 * @par 使用示例
 * @code{.cpp}
 * const auto candidates = session.retrieve(scan, 4, 45.0);
 * if (!candidates.empty()) { const auto& path = candidates.front().scan; }
 * @endcode
 */
struct RelocationCandidate {
  std::size_t id;
  double similarity;
  Eigen::Isometry3d world_from_sensor;
  double yaw;
  std::filesystem::path scan;
};

/**
 * @brief 拥有参考 Session 索引的 SOLiD 地点检索器。
 *
 * @par 核心 API / 数据
 * - 构造函数加载 session.yaml、关键帧位姿和描述子。
 * - retrieve()：输入传感器系扫描，返回 limit 个带空间去重的候选。
 * - size()：返回已加载关键帧数量。
 *
 * @par 职责与约定
 * 由配准工作线程使用；索引实现通过私有 Data 隐藏，返回候选按值拥有数据。
 * 候选扫描加载、粗精配准和最终几何验收由重定位配准流程完成。
 *
 * @par 使用示例
 * @code{.cpp}
 * super_lio_slam::RelocationSession session(session_directory);
 * auto candidates = session.retrieve(lidar_scan, 4, 45.0);
 * @endcode
 */
class RelocationSession {
 public:
  explicit RelocationSession(const std::filesystem::path& directory);
  ~RelocationSession();
  std::size_t size() const;
  std::vector<RelocationCandidate> retrieve(const RegistrationCloud& sensor_scan, std::size_t limit,
                                            double separation) const;

 private:
  /**
   * @brief RelocationSession 私有索引实现的前置声明。
   *
   * @par 核心 API / 数据
   * 描述子、关键帧元数据和检索细节在实现文件中定义。
   *
   * @par 职责与约定
   * 由 unique_ptr 拥有并随 Session 析构，外部通过 size()/retrieve() 使用。
   *
   * @par 使用示例
   * @code{.cpp}
   * const auto count = session.size();
   * @endcode
   */
  struct Data;
  std::unique_ptr<Data> data_;
};
}  // namespace super_lio_slam
