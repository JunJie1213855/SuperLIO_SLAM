
#ifndef VOXEL_GRID_CLOSEST_H
#define VOXEL_GRID_CLOSEST_H

#include <pcl/point_cloud.h>

#include <Eigen/Core>

#include "tsl/robin_hood.h"

namespace weg_lio {

/**
 * @brief 固定体素采样器，每个体素保留最接近其中心的输入点。
 *
 * @par 核心 API / 数据
 * - setLeafSize() 设置正的米制尺度；setInputCloud() 绑定输入。
 * - filter() 复用哈希表和工作数组，将代表点写入输出点云。
 *
 * @par 职责与约定
 * 输入应为有限坐标并位于索引打包能够表达的范围；固定模式保留历史分箱规则。
 * 对象拥有可复用工作缓存，单实例顺序调用；输入输出应为不同点云对象。
 * 输出保留选中点的强度等字段，采样类型与自适应质心采样有区别。
 *
 * @par 使用示例
 * @code{.cpp}
 * weg_lio::VoxelGridClosest<BASIC::PointType> filter;
 * filter.setLeafSize(.5f);
 * filter.setInputCloud(deskewed);
 * filter.filter(sampled);
 * @endcode
 */
template <typename PointType>
class VoxelGridClosest {
 private:
  // ==================== 内部类型与核心成员 ====================
  using Point = PointType;
  using PointCloud = pcl::PointCloud<Point>;
  using CloudPtr = typename PointCloud::Ptr;

  // 当前绑定、只借用所有权的输入点云
  CloudPtr cloud_;
  // 体素边长（米）
  float voxel_size_ = 0.5f;
  // 体素边长的倒数，用于坐标到体素索引换算
  float inv_voxel_size_ = 2.0f;
  // 扁平化体素键到代表点在 points_ 中下标的哈希表
  robin_hood::unordered_flat_map<std::size_t, std::size_t> voxel_map_;

  // 每个体素当前选中的代表点
  std::vector<Point, Eigen::aligned_allocator<Point>> points_;
  // 代表点到其体素中心的距离平方，用于同体素内替换更近点
  std::vector<float> dist2_;
  // 体素整数索引偏移，用于在打包键之前消除负坐标
  const Eigen::Vector3i offset_ = Eigen::Vector3i(1000, 1000, 1000);

 public:
  // ==================== 核心 API ====================
  /*! 构造固定体素采样器并预留常用工作区容量。 */
  VoxelGridClosest() {
    dist2_.reserve(10000);
    points_.reserve(10000);
    voxel_map_.reserve(10000);
  }

  /*! 设置体素边长并更新其倒数。
   * @param lx 正的体素边长，单位米
   */
  void setLeafSize(float lx) {
    voxel_size_ = lx;
    inv_voxel_size_ = 1.0f / lx;
  }

  /*! 绑定后续 filter() 使用的输入点云，不复制点云内容。 */
  void setInputCloud(const CloudPtr& cloud) { cloud_ = cloud; }

  /*! 按体素采样输入点云，每个体素保留最接近体素中心的原始点。
   * @param output 输出的代表点点云；应与输入点云为不同对象
   * @note 复用内部哈希与数组；输出保留点字段并设置 header、width、height 和 is_dense。
   */
  void filter(CloudPtr& output) {
    voxel_map_.clear();
    dist2_.clear();
    points_.clear();

    for (const auto& pt : cloud_->points) {
      Eigen::Vector3f pf = pt.getVector3fMap();
      Eigen::Vector3i idx = (pf * inv_voxel_size_).array().round().cast<int>();
      Eigen::Vector3f center = voxel_size_ * idx.cast<float>();
      float d2 = (pf - center).squaredNorm();

      idx += offset_;  // Avoid negative indices
      const std::size_t key =
          ((std::size_t(idx[2])) << 30) | ((std::size_t(idx[1])) << 15) | (std::size_t(idx[0]));

      auto it = voxel_map_.find(key);
      if (it == voxel_map_.end()) {
        voxel_map_.emplace(key, points_.size());
        points_.push_back(pt);
        dist2_.push_back(d2);
      } else if (d2 < dist2_[it->second]) {
        points_[it->second] = pt;
        dist2_[it->second] = d2;
      }
    }

    output->points.swap(points_);
    output->width = output->points.size();
    output->height = 1;
    output->is_dense = true;
    output->header = cloud_->header;
  }
};

}  // namespace weg_lio
#endif  // VOXEL_GRID_CLOSEST_H
