
#ifndef VOXEL_GRID_CLOSEST_H
#define VOXEL_GRID_CLOSEST_H

#include <pcl/point_cloud.h>

#include <Eigen/Core>

#include "tsl/robin_hood.h"

namespace LI2Sup {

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
 * LI2Sup::VoxelGridClosest<BASIC::PointType> filter;
 * filter.setLeafSize(.5f);
 * filter.setInputCloud(deskewed);
 * filter.filter(sampled);
 * @endcode
 */
template <typename PointType>
class VoxelGridClosest {
 private:
  using Point = PointType;
  using PointCloud = pcl::PointCloud<Point>;
  using CloudPtr = typename PointCloud::Ptr;

  CloudPtr cloud_;
  float voxel_size_ = 0.5f;
  float inv_voxel_size_ = 2.0f;
  robin_hood::unordered_flat_map<std::size_t, std::size_t> voxel_map_;

  std::vector<Point, Eigen::aligned_allocator<Point>> points_;
  std::vector<float> dist2_;
  const Eigen::Vector3i offset_ = Eigen::Vector3i(1000, 1000, 1000);

 public:
  VoxelGridClosest() {
    dist2_.reserve(10000);
    points_.reserve(10000);
    voxel_map_.reserve(10000);
  }

  void setLeafSize(float lx) {
    voxel_size_ = lx;
    inv_voxel_size_ = 1.0f / lx;
  }

  void setInputCloud(const CloudPtr& cloud) { cloud_ = cloud; }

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

}  // namespace LI2Sup
#endif  // VOXEL_GRID_CLOSEST_H