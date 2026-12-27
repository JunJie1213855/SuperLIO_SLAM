#include "lio/RelocationRegistration.h"
#include "rpgo/core/CoarseRegistration.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>

namespace super_lio_slam
{
  namespace
  {
    RegistrationCloud::Ptr sample(const RegistrationCloud::ConstPtr &input, double voxel,
                                  std::size_t cap)
    {
      RegistrationCloud::Ptr output(new RegistrationCloud);
      if (!input || input->empty())
        return output;
      if (voxel > 0)
      {
        pcl::VoxelGrid<pcl::PointXYZI> grid;
        grid.setInputCloud(input);
        grid.setLeafSize(voxel, voxel, voxel);
        grid.filter(*output);
      }
      else
      {
        *output = *input;
      }
      if (cap && output->size() > cap)
      {
        RegistrationCloud::Ptr capped(new RegistrationCloud);
        for (std::size_t i = 0; i < cap; ++i)
          capped->push_back((*output)[i * output->size() / cap]);
        return capped;
      }
      return output;
    }
  }

  RegistrationCloud::Ptr prepareRelocationReference(const RegistrationCloud::ConstPtr &input,
                                                    double voxel_size)
  {
    // PCD 声称 is_dense 也可能含 NaN，先逐点检查 XYZ，再做一次 W 系体素质心采样。
    if (!std::isfinite(voxel_size) || voxel_size < 0)
      throw std::invalid_argument("relocation.reference_map_voxel_size_m must be finite and nonnegative");
    RegistrationCloud::Ptr finite(new RegistrationCloud);
    if (input)
    {
      finite->header = input->header;
      finite->sensor_origin_ = input->sensor_origin_;
      finite->sensor_orientation_ = input->sensor_orientation_;
      finite->reserve(input->size());
      // Do not trust is_dense in imported PCD files.
      for (const auto &point : *input)
        if (point.getVector3fMap().allFinite())
          finite->push_back(point);
    }
    finite->is_dense = true;
    return sample(finite, voxel_size, 0);
  }

  // 候选关键帧粗配准 -> 参考 PCD 局部精配准
  RelocationResult registerRelocation(const RelocationSnapshot &task,
                                      const RegistrationSettings &settings,
                                      double crop_radius, double max_gravity_angle_deg)
  {
    // 输入源为固定 S 系滑动窗口地图，输出必须是 T_W_S；这里不修改前端滤波器或地图。
    RelocationResult output;
    output.generation = task.generation;
    output.stamp = task.stamp;
    // 查看局部地图、局部地图下当前点云和位姿以及参考地图是否为空
    if (!task.local_map || task.local_map->empty() ||
        !task.current_cloud || task.current_cloud->empty() ||
        !task.local_from_current.matrix().allFinite() ||
        !task.reference || task.reference->empty())
    {
      output.registration.reason = "empty_relocation_snapshot";
      return output;
    }
    if (!task.coarse_reference || task.coarse_reference->empty() || crop_radius <= 0 ||
        !std::isfinite(crop_radius) || !rpgo::validRigidTransform(task.world_from_local_guess))
    {
      output.registration.reason = "invalid_relocation_candidate";
      return output;
    }
    // The source already lives in S. Do not re-anchor it at I_M or transform it
    // by the snapshot pose again; the solver must return W<-S.

    // 局部坐标系地图 local map 降采样为 source 点云
    const auto source = sample(task.local_map, settings.voxel, settings.max_source);

    RegistrationCloud::Ptr current(new RegistrationCloud);
    // 当前扫描原在 I_M，先乘 T_S_IM，使独立的当前帧覆盖率检查也使用与源地图相同的 S 系。
    pcl::transformPointCloud(*task.current_cloud, *current, task.local_from_current.matrix().cast<float>().eval());
    current = sample(current, settings.voxel, settings.max_source);

    // Match the retrieved keyframe before preparing a crop of the reference map.
    RegistrationCloud::Ptr keyframe(new RegistrationCloud);
    pcl::transformPointCloud(*task.coarse_reference, *keyframe,
                             task.world_from_local_guess.inverse().cast<float>().eval());
    output.registration = rpgo::KissMatcherCoarseRegistration{}.align(source, keyframe, settings);
    if (!output.registration.accepted)
      return output;
    output.registration.transform = (task.world_from_local_guess * output.registration.transform).eval();

    const Eigen::Vector3d centre =
        (task.world_from_local_guess * task.local_from_current.matrix()).block<3, 1>(0, 3);
    RegistrationCloud::Ptr cropped(new RegistrationCloud);
    for (const auto &point : *task.reference)
      if ((point.getVector3fMap().cast<double>() - centre).squaredNorm() <= crop_radius * crop_radius)
        cropped->push_back(point);
    const auto target = sample(cropped, settings.voxel, settings.max_target);
    output.registration = refineRegister(source, target, current, settings, output.registration);
    if (output.registration.accepted)
    {
      // 配准平移不影响重力；只检查旋转后的重力是否朝向 W 系 -Z，抑制倒置/大倾斜解。
      const Eigen::Vector3d gravity = output.registration.transform.block<3, 3>(0, 0) * task.local_gravity;
      const double angle = std::acos(std::clamp(gravity.normalized().dot(-Eigen::Vector3d::UnitZ()), -1.0, 1.0)) * 180.0 / M_PI;
      if (!std::isfinite(angle) || angle > max_gravity_angle_deg)
      {
        output.registration.accepted = false;
        output.registration.reason = "gravity_mismatch";
      }
    }
    return output;
  }
} // namespace super_lio_slam
