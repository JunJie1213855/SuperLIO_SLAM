#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory_resource>
#include <span>
#include <stdexcept>
#include <vector>

#include "OctVoxMap/OctVoxMap.hpp"
#include "common/timer.h"
#include "lio/ESKF.h"
#include "lio/LioConfig.h"

namespace LI2Sup {
using LocalVoxelMap = OctVoxMap<BASIC::V3, BASIC::scalar>;
using PlaneCoefficients = std::array<double, 4>;

/**
 * @brief 一个源点在最后一次线性化中实际采用的点到面诊断样本。
 *
 * @par 核心 API / 数据
 * - kind=0 表示未采用，kind=1 表示有效平面观测。
 * - residual/information/jacobian 分别保存残差、信息权重及 [旋转, 平移] 雅可比。
 *
 * @par 职责与约定
 * 仅在 capture 启用时收集；属于状态注入前的最后线性化。
 * DALIO 保存投影后的雅可比；更新后残差由发布器使用最终位姿重新计算。
 *
 * @par 使用示例
 * @code{.cpp}
 * const auto& sample = workspace.samples[index];
 * if (sample.kind == 1) { const auto residual = sample.residual; }
 * @endcode
 */
struct ObservationSample {
  std::uint32_t kind = 0;
  double residual = 0.0;
  double information = 0.0;
  BASIC::V6d jacobian = BASIC::V6d::Zero();
};

/**
 * @brief 每次实际增量求解的轻量计数事件，可按值传递给发布层。
 *
 * @par 核心 API / 数据
 * - stamp/scan_id/iteration 标识传感器时刻、观测扫描及帧内迭代。
 * - input_points/observation_count 为输入点和有效关联数。
 * - min_eigenvalue 在 DALIO 下有效，普通路径使用 NaN。
 *
 * @par 职责与约定
 * 在观测归并结束、ESKF 求增量之前产生，提前收敛不补发事件。
 * DALIO 的关联数统计在方向投影前完成，不能单独表示保留信息矩阵的秩。
 *
 * @par 使用示例
 * @code{.cpp}
 * model.setIterationSink([](const LI2Sup::ObservationIteration& event) {
 *   const auto used = event.observation_count;
 * });
 * @endcode
 */
struct ObservationIteration {
  double stamp = 0.0;
  std::uint64_t scan_id = 0;
  std::uint32_t iteration = 0;
  std::size_t input_points = 0;
  std::size_t observation_count = 0;
  double min_eigenvalue = std::numeric_limits<double>::quiet_NaN();
};

/**
 * @brief 可跨帧复用容量的观测工作区，以源点索引维持多个数组之间的对应关系。
 *
 * @par 核心 API / 数据
 * - body_points/lengths_m/planes 保存源点、量程和平面系数。
 * - candidate_indices/accepted/has_neighbors/plane_candidates 保存普通路径筛选状态。
 * - samples/nearest_targets 为按需诊断；plane_count 与 DALIO 字段提供统一摘要。
 *
 * @par 职责与约定
 * 工作区由观测模型拥有，TBB 阶段只写各点独立槽位，数组扩容在任务外完成。
 * workspace() 返回借用引用，在下一次 update()/reset() 前读取完成。
 * DALIO 下 plane_count 代表投影前有效关联，弱方向数应结合 weak_dimensions 解读。
 *
 * @par 使用示例
 * @code{.cpp}
 * const auto& summary = frontend.observations().workspace();
 * const auto valid_planes = summary.plane_count;
 * @endcode
 */
struct ObservationWorkspace {
  std::size_t active_count = 0;
  std::size_t plane_count = 0;
  std::size_t input_points = 0;
  std::size_t selected_points = 0;
  int weak_dimensions = 0;
  bool dense = false;
  double min_eigenvalue = std::numeric_limits<double>::quiet_NaN();
  BASIC::VV3 body_points;
  BASIC::VV3 nearest_targets;
  std::vector<float> lengths_m;
  std::vector<int> candidate_indices;
  // One byte per parallel task output; vector<bool> would race on packed words.
  std::vector<std::uint8_t> accepted, has_neighbors, plane_candidates;
  std::vector<PlaneCoefficients> planes;
  std::vector<ObservationSample> samples;
};

/**
 * @brief 点到面观测模型，共用平面拟合和雅可比计算，组织普通与 DALIO 两条更新策略。
 *
 * @par 核心 API / 数据
 * - update()：建立关联、筛选残差、累加信息并调用迭代 ESKF 更新。
 * - setIterationSink()：在每次增量求解之前同步发送计数事件。
 * - workspace()：读取最后线性化的缓存、有效关联数及 DALIO 摘要。
 * - reset()：清空观测序号、缓存和 PMR 工作存储，保留事件回调。
 *
 * @par 职责与约定
 * 输入点在帧末 IMU 系，地图及 filter 位姿属于同一参考系；更新期间地图内容保持稳定。
 * TBB 任务写独立数组元素，信息矩阵用线程局部累加器归并。
 * DALIO 临时容器由调用线程从实例私有 PMR 池分配，任务内部不分配该资源。
 * 自定义上游 memory_resource 须长寿于模型；事件回调须快速返回。
 * capture 决定诊断样本收集，ROS 消息编码由 ObservationPublisher 完成。
 *
 * @par 使用示例
 * @code{.cpp}
 * LI2Sup::PlaneObservationModel model(config.dalio);
 * model.setIterationSink([](const LI2Sup::ObservationIteration& count) { } // 读取
 * count.observation_count); model.update(filter, map, estimation, mapping, scan_end, false, false,
 * timer);
 * @endcode
 */
class PlaneObservationModel {
 public:
  using IterationSink = std::function<void(const ObservationIteration&)>;
  // A custom upstream resource must outlive this model.
  explicit PlaneObservationModel(DalioConfig config = {}, std::pmr::memory_resource* upstream =
                                                              std::pmr::get_default_resource())
      : config_(config),
        scratch_(std::pmr::pool_options{.max_blocks_per_chunk = 1,
                                        .largest_required_pool_block = 4 * 1024 * 1024},
                 upstream) {
    if (config.batch_size <= 0 || config.dense_max_points <= 0 ||
        !std::isfinite(config.min_eigenvalue) || config.min_eigenvalue <= 0)
      throw std::invalid_argument("Invalid DALIO configuration");
  }
  void reset();
  void setIterationSink(IterationSink sink) { iteration_sink_ = std::move(sink); }
  void update(ESKF& filter, LocalVoxelMap& map, const BASIC::CloudPtr& estimation,
              const BASIC::CloudPtr& mapping, double stamp, bool capture, bool timing,
              Timer& timer);
  const ObservationWorkspace& workspace() const { return workspace_; }
  std::uint64_t scanCount() const { return scan_id_; }

 private:
  static inline constexpr int kPlaneNeighbors = 5;
  static inline constexpr double kPlaneDistanceThresholdM = 0.1;
  static inline constexpr double kPlaneInformation = 1000.0;
  using KNNHeapType = KNNHeap<kPlaneNeighbors, BASIC::V3>;
  [[nodiscard]] static bool fitPlane(std::span<const BASIC::V3> points, PlaneCoefficients& plane);
  [[nodiscard]] static bool acceptResidual(const PlaneCoefficients& plane, const BASIC::V3& point,
                                           float length, BASIC::scalar& residual);
  static BASIC::V6d linearizePlane(const BASIC::V3& point, const BASIC::M3d& world_to_body,
                                   const PlaneCoefficients& plane);
  void updateStandard(ESKF& filter, LocalVoxelMap& map, const BASIC::CloudPtr& estimation,
                      const BASIC::CloudPtr& mapping, double stamp, bool capture, bool timing,
                      Timer& timer);
  void updateDalio(ESKF& filter, LocalVoxelMap& map, const BASIC::CloudPtr& estimation,
                   const BASIC::CloudPtr& mapping, double stamp, bool capture, bool timing,
                   Timer& timer);
  void publishIteration(double stamp, std::uint64_t scan, std::uint32_t iteration,
                        std::size_t input, std::size_t observations, double weakest);
  const DalioConfig config_;
  ObservationWorkspace workspace_;
  std::uint64_t scan_id_ = 0;
  IterationSink iteration_sink_;
  // Allocations occur on the calling thread only, before/after parallel loops.
  // The pool outlives all temporary pmr containers and reuses their storage across frames.
  std::pmr::unsynchronized_pool_resource scratch_;
};
}  // namespace LI2Sup
