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

namespace weg_lio {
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
  float intensity = 0.0f;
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
 * model.setIterationSink([](const weg_lio::ObservationIteration& event) {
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
  std::size_t gain_batches = 0;
  double last_gain = 0;
  bool plateau = false;
  bool target_met = false;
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
 * weg_lio::PlaneObservationModel model(config.dalio);
 * model.setIterationSink([](const weg_lio::ObservationIteration& count) { } // 读取
 * count.observation_count); model.update(filter, map, estimation, mapping, scan_end, false, false,
 * timer);
 * @endcode
 */
class PlaneObservationModel {
 public:
  // 每次观测迭代的计数事件回调类型。
  using IterationSink = std::function<void(const ObservationIteration&)>;
  // A custom upstream resource must outlive this model.
  // ==================== 核心 API ====================
  /*! 构造点到面观测模型及其可复用工作区。
   * @param config DALIO 选择与弱方向抑制配置
   * @param upstream 私有 PMR 池的上游内存资源，生命周期必须长于本对象
   * @throws std::invalid_argument DALIO 批大小、密集点数或特征值门限无效时抛出
   */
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
  /*! 清空工作区、观测序号和 PMR 池，保留迭代事件回调及配置。 */
  void reset();
  /*! 设置每轮增量求解前同步调用的计数事件回调；传空函数可取消。 */
  void setIterationSink(IterationSink sink) { iteration_sink_ = std::move(sink); }
  /*! 为当前估计点云建立平面观测，并驱动 ESKF 完成本帧迭代更新。
   * @param filter 待更新的 ESKF；地图与点云须处于其当前参考系
   * @param map 查询近邻的局部体素地图，更新期间必须保持内容稳定
   * @param estimation 帧末 IMU 系中用于关联和估计的采样点云
   * @param mapping 帧末 IMU 系中用于入图的点云；DALIO 回退时作为更密集候选池
   * @param stamp 本扫描结束的传感器时间，用于诊断事件
   * @param capture 是否保存最后线性化的点级残差、平面与雅可比样本
   * @param timing 是否向 timer 累计选择/求解耗时
   * @param timer 所属前端的阶段计时器
   * @throws std::runtime_error ESKF 数值更新失败时抛出
   * @note config_.enabled 决定走普通迭代路径还是 DALIO 分批选择路径；有效关联数写入
   *       workspace().plane_count，并在每轮求解前触发 IterationSink。
   */
  void update(ESKF& filter, LocalVoxelMap& map, const BASIC::CloudPtr& estimation,
              const BASIC::CloudPtr& mapping, double stamp, bool capture, bool timing,
              Timer& timer);
  /*! 返回最近一次观测更新的复用工作区及统计摘要。 */
  const ObservationWorkspace& workspace() const { return workspace_; }
  /*! 返回自 reset() 以来已处理的观测扫描数。 */
  std::uint64_t scanCount() const { return scan_id_; }

 private:
  // ==================== 核心常量与类型 ====================
  // 拟合点到面平面使用的近邻数
  static inline constexpr int kPlaneNeighbors = 5;
  // 拟合平面的最大允许点到面距离，单位米
  static inline constexpr double kPlaneDistanceThresholdM = 0.1;
  // 普通路径中每条有效平面残差的固定信息权重
  static inline constexpr double kPlaneInformation = 1000.0;
  using KNNHeapType = KNNHeap<kPlaneNeighbors, BASIC::V3>;

  // ==================== 核心 API ====================
  /*! 从 4 或 5 个近邻点拟合平面，并拒绝含明显离群点的候选。
   * @param points 近邻点集合，大小须为 4 或 5
   * @param plane 输出平面系数 [a, b, c, d]，满足 a*x+b*y+c*z+d=0
   * @return 平面法向有效且所有参与点均通过距离门限时返回 true
   */
  [[nodiscard]] static bool fitPlane(std::span<const BASIC::V3> points, PlaneCoefficients& plane);
  /*! 计算带符号点到面残差，并按量程自适应门限决定是否接受该观测。
   * @param plane 平面系数
   * @param point 待检验点
   * @param length 点相对传感器中心的距离（米）
   * @param residual 输出带符号点到面残差
   * @return |residual| 小于 length^0.5/9 时返回 true
   */
  [[nodiscard]] static bool acceptResidual(const PlaneCoefficients& plane, const BASIC::V3& point,
                                           float length, BASIC::scalar& residual);
  /*! 在给定位姿处计算点到面残差对 6 维位姿增量的雅可比。
   * @param point 机体系中的源点
   * @param world_to_body 当前参考系到机体系的旋转
   * @param plane 参考系中的平面系数
   * @return [旋转部分, 平移部分] 的 6 维雅可比
   */
  static BASIC::V6d linearizePlane(const BASIC::V3& point, const BASIC::M3d& world_to_body,
                                   const PlaneCoefficients& plane);
  /*! 普通迭代路径：前几轮查询近邻并拟合平面，之后复用关联；每轮用当前位姿重算残差并累加有效观测。 */
  void updateStandard(ESKF& filter, LocalVoxelMap& map, const BASIC::CloudPtr& estimation,
                      const BASIC::CloudPtr& mapping, double stamp, bool capture, bool timing,
                      Timer& timer);
  /*! DALIO 实验路径：先分批选择满足几何信息门限的观测，再基于投影后的信息矩阵迭代更新。 */
  void updateDalio(ESKF& filter, LocalVoxelMap& map, const BASIC::CloudPtr& estimation,
                   const BASIC::CloudPtr& mapping, double stamp, bool capture, bool timing,
                   Timer& timer);
  /*! 在每轮 ESKF 增量求解前更新输入点数并发布迭代计数事件。 */
  void publishIteration(double stamp, std::uint64_t scan, std::uint32_t iteration,
                        std::size_t input, std::size_t observations, double weakest);
 private:
  // ==================== 核心成员 ====================
  // 观测模型配置，enabled 切换普通/DALIO 路径
  const DalioConfig config_;
  // 跨帧复用的点云、平面、关联状态及诊断样本工作区
  ObservationWorkspace workspace_;
  // 自 reset() 后已执行的观测更新扫描序号
  std::uint64_t scan_id_ = 0;
  // 每轮增量求解前调用的计数回调，可为空
  IterationSink iteration_sink_;
  // Allocations occur on the calling thread only, before/after parallel loops.
  // The pool outlives all temporary pmr containers and reuses their storage across frames.
  // DALIO 临时容器的非线程安全私有内存池，仅在调用线程分配/释放
  std::pmr::unsynchronized_pool_resource scratch_;
};
}  // namespace weg_lio
