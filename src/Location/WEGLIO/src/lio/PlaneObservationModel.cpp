#include "lio/PlaneObservationModel.h"

#include <tbb/blocked_range.h>
#include <tbb/enumerable_thread_specific.h>
#include <tbb/parallel_for.h>

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <chrono>
#include <numeric>
#include <random>
#include <stdexcept>

using namespace BASIC;
namespace weg_lio {
bool PlaneObservationModel::fitPlane(std::span<const V3> points, PlaneCoefficients& abcd) {
  const auto N = points.size();
  if (N != 4 && N != 5)
    return false;
  Eigen::Vector3d normvec;
  if (N == 5) {
    Eigen::Matrix<double, 5, 3> A;
    Eigen::Matrix<double, 5, 1> b;
    for (int j = 0; j < 5; j++) {
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    normvec = A.colPivHouseholderQr().solve(b);
  } else {
    Eigen::Matrix<double, 4, 3> A;
    Eigen::Matrix<double, 4, 1> b;

    for (int j = 0; j < N; j++) {
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    normvec = A.colPivHouseholderQr().solve(b);
  }

  double n = normvec.norm();
  if (!std::isfinite(n) || n < 1e-6f)
    return false;

  abcd[3] = 1.0 / n;
  normvec *= abcd[3];
  abcd[0] = normvec[0];
  abcd[1] = normvec[1];
  abcd[2] = normvec[2];

  for (int i = 0; i < N; ++i) {
    const V3& p = points[i];
    auto dist = abcd[0] * p(0) + abcd[1] * p(1) + abcd[2] * p(2) + abcd[3];
    if (std::abs(dist) > kPlaneDistanceThresholdM)
      return false;
  }
  return true;
}

// 计算平面残差
bool PlaneObservationModel::acceptResidual(const std::array<double, 4>& abcd, const V3& point,
                                           const float length, scalar& error) {
  // 按点的量程筛选点到面残差；这里 length 是距离，返回值只决定该观测是否参与更新。
  error = abcd[0] * point[0] + abcd[1] * point[1] + abcd[2] * point[2] + abcd[3];
  return length > 81 * error * error;
}

V6d PlaneObservationModel::linearizePlane(const V3& point, const M3d& world_to_body,
                                          const PlaneCoefficients& plane) {
  const V3d normal(plane[0], plane[1], plane[2]);
  V6d jacobian;
  jacobian.head<3>() = point.cast<double>().cross(world_to_body * normal);
  jacobian.tail<3>() = normal;
  return jacobian;
}
struct ThreadAccumulator {
  M6d HTVH = M6d::Zero();
  V6d HTVr = V6d::Zero();
  std::size_t plane_count = 0;
  ThreadAccumulator() : HTVH(M6d::Zero()), HTVr(V6d::Zero()) {}
};

void PlaneObservationModel::reset() {
  workspace_ = {};
  scan_id_ = 0;
  scratch_.release();
}
void PlaneObservationModel::publishIteration(double stamp, std::uint64_t scan,
                                             std::uint32_t iteration, std::size_t input,
                                             std::size_t observations, double weakest) {
  workspace_.input_points = input;
  workspace_.min_eigenvalue = weakest;
  if (iteration_sink_)
    iteration_sink_({stamp, scan, iteration, input, observations, weakest});
}

// 更新
void PlaneObservationModel::update(ESKF& filter, LocalVoxelMap& map, const CloudPtr& estimation,
                                   const CloudPtr& mapping, double stamp, bool capture, bool timing,
                                   Timer& timer) {
  if (config_.enabled)
    updateDalio(filter, map, estimation, mapping, stamp, capture, timing, timer);    // DA-LIO 更新，逐批次
  else
    updateStandard(filter, map, estimation, mapping, stamp, capture, timing, timer); // 普通更新
}

// 标准更新方法
void PlaneObservationModel::updateStandard(ESKF& filter, LocalVoxelMap& map,
                                           const CloudPtr& estimation, const CloudPtr& mapping,
                                           double stamp, bool capture, bool timing, Timer& timer) {
  const uint64_t scan_id = ++scan_id_;
  // 观测只直接约束 6 维位姿；速度、零偏和重力通过 ESKF 的交叉协方差间接得到修正。
  size_t ptsize = estimation->size();

  // 点数预算是软目标，控制器暂态仍可能超过 20000；全部缓存按实际点数扩容。
  workspace_.body_points.resize(ptsize);
  workspace_.lengths_m.resize(ptsize);
  workspace_.planes.resize(ptsize);
  workspace_.candidate_indices.resize(ptsize);
  workspace_.accepted.assign(ptsize, 0);
  workspace_.has_neighbors.assign(ptsize, 0);
  workspace_.plane_candidates.assign(ptsize, 0);
  // 最近地图点只用于诊断平面支撑距离，不构成距离观测。
  workspace_.nearest_targets.resize(capture ? ptsize : 0);
  workspace_.samples.resize(capture ? ptsize : 0);
  workspace_.plane_count = 0;
  workspace_.active_count = ptsize;
  if (ptsize == 0) {
    return;
  }

  std::iota(workspace_.candidate_indices.begin(), workspace_.candidate_indices.begin() + ptsize, 0);

  for (size_t i = 0; i < ptsize; ++i) {
    const auto& point_body_pcl = estimation->points[i];
    workspace_.body_points[i] = V3(point_body_pcl.x, point_body_pcl.y, point_body_pcl.z);
    workspace_.lengths_m[i] = workspace_.body_points[i].norm();
  }

  map.reset_max_group();
  uint32_t iteration = 0;

  std::chrono::steady_clock::time_point update_start;
  if (timing)
    update_start = std::chrono::steady_clock::now();

  // 闭包观测更新
  const bool updated =
      filter.UpdateObserve([&, this](const ESKF::KFState& kf_state, M6& HTVH, V6& HTVr) {
        const SE3 pose = kf_state.pose;
        const bool reuse_correspondences = kf_state.reuse_correspondences;
        const M3d R_transpose = (pose.R_.transpose()).cast<double>();
        // 每次迭代清空实际采用类型，最终保留最后一次线性化真正送进 ESKF 的观测。
        if (capture)
          std::fill(workspace_.samples.begin(), workspace_.samples.end(), ObservationSample{});
        // TBB 并行化
        tbb::enumerable_thread_specific<ThreadAccumulator> tls_acc;

        tbb::parallel_for(
            tbb::blocked_range<size_t>(0, workspace_.active_count),
            [&](const tbb::blocked_range<size_t>& r) {
              KNNHeapType top_K;
              auto& local_acc = tls_acc.local();
              for (size_t r_s = r.begin(); r_s < r.end(); ++r_s) {
                int idx = workspace_.candidate_indices[r_s];
                V3& point_body = workspace_.body_points[idx];
                V3 point_world = pose * point_body;

                if (reuse_correspondences && !workspace_.accepted[idx])
                  continue;
                workspace_.accepted[idx] = false;
                // 前几次迭代重新查询；收敛阶段固定候选，但仍用当前位姿重新计算残差和门限。
                if (!reuse_correspondences) {
                  top_K.reset();
                  map.getTopK(point_world, top_K);
                  workspace_.plane_candidates[idx] = 0;
                  const bool has_plane =
                      top_K.count >= 4 &&
                      fitPlane(std::span(top_K.points_).first(top_K.count), workspace_.planes[idx]);
                  workspace_.has_neighbors[idx] = top_K.count >= 4;
                  if (has_plane)
                    workspace_.plane_candidates[idx] = 1;
                  if (capture && has_plane) {
                    // KNNHeap 是无序堆，points_[0] 不保证最近，必须显式选最小距离。
                    int nearest = 0;
                    for (int k = 1; k < top_K.count; ++k)
                      if (top_K.dist2_[k] < top_K.dist2_[nearest])
                        nearest = k;
                    workspace_.nearest_targets[idx] = top_K.points_[nearest];
                  }
                }

                if (workspace_.plane_candidates[idx] == 1) {
                  auto& abcd = workspace_.planes[idx];
                  scalar error;
                  if (acceptResidual(abcd, point_world, workspace_.lengths_m[idx], error)) {
                    const V6d J = linearizePlane(point_body, R_transpose, abcd);

                    // 1000 是当前实现的固定残差信息权重；线程各自累加，最后归并以避免写冲突。
                    local_acc.HTVH += J * kPlaneInformation * J.transpose();
                    local_acc.HTVr -= J * kPlaneInformation * error;
                    workspace_.accepted[idx] = true;
                    ++local_acc.plane_count;
                    if (capture)
                      workspace_.samples[idx] = ObservationSample{estimation->points[idx].intensity, 1, error, kPlaneInformation, J};
                  }
                }
                // 无可靠平面或平面残差未通过门限时，直接丢弃该点，不回退到点距离。
              }
            });

        M6d sum_HTVH = M6d::Zero();
        V6d sum_HTVr = V6d::Zero();
        workspace_.plane_count = 0;
        for (const auto& local_acc : tls_acc) {
          sum_HTVH += local_acc.HTVH;
          sum_HTVr += local_acc.HTVr;
          workspace_.plane_count += local_acc.plane_count;
        }
        HTVH = sum_HTVH.cast<scalar>();
        HTVr = sum_HTVr.cast<scalar>();

        // 每次观测回调紧接着一次 ESKF 增量求解；先发布再进入收敛分支，避免漏掉后几轮。
        // 使用线程归并后的真实残差数，不触发完整残差点云诊断，也不改变滤波器输入。
        publishIteration(stamp, scan_id, ++iteration, ptsize, workspace_.plane_count,
                         std::numeric_limits<double>::quiet_NaN());

        if (reuse_correspondences)
          return;

        int retained_count = 0;
        for (size_t i = 0; i < workspace_.active_count; ++i) {
          int idx = workspace_.candidate_indices[i];
          if (!workspace_.has_neighbors[idx])
            continue;
          workspace_.candidate_indices[retained_count] = idx;
          retained_count++;
        }

        workspace_.active_count = retained_count;
      });
  if (timing)
    timer.AddSample("[state_estimation]", std::chrono::duration<double, std::milli>(
                                              std::chrono::steady_clock::now() - update_start)
                                              .count());

  if (!updated)
    throw std::runtime_error("ESKF observation update failed");
}

void PlaneObservationModel::updateDalio(ESKF& filter, LocalVoxelMap& map,
                                        const CloudPtr& estimation, const CloudPtr& mapping,
                                        double stamp, bool capture, bool timing, Timer& timer) {
  // Experimental DALIO path: select measurements first, then ONE iterated update.
  struct Row {
    V3 point;
    std::array<double, 4> plane;
    V6d J;
    double residual;
    std::size_t source = 0;
    V3 nearest = V3::Zero();
  };

  // 记录帧数
  const auto scan_id = ++scan_id_;
  const SE3 prior_pose = filter.GetSE3();
  const auto prior_cov = filter.GetCov();
  workspace_.plane_count = 0;
  workspace_.input_points = 0;
  workspace_.gain_batches = 0;
  workspace_.target_met = false;
  workspace_.selected_points = 0;
  workspace_.weak_dimensions = 0;
  workspace_.dense = false;
  if (capture)
    workspace_.samples.clear();
  BASIC::CloudPtr pool = estimation;
  std::pmr::vector<std::size_t> selected{&scratch_};
  std::pmr::vector<Row> rows{&scratch_};

  // 使用位姿和平面法向量计算雅克比矩阵
  auto associate = [&](const SE3& pose, const PointType& pt, Row& row) {
    row.point = pt.getVector3fMap();
    const V3 world = pose * row.point;
    KNNHeapType neighbors;
    map.getTopK(world, neighbors);
    if (neighbors.count < 4 ||
        !fitPlane(std::span(neighbors.points_).first(neighbors.count), row.plane))
      return false;
    scalar error;
    if (!acceptResidual(row.plane, world, row.point.norm(), error))
      return false;
    if (capture) {
      int nearest = 0;
      for (int k = 1; k < neighbors.count; ++k)
        if (neighbors.dist2_[k] < neighbors.dist2_[nearest])
          nearest = k;
      row.nearest = neighbors.points_[nearest];
    }
    row.J = linearizePlane(row.point, pose.R_.transpose().cast<double>(), row.plane);
    row.residual = error;
    return row.J.allFinite() && std::isfinite(row.residual);
  };
  std::pmr::vector<Row> batch_rows{&scratch_};
  std::pmr::vector<uint8_t> batch_valid{&scratch_};

  // 利用 TBB 并行计算不同行观测的雅可比矩阵
  // Compute associations in parallel, then merge in the original batch order so
  // the deterministic shuffled order and the early-stop threshold are preserved.
  auto associate_indices = [&](const SE3& pose, std::span<const std::size_t> indices,
                               std::size_t begin, std::size_t end) {
    const std::size_t count = end - begin;
    batch_rows.resize(count);
    batch_valid.assign(count, 0);
    if (count == 0)
      return;
    tbb::parallel_for(tbb::blocked_range<std::size_t>(0, count),
                      [&](const tbb::blocked_range<std::size_t>& range) {
                        for (std::size_t i = range.begin(); i < range.end(); ++i) {
                          Row row;
                          row.source = indices[begin + i];
                          if (associate(pose, (*pool)[row.source], row)) {
                            batch_rows[i] = std::move(row);
                            batch_valid[i] = 1;
                          }
                        }
                      });
  };

  // 利用现在的位姿，计算观测矩阵和特征值，分批次计算特征值，直到大于阈值
  auto select = [&](const SE3& selection_pose) {
    workspace_.plateau = false;
    workspace_.target_met = false;
    workspace_.last_gain = 0;
    int low_batches = 0;
    M6d L = M6d::Identity(), previous = M6d::Identity();
    M6d weak = M6d::Identity();
    bool monitor = config_.monitor_gain;
    if (monitor) {
      M6d P = prior_cov.topLeftCorner<6, 6>().cast<double>();
      Eigen::LLT<M6d> factor((P + P.transpose()) * .5);
      monitor = factor.info() == Eigen::Success;
      if (monitor) L = factor.matrixL();
    }
    selected.clear();
    rows.clear();
    std::pmr::vector<std::size_t> order(pool->size(), &scratch_);
    std::iota(order.begin(), order.end(), 0);
    std::mt19937 rng(47);  // Reproducible spatial mixing rather than hash iteration prefixes.
    // 批次随机打乱
    std::shuffle(order.begin(), order.end(), rng);
    M6d information = M6d::Zero();

    // 批次循环，并且判断阈值
    for (std::size_t start = 0; start < order.size();
         start += config_.batch_size)
    {
      const auto end = std::min(order.size(), start + static_cast<std::size_t>(config_.batch_size));
      associate_indices(selection_pose, order, start, end);
      for (std::size_t k = 0; k < batch_rows.size(); ++k)
      {
        selected.push_back(order[start + k]);
        if (!batch_valid[k])
          continue;
        // 信息矩阵累加
        information.noalias() += batch_rows[k].J * batch_rows[k].J.transpose();
        // 堆叠雅可比
        rows.push_back(std::move(batch_rows[k]));
      }

      // 特征分解
      Eigen::SelfAdjointEigenSolver<M6d> eig(information);

      // Compare posterior variance along the SAME old weak directions.
      // Keep the original geometric threshold for degeneracy projection.
      ++workspace_.gain_batches;
      if (monitor && eig.info() == Eigen::Success) {
        const M6d G = 1000.0 * L.transpose() * information * L;
        Eigen::SelfAdjointEigenSolver<M6d> spectrum(G);
        if (spectrum.info() != Eigen::Success) {
          monitor = false;
        } else {
          const auto& U = spectrum.eigenvectors();
          const V6d variance = (1.0 + spectrum.eigenvalues().array().max(0.0)).inverse();
          const M6d current = U * variance.asDiagonal() * U.transpose();
          const double before = (weak * previous).trace();
          workspace_.last_gain = before > 1e-12
              ? std::clamp((weak * (previous - current)).trace() / before, 0.0, 1.0) : 1.0;
          previous = current;
          weak.setZero();
          for (int j = 0; j < 6; ++j)
            if (spectrum.eigenvalues()[j] < 1.0)
              weak.noalias() += U.col(j) * U.col(j).transpose();
          // No remaining normalized weak dimension: the relative variance
          // target is satisfied. Retain the geometric projector in the update.
          if (config_.stop_on_plateau && weak.trace() < .5 && rows.size() >= 64 &&
              end < order.size() && eig.eigenvalues()[0] < config_.min_eigenvalue) {
            workspace_.target_met = true;
            return true;
          }
          low_batches = workspace_.last_gain < config_.min_gain ? low_batches + 1 : 0;
          if (config_.stop_on_plateau && end < order.size() &&
              end >= std::size_t(config_.min_batches) * config_.batch_size &&
              low_batches >= config_.patience && rows.size() >= 64 &&
              eig.eigenvalues()[0] < config_.min_eigenvalue) {
            workspace_.plateau = true;
            return false;
          }
        }
      }
      // 判断最小特征值是否满足阈值条件
      if (eig.info() == Eigen::Success && eig.eigenvalues()[0] >= config_.min_eigenvalue)
        return true;
    }
    return false;
  };
  std::chrono::steady_clock::time_point select_start;
  if (timing)
    select_start = std::chrono::steady_clock::now();
  map.reset_max_group();

  // 堆叠
  bool sufficient = select(prior_pose);
  bool dense = false;
  // Replace the coarse candidate pool: never accumulate overlapping resolutions twice.
  if (!sufficient && !workspace_.plateau && mapping && mapping->size() > pool->size()) { //如果所有点都没办法达到最小特征值阈值条件，
    pool.reset(new PointCloudType(*mapping));
    if (pool->size() > static_cast<std::size_t>(config_.dense_max_points)) {
      std::mt19937 rng(47);
      std::shuffle(pool->points.begin(), pool->points.end(), rng);
      pool->resize(config_.dense_max_points);
    }
    if (pool->size() > estimation->size()) {
      dense = true;
      sufficient = select(prior_pose);
    } else {
      pool = estimation;
      sufficient = select(prior_pose);
    }
  }
  if (timing)
    timer.AddSample("[batch_select]", std::chrono::duration<double, std::milli>(
                                          std::chrono::steady_clock::now() - select_start)
                                          .count());
  if (pool->empty()) {
    workspace_.plane_count = 0;
    return;
  }
  uint32_t iteration = 0;
  double weakest = 0;
  int weak_dimensions = 6;
  std::chrono::steady_clock::time_point update_start;
  if (timing)
    update_start = std::chrono::steady_clock::now();

  // 并行观测更新
  const bool updated = filter.UpdateObserve([&](const ESKF::KFState& state, M6& A, V6& b) {
    // First linearization reuses selection associations; subsequent ones re-associate.
    if (iteration) {
      rows.clear();
      associate_indices(state.pose, selected, 0, selected.size());
      for (std::size_t i = 0; i < batch_rows.size(); ++i)
        if (batch_valid[i])
          rows.push_back(std::move(batch_rows[i]));
    }
    M6d geometry = M6d::Zero();
    for (const auto& row : rows) geometry.noalias() += row.J * row.J.transpose();
    Eigen::SelfAdjointEigenSolver<M6d> eig(geometry);

    //
    // A prefix may lose information after relinearization: exhaust the pool
    // before suppressing any direction. All rows are rebuilt, never appended twice.
    if (!workspace_.plateau && !workspace_.target_met && eig.info() == Eigen::Success && eig.eigenvalues()[0] < config_.min_eigenvalue &&
        selected.size() < pool->size()) {
      selected.resize(pool->size());
      std::iota(selected.begin(), selected.end(), 0);
      rows.clear();
      geometry.setZero();
      associate_indices(state.pose, selected, 0, selected.size());
      for (std::size_t i = 0; i < batch_rows.size(); ++i) {
        if (!batch_valid[i])
          continue;
        geometry.noalias() += batch_rows[i].J * batch_rows[i].J.transpose();
        rows.push_back(std::move(batch_rows[i]));
      }
      eig.compute(geometry);
    }
    if (!workspace_.plateau && !workspace_.target_met && !dense && eig.info() == Eigen::Success && eig.eigenvalues()[0] < config_.min_eigenvalue &&
        mapping && mapping->size() > pool->size() &&
        static_cast<std::size_t>(config_.dense_max_points) > pool->size()) {
      pool.reset(new PointCloudType(*mapping));
      if (pool->size() > static_cast<std::size_t>(config_.dense_max_points)) {
        std::mt19937 rng(47);
        std::shuffle(pool->points.begin(), pool->points.end(), rng);
        pool->resize(config_.dense_max_points);
      }
      dense = true;
      select(state.pose);
      geometry.setZero();
      for (const auto& row : rows) geometry.noalias() += row.J * row.J.transpose();
      eig.compute(geometry);
    }
    M6d projector = M6d::Zero();
    weak_dimensions = 0;
    if (eig.info() == Eigen::Success) {
      weakest = eig.eigenvalues()[0];
      for (int i = 0; i < 6; ++i) {
        if (eig.eigenvalues()[i] >= config_.min_eigenvalue)
          projector.noalias() += eig.eigenvectors().col(i) * eig.eigenvectors().col(i).transpose();
        else
          ++weak_dimensions;
      }
    } else {
      weakest = 0;
      weak_dimensions = 6;
    }
    // Transport the original propagated covariance to the current iteration chart.
    ESKF::COV transport = ESKF::COV::Identity();
    const V3 angle = (SO3(prior_pose.R_).inverse() * SO3(state.pose.R_)).log_vee();
    transport.template block<3, 3>(0, 0) = M3::Identity() - 0.5 * SO3::hat(angle);
    const M6d pose_cov = (transport * prior_cov * transport.transpose())
                             .template topLeftCorner<6, 6>()
                             .cast<double>();
    if (capture) {
      workspace_.body_points.resize(pool->size());
      workspace_.planes.resize(pool->size());
      workspace_.nearest_targets.resize(pool->size());
      workspace_.samples.assign(pool->size(), ObservationSample{});
    }
    M6d sum = M6d::Zero();
    V6d gradient = V6d::Zero();
    tbb::enumerable_thread_specific<ThreadAccumulator> tls_acc;
    tbb::parallel_for(tbb::blocked_range<std::size_t>(0, rows.size()),
                      [&](const tbb::blocked_range<std::size_t>& range) {
                        auto& local_acc = tls_acc.local();
                        for (std::size_t i = range.begin(); i < range.end(); ++i) {
                          const auto& row = rows[i];
                          const V6d projected = projector * row.J;
                          const V6d removed = row.J - projected;
                          const double variance =
                              0.001 + std::max(0.0, removed.dot(pose_cov * removed));
                          local_acc.HTVH.noalias() += projected * projected.transpose() / variance;
                          local_acc.HTVr.noalias() -= projected * row.residual / variance;
                          if (capture) {
                            workspace_.samples[row.source] =
                                ObservationSample{pool->points[row.source].intensity, 1, row.residual, 1.0 / variance, projected};
                            workspace_.body_points[row.source] = row.point;
                            workspace_.planes[row.source] = row.plane;
                            workspace_.nearest_targets[row.source] = row.nearest;
                          }
                        }
                      });
    for (const auto& local_acc : tls_acc) {
      sum += local_acc.HTVH;
      gradient += local_acc.HTVr;
    }
    A = sum.cast<scalar>();
    b = gradient.cast<scalar>();
    workspace_.plane_count = rows.size();
    publishIteration(stamp, scan_id, ++iteration, pool->size(), rows.size(), weakest);
  });
  if (timing)
    timer.AddSample("[state_estimation]", std::chrono::duration<double, std::milli>(
                                              std::chrono::steady_clock::now() - update_start)
                                              .count());
  if (!updated)
    throw std::runtime_error("ESKF observation update failed");
  workspace_.selected_points = selected.size();
  workspace_.weak_dimensions = weak_dimensions;
  workspace_.dense = dense;
}

}  // namespace weg_lio
