#include "rpgo/core/Backend.hpp"
#include "Scancontext.h"
#include "SessionRecorder.hpp"
#include "StageTiming.hpp"
#include "rpgo/core/GraphOptimizer.hpp"
#include "rpgo/core/LoopRegistration.hpp"
#include "rpgo/core/MapWriter.hpp"
#include "rpgo/utils/RegistrationLog.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <gtsam/geometry/Pose3.h>
#include <mutex>
#include <optional>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <stdexcept>
#include <thread>

namespace rpgo
{
  namespace
  {
    using Clock = std::chrono::steady_clock;
    // 时间单位转换
    double milliseconds(Clock::time_point start)
    {
      return std::chrono::duration<double, std::milli>(Clock::now() - start)
          .count();
    }
    // setting 有效性检测
    void validate(const Settings &s)
    {
      validateRegistrationSettings(s.registration);
      if (s.target_window != "past" && s.target_window != "auto")
        throw std::invalid_argument("registration_target_window must be past or auto");
      if ((s.descriptor != "sc" && s.descriptor != "solid") ||
          s.sc_num_rings < 1 || s.sc_num_sectors < 1 ||
          !std::isfinite(s.sc_max_radius) || s.sc_max_radius <= 0 ||
          !std::isfinite(s.sc_lidar_height) ||
          s.solid_num_range < 1 || s.solid_num_angle < 1 || s.solid_num_height < 1 ||
          s.solid_candidate_count < 1 || !std::isfinite(s.solid_min_similarity) ||
          s.solid_min_similarity < 0 || s.solid_min_similarity > 1 ||
          !std::isfinite(s.solid_fov_up) || !std::isfinite(s.solid_fov_down) ||
          s.solid_fov_down < -90 || s.solid_fov_up > 90 || s.solid_fov_up <= s.solid_fov_down ||
          !std::isfinite(s.solid_min_range) || !std::isfinite(s.solid_max_range) ||
          s.solid_min_range < 0 || s.solid_max_range <= s.solid_min_range ||
          !std::isfinite(s.solid_voxel_size) || s.solid_voxel_size < 0 ||
          !validRigidTransform(s.body_from_sensor.matrix()))
        throw std::invalid_argument("Invalid descriptor or sensor extrinsic settings");
      for (double value :
           {s.candidate_radius_m, s.sc_distance_threshold, s.registration_budget_ms,
            s.prior_translation_sigma, s.prior_rotation_sigma,
            s.odom_translation_sigma, s.odom_rotation_sigma,
            s.loop_translation_sigma, s.loop_rotation_sigma, s.loop_huber_k})
        if (!std::isfinite(value) || value <= 0)
          throw std::invalid_argument(
              "RPGO scales/noise must be finite and positive");
      if (!std::isfinite(s.loop_min_time_separation_s) ||
          s.loop_min_time_separation_s < 0 || !std::isfinite(s.cloud_voxel_size) ||
          s.cloud_voxel_size < 0 || s.sc_distance_threshold > 2 ||
          s.sc_candidate_count < 1 || s.registration_top_k < 1 ||
          s.loop_min_interval < 0 || s.registration_queue_capacity < 1 ||
          s.submap.max_frames < 1 || !std::isfinite(s.submap.max_duration) ||
          s.submap.max_duration <= 0 || !std::isfinite(s.submap.max_travel) ||
          s.submap.max_travel <= 0)
        throw std::invalid_argument("Invalid RPGO retrieval/window/queue settings");
    }
  } // namespace

  Cloud::Ptr downsample(const Cloud::ConstPtr &cloud, double voxel,
                        std::size_t cap)
  {
    Cloud::Ptr result(new Cloud);
    if (!cloud || cloud->empty())
      return result;
    if (voxel > 0)
    {
      pcl::VoxelGrid<pcl::PointXYZI> grid;
      grid.setLeafSize(voxel, voxel, voxel);
      grid.setInputCloud(cloud);
      grid.filter(*result);
    }
    else
      *result = *cloud;
    if (cap && result->size() > cap)
    {
      Cloud::Ptr limited(new Cloud);
      limited->reserve(cap);
      for (std::size_t k = 0; k < cap; ++k)
        limited->push_back((*result)[k * result->size() / cap]);
      return limited;
    }
    return result;
  }
  Cloud::Ptr buildMap(const Snapshot &snapshot, double voxel,
                      std::size_t max_frames, std::size_t cap)
  {
    Cloud::Ptr merged(new Cloud);
    const auto first = max_frames && snapshot.frames.size() > max_frames
                           ? snapshot.frames.size() - max_frames
                           : 0;
    // 拼接地图
    for (std::size_t i = first; i < snapshot.frames.size(); ++i)
    {
      Cloud transformed;
      const auto &f = snapshot.frames[i];
      const auto sampled = downsample(f.cloud, 0, cap);
      pcl::transformPointCloud(*sampled, transformed,
                               f.map_pose.matrix().cast<float>().eval());
      *merged += transformed;
    }
    return downsample(merged, voxel);
  }

  class Backend::Impl
  {
  public:
    Impl(Settings settings, Callbacks callbacks)
        : settings_(std::move(settings)), callbacks_(std::move(callbacks)),
          extractor_(solidConfig(settings_)), source_(settings_.submap),
          graph_(settings_, GraphOptimizer::UpdateMode::Incremental)
    {
      validate(settings_);
      if (!settings_.session_dir.empty())
        recorder_ = std::make_unique<SessionRecorder>(settings_);
      auto timing_dir = std::filesystem::path(settings_.timing_dir);
      if (timing_dir.empty() && recorder_)
        timing_dir = std::filesystem::path(settings_.session_dir) / "timing";
      if (!timing_dir.empty())
      {
        timing_ = std::make_unique<StageTiming>(timing_dir);
        log(LogLevel::Info, "RPGO timings: %s", std::filesystem::absolute(timing_dir).string().c_str());
      }
      log(LogLevel::Info, "Graph solver=%s update=incremental_isam2 PCM odom_threshold=%.3f lc_threshold=%.3f",
          settings_.graph_solver.c_str(), settings_.pcm_odom_threshold,
          settings_.pcm_lc_threshold);
      log(LogLevel::Info, "Odometry covariance mode=%s", settings_.odom_covariance_mode.c_str());
      log(LogLevel::Info, "Loop registration: coarse_registration_method=%s TargetWindow=%s BudgetMs=%.0f",
          settings_.registration.coarse_registration_method.c_str(), settings_.target_window.c_str(),
          settings_.registration_budget_ms);
      // ！！！！ 工作线程 ！！！！
      worker_ = std::thread(&Impl::worker, this);
    }
    ~Impl()
    {
      // Producers must already have stopped before destruction.
      wait();
      stopping_ = true;
      queue_cv_.notify_all();
      if (worker_.joinable())
        worker_.join();
      if (timing_)
      {
        try
        {
          timing_->finish();
        }
        catch (const std::exception &e)
        {
          log(LogLevel::Error, "%s", e.what());
        }
      }
    }
    template <class... Args>
    void log(LogLevel level, const char *format, Args... args) const noexcept
    {
      if (!callbacks_.log)
        return;
      try
      {
        if constexpr (sizeof...(Args) == 0)
        {
          callbacks_.log(level, std::string(format));
          return;
        }
        else
        {
          const int size = std::snprintf(nullptr, 0, format, args...);
          if (size < 0)
            return;
          std::string text(static_cast<std::size_t>(size) + 1, '\0');
          std::snprintf(text.data(), text.size(), format, args...);
          text.resize(size);
          callbacks_.log(level, text);
        }
      }
      catch (...)
      {
      } // User diagnostics must not kill a registration worker.
    }
    Snapshot snapshot() const
    {
      std::lock_guard<std::mutex> lock(graph_mutex_);
      if (faulted_)
        throw std::runtime_error("RPGO pose graph is faulted");
      return snapshot_;
    }
    void wait()
    {
      std::lock_guard<std::mutex> input_lock(input_mutex_);
      std::unique_lock<std::mutex> lock(queue_mutex_);
      idle_cv_.wait(lock, [this]
                    { return tasks_.empty() && !busy_; });
    }
    void finishSession(double map_voxel_size)
    {
      if (!recorder_)
        return;
      wait();
      std::lock_guard<std::mutex> lock(graph_mutex_);
      if (faulted_)
        throw std::runtime_error("Cannot finalize a faulted session");
      const auto begin = Clock::now();
      recorder_->finish(snapshot_, loop_measurements_, map_voxel_size);
      record("session_finalize", snapshot_.frames.size() - 1,
             snapshot_.frames.back().stamp_ns, milliseconds(begin));
    }
    void record(std::string_view stage, std::size_t sequence, std::int64_t stamp_ns, double duration,
                std::optional<std::size_t> historical = {}, std::optional<std::size_t> loops = {},
                std::optional<std::size_t> active = {})
    {
      if (timing_)
        timing_->add(stage, sequence, stamp_ns, duration, historical, loops, active);
    }
    void notify(const Snapshot &snapshot, bool loop) const noexcept
    {
      if (!callbacks_.on_update)
        return;
      try
      {
        callbacks_.on_update(snapshot, loop);
      }
      catch (const std::exception &e)
      {
        log(LogLevel::Error, "RPGO update callback failed: %s", e.what());
      }
      catch (...)
      {
        log(LogLevel::Error, "RPGO update callback failed");
      }
    }
    bool eligible(std::int64_t stamp, const Eigen::Vector3d &query_in_map,
                  std::size_t h) const
    {
      if (h >= snapshot_.frames.size())
        return false;
      const auto &past = snapshot_.frames[h];
      // Preserve nanosecond boundaries: exactly 30 seconds is excluded.
      const long double gap = static_cast<long double>(stamp - past.stamp_ns);
      return gap >
                 static_cast<long double>(settings_.loop_min_time_separation_s) *
                     1000000000.0L &&
             (past.map_pose.translation() - query_in_map).norm() <=
                 settings_.candidate_radius_m;
    }

    // 主要参数，关键帧处理
    IngestResult ingest(const Keyframe &input)
    {
      std::lock_guard<std::mutex> input_lock(input_mutex_);
      auto reject = [&](const std::string &reason)
      {
        log(LogLevel::Warning, "Ignoring keyframe %llu: %s",
            static_cast<unsigned long long>(input.id), reason.c_str());
        return IngestResult{false, 0, reason};
      };

      // 回环拒绝相关的检查
      if (stopping_ || faulted_)
        return reject("backend stopped or faulted");
      if (last_id_ && input.id <= *last_id_)
        return reject("duplicate or out-of-order keyframe ID");
      if (input.stamp_ns < 0 || (last_stamp_ && input.stamp_ns < *last_stamp_))
        return reject("sensor time moved backwards; start a new session");
      if (!validRigidTransform(input.odom_from_body.matrix()))
        return reject("invalid odometry transform");
      if (!input.cloud)
        return reject("missing body-frame cloud");
      const auto begin = Clock::now();
      // 滤出三维点坐标或者强度有无限的三维点 input.cloud -> finite
      Cloud::Ptr finite(new Cloud);
      finite->reserve(input.cloud->size());
      for (auto p : *input.cloud)
      {
        if (!p.getVector3fMap().allFinite())
          continue;
        if (!std::isfinite(p.intensity))
          p.intensity = 0;
        finite->push_back(p);
      }
      // 降采样 finite -> cloud
      auto cloud = downsample(finite, settings_.cloud_voxel_size,
                              settings_.cloud_max_points);
      // 点云三维点数量过少
      if (cloud->size() < 10)
        return reject("sparse keyframe after filtering");
      const double filter_ms = milliseconds(begin);
      if (last_id_ && input.id != *last_id_ + 1)
        log(LogLevel::Warning,
            "Keyframe ID gap: %llu followed by %llu; using dense backend indices",
            static_cast<unsigned long long>(*last_id_),
            static_cast<unsigned long long>(input.id));
      // 当前任务的序号
      std::size_t index;
      bool cooled;
      {
        std::lock_guard<std::mutex> lock(graph_mutex_);
        index = snapshot_.frames.size();
        cooled = !last_loop_ ||
                 index - *last_loop_ >=
                     static_cast<std::size_t>(settings_.loop_min_interval);
      }
      auto source = source_;
      // Local duration arithmetic avoids losing sub-microsecond precision at
      // epoch timestamps.
      const auto origin = first_stamp_.value_or(input.stamp_ns);
      // 添加当前关键帧到子图窗口
      source.append(
          {index, (input.stamp_ns - origin) * 1e-9, input.odom_from_body, cloud});
      Task task;
      task.index = index;
      task.stamp_ns = input.stamp_ns;
      task.cloud = cloud;
      task.source = source;
      const auto descriptor_begin = Clock::now();
      const bool use_solid = settings_.descriptor == "solid";
      auto sc = scanContext(settings_);
      Descriptor descriptor;
      if (settings_.enable_loop_closing)
      {
        Cloud sensor_cloud;
        pcl::transformPointCloud(*cloud, sensor_cloud,
            settings_.body_from_sensor.inverse().matrix().cast<float>().eval());
        if (use_solid)
        {
          auto solid = describeSolid(extractor_, sensor_cloud);
          descriptor.context = std::move(solid.asolid);
          descriptor.key = std::move(solid.rsolid);
        }
        else
        {
          descriptor.context = sc.makeScancontext(sensor_cloud);
          descriptor.key = sc.makeRingkeyFromScancontext(descriptor.context);
        }
      }
      const double descriptor_ms = milliseconds(descriptor_begin);
      const auto search_begin = Clock::now();
      const bool searched = cooled && descriptor.context.squaredNorm() > 0 &&
                            (!use_solid || descriptor.key.squaredNorm() > 0);
      if (searched)
      {
        struct Match
        {
          double score;
          std::size_t index;
          double yaw = 0;
        };
        std::vector<Match> matches;
        {
          std::lock_guard<std::mutex> lock(graph_mutex_);
          const Eigen::Vector3d query_in_map =
              snapshot_.map_from_odom * input.odom_from_body.translation();
          for (std::size_t h = 0; h + 1 < index; ++h)
            if (eligible(input.stamp_ns, query_in_map, h) &&
                descriptors_[h].context.squaredNorm() > 0 &&
                (!use_solid || descriptors_[h].key.squaredNorm() > 0))
              matches.push_back({(descriptors_[h].key - descriptor.key).squaredNorm(), h});
        }
        auto less = [](const Match &a, const Match &b)
        {
          return std::pair{a.score, a.index} < std::pair{b.score, b.index};
        };
        const auto limit = use_solid ? settings_.solid_candidate_count : settings_.sc_candidate_count;
        const auto count = std::min(matches.size(), static_cast<std::size_t>(limit));
        std::partial_sort(matches.begin(), matches.begin() + count, matches.end(), less);
        matches.resize(count);
        for (auto &m : matches)
        {
          auto &past = descriptors_[m.index];
          if (use_solid)
          {
            m.score = 1.0 - solid::Extractor::loop_similarity(descriptor.key, past.key);
            // SOLiD's upstream API reports the winning sector one-based.
            // RPGO needs the zero-based rotation from query into target.
            const double sector = 360.0 / descriptor.context.size();
            const double degrees = solid::Extractor::pose_yaw_deg(descriptor.context, past.context) - sector;
            m.yaw = std::remainder(degrees, 360.0) * (std::acos(-1.0) / 180.0);
          }
          else
          {
            const auto [distance, shift] = sc.distanceBtnScanContext(past.context, descriptor.context);
            m.score = distance;
            m.yaw = shift * (2 * std::acos(-1.0) / sc.PC_NUM_SECTOR);
          }
        }
        std::erase_if(matches, [&](const Match &m)
                      { return !std::isfinite(m.score) || !std::isfinite(m.yaw) ||
                               (use_solid ? m.score > 1.0 - settings_.solid_min_similarity
                                          : m.score >= settings_.sc_distance_threshold); });
        std::sort(matches.begin(), matches.end(), less);
        std::lock_guard<std::mutex> lock(graph_mutex_);
        const Eigen::Vector3d query_in_map =
            snapshot_.map_from_odom * input.odom_from_body.translation();
        for (const auto &m : matches)
        {
          if (task.candidates.size() >=
              static_cast<std::size_t>(settings_.registration_top_k))
            break;
          // The worker may have committed a loop while descriptors were compared.
          if (!eligible(input.stamp_ns, query_in_map, m.index))
            continue;
          if (std::any_of(task.candidates.begin(), task.candidates.end(),
                          [&](const Candidate &c)
                          {
                            return c.historical > m.index
                                       ? c.historical - m.index <= 2
                                       : m.index - c.historical <= 2;
                          }))
            continue;
          // 子图窗口
          SubmapWindow target(settings_.submap);
          const auto max = static_cast<std::size_t>(settings_.submap.max_frames);
          const auto anchor = snapshot_.frames[m.index].odom_pose;
          const auto relative = (anchor * settings_.body_from_sensor).inverse() *
                                (input.odom_from_body * settings_.body_from_sensor);
          const bool forward = settings_.target_window == "auto" && relative.linear()(0, 0) < 0;
          const auto first = forward ? m.index : (m.index + 1 > max ? m.index + 1 - max : 0);
          const auto last = forward ? m.index + std::min(max, index - m.index) - 1 : m.index;
          double travel = 0;
          // 收集窗口内的数据
          for (std::size_t j = first; j <= last; ++j)
          {
            const auto &f = snapshot_.frames[j];
            if (forward && j > first) {
              travel += (f.odom_pose.translation() - snapshot_.frames[j-1].odom_pose.translation()).norm();
              if (travel > settings_.submap.max_travel ||
                  (f.stamp_ns - snapshot_.frames[first].stamp_ns)*1e-9 > settings_.submap.max_duration)
                break;
            }
            target.append(
                {j, (f.stamp_ns - origin) * 1e-9, f.odom_pose, f.cloud});
          }
          if (source.sharesFrames(target))
            continue;
          task.candidates.push_back({m.index, std::move(target), m.yaw, anchor, forward});
          log(LogLevel::Info,
              "%s %zu -> %zu matched: %s=%.4f yaw=%.1f deg "
              "time_gap=%.3f s map_distance=%.2f m",
              use_solid ? "SOLiD" : "SC", m.index, index,
              use_solid ? "solid_distance" : "sc_distance", m.score,
              m.yaw * 180 / std::acos(-1.0),
              (input.stamp_ns - snapshot_.frames[m.index].stamp_ns) * 1e-9,
              (query_in_map - snapshot_.frames[m.index].map_pose.translation()).norm());
        }
      }
      const double search_ms = milliseconds(search_begin);
      double session_write_ms = 0;
      if (recorder_)
      {
        const auto write_begin = Clock::now();
        try
        {
          recorder_->add(index, *finite);
        }
        catch (...)
        {
          faulted_ = true;
          throw;
        }
        session_write_ms = milliseconds(write_begin);
      }
      double odometry_update_ms;
      {
        // Serialize graph mutations + external notifications, but release
        // graph_mutex_ before user code runs. snapshot() is therefore safe inside
        // on_update.
        std::lock_guard<std::mutex> event_lock(event_mutex_);
        Snapshot update;
        {
          std::lock_guard<std::mutex> lock(graph_mutex_);
          Frame frame;
          frame.input_id = input.id;
          frame.stamp_ns = input.stamp_ns;
          frame.odom_pose = input.odom_from_body;
          frame.cloud = cloud;
          snapshot_.frames.push_back(std::move(frame));
          try
          {
            const auto update_begin = Clock::now();
            addGraphNode(index, input.odom_pose_covariance);
            odometry_update_ms = milliseconds(update_begin);
          }
          catch (...)
          {
            faulted_ = true;
            throw;
          }
          ++snapshot_.revision;
          update = snapshot_;
        }
        notify(update, false);
      }
      // 配准任务入队
      descriptors_.push_back(std::move(descriptor));
      source_ = std::move(source);
      first_stamp_ = origin;
      last_stamp_ = input.stamp_ns;
      last_id_ = input.id;
      if (!task.candidates.empty())
        enqueue(std::move(task));
      const double ingest_ms = milliseconds(begin);
      record("cloud_filter", index, input.stamp_ns, filter_ms);
      if (settings_.enable_loop_closing)
        record("descriptor_extract", index, input.stamp_ns, descriptor_ms);
      if (searched)
        record("candidate_search", index, input.stamp_ns, search_ms);
      if (recorder_)
        record("session_write", index, input.stamp_ns, session_write_ms);
      record("odometry_update", index, input.stamp_ns, odometry_update_ms);
      record("ingest_total", index, input.stamp_ns, ingest_ms);
      std::size_t pending, dropped;
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        pending = tasks_.size();
        dropped = dropped_;
      }
      if (index == 0 ||
          Clock::now() - last_ingest_log_ > std::chrono::seconds(5))
      {
        last_ingest_log_ = Clock::now();
        log(LogLevel::Info,
            "Backend timing input=%llu frames=%zu filter=%.1f ms descriptor=%.1f "
            "ms search=%.1f ms ingest=%.1f ms registration_pending=%zu "
            "dropped_tasks=%zu",
            static_cast<unsigned long long>(input.id), index + 1, filter_ms,
            descriptor_ms, search_ms, ingest_ms, pending, dropped);
      }
      return {true, index, {}};
    }
    void addGraphNode(std::size_t i, const std::optional<PoseCovariance>& raw_covariance)
    {
      const auto& frame = snapshot_.frames[i];
      const auto& previous = snapshot_.frames[i ? i - 1 : 0];
      graph_.addNode(i, frame.odom_pose, previous.odom_pose, previous.map_pose, raw_covariance);
      snapshot_.frames[i].map_pose = graph_.pose(i);
      // 计算回环地图位姿和 odom 位姿的差值
      snapshot_.map_from_odom =
          snapshot_.frames[i].map_pose * snapshot_.frames[i].odom_pose.inverse();
    }
    struct Candidate
    {
      std::size_t historical;
      SubmapWindow target;
      double yaw;
      Eigen::Isometry3d anchor_odom;
      bool forward;
    };
    struct Task
    {
      std::size_t index = 0;
      std::int64_t stamp_ns = 0;
      Cloud::ConstPtr cloud;
      SubmapWindow source;
      std::vector<Candidate> candidates;
      Clock::time_point enqueued;
    };

    // 回环初步校验 + GICP 观测计算
    std::optional<RegistrationResult> verify(const Task &task, const Candidate &c,
                                             const Cloud::ConstPtr &source,
                                             const Cloud::ConstPtr &current)
    {
      const auto &s = settings_.registration;
      const auto target_begin = Clock::now();
      const auto target = c.target.cloudAt(c.anchor_odom, s.voxel, s.max_target);
      record("target_submap", task.index, task.stamp_ns, milliseconds(target_begin), c.historical);

      // 计算源点云和目标点云相对位姿
      const Eigen::Matrix4d odom =
          (c.anchor_odom.inverse() *
           task.source.entries().back().odom_pose)
              .matrix();
      LoopRegistrationCallbacks callbacks;
      if (timing_)
        callbacks.fine_timing = [&](double duration) {
          record("fine_registration", task.index, task.stamp_ns, duration, c.historical);
        };
      callbacks.fine = [&](std::string_view initial, const Eigen::Matrix4d &seed,
                           const RegistrationResult &result) {
        const detail::RegistrationLogContext diagnostic{
            c.historical, task.index, initial, seed,
            source->size(), target->size(), current->size()};
        log(LogLevel::Info, "%s", detail::formatRegistrationLog(diagnostic, result, s).c_str());
      };
      callbacks.coarse = [&](std::string_view, const RegistrationResult &coarse) {
        record("coarse_registration", task.index, task.stamp_ns, coarse.coarse_ms, c.historical);
        log(LogLevel::Info,
            "%s %zu -> %zu %s: Pairs=%zu CoarseInliers=%zu CoarseRMSE=%.4fm(<=%.4f) CoarseMs=%.1f Stage=%s TargetWindow=%s TargetFrames=%zu",
            "KISS-Matcher",
            c.historical, task.index, coarse.accepted ? "CoarsePass" : "Rejected",
            coarse.pairs, coarse.coarse_inliers, coarse.coarse_rmse, s.coarse_max_rmse,
            coarse.coarse_ms, coarse.reason.c_str(), c.forward ? "Forward" : "Past", c.target.entries().size());
      };
      const auto result = registerLoopCandidate(source, target, current, s, odom, c.yaw,
          settings_.descriptor == "solid", settings_.body_from_sensor, callbacks);
      // 没有接受该回环直接返回 nullopt
      if (!result.accepted)
        return std::nullopt;

      // 接受了，返回结果
      return result;
    }
    bool commit(std::size_t i, std::size_t h,
                const RegistrationResult &observation)
    {
      std::lock_guard<std::mutex> event_lock(event_mutex_);
      Snapshot update;
      bool selected = false;
      std::int64_t stamp_ns;
      std::size_t loop_count;
      double graph_ms, pose_update_ms;
      {
        std::lock_guard<std::mutex> lock(graph_mutex_);
        if (faulted_ || i >= snapshot_.frames.size() || h + 1 >= i ||
            !eligible(snapshot_.frames[i].stamp_ns, snapshot_.frames[i].map_pose.translation(),
                      h) ||
            (last_loop_ && (i <= *last_loop_ ||
                            i - *last_loop_ < static_cast<std::size_t>(
                                                  settings_.loop_min_interval))))
          return false;
        try
        {
          // 添加回环边
          const auto graph_begin = Clock::now();
          graph_.addLoop(h, i, observation.transform);
          graph_ms = milliseconds(graph_begin);
          loop_count = ++submitted_loops_;
          if (recorder_)
            loop_measurements_.emplace(std::pair{h, i}, Eigen::Isometry3d(observation.transform));
          const auto pose_begin = Clock::now();
          const auto estimate = graph_.estimate();
          for (std::size_t j = 0; j < snapshot_.frames.size(); ++j)
            snapshot_.frames[j].map_pose =
                Eigen::Isometry3d(estimate.at<gtsam::Pose3>(j).matrix());
          pose_update_ms = milliseconds(pose_begin);
        }
        catch (...)
        {
          faulted_ = true;
          throw;
        }
        const auto active = graph_.activeLoops();
        stamp_ns = snapshot_.frames[i].stamp_ns;
        snapshot_.loops = active;
        selected = std::find(active.begin(), active.end(), std::pair{h, i}) != active.end();
        if (selected) last_loop_ = i;
        const auto &latest = snapshot_.frames.back();
        snapshot_.map_from_odom = latest.map_pose * latest.odom_pose.inverse();
        ++snapshot_.revision;
        update = snapshot_;
      }
      record("pgo", i, stamp_ns, graph_ms, h, loop_count, update.loops.size());
      record("pose_update", i, stamp_ns, pose_update_ms, h);
      // This is a graph event even when PCM rejects the new hypothesis.
      // false denotes ingestion and would republish a duplicate KeyFrame.
      notify(update, true);
      log(LogLevel::Info,
          "Loop %zu -> %zu %s: Solver=%s MSE=%.4f %sOverlap=%.3f%s GraphMs=%.1f "
          "ActiveLoops=%zu Latest=%zu Stage=%s",
          h, i, selected ? "\033[1;32mAccept\033[0m" : "\033[1;31mRejected\033[0m",
          settings_.graph_solver.c_str(), observation.mse,
          selected ? "\033[1;32m" : "", observation.overlap, selected ? "\033[0m" : "",
          graph_ms, update.loops.size(), update.frames.size() - 1,
          selected ? "GraphSelected" : "\033[1;31mPCMNotSelected\033[0m");
      return selected;
    }
    // 任务入队
    void enqueue(Task task)
    {
      task.enqueued = Clock::now();
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (tasks_.size() >= settings_.registration_queue_capacity)
        {
          tasks_.pop_front();
          ++dropped_;
          log(LogLevel::Info,
              "Registration queue full: capacity=%zu dropped_tasks=%zu "
              "(keyframes retained)",
              settings_.registration_queue_capacity, dropped_);
        }
        tasks_.push_back(std::move(task));
      }
      // 唤醒 worker 线程
      queue_cv_.notify_one();
    }
    void worker()
    {
      while (true)
      {
        Task task;
        {
          std::unique_lock<std::mutex> lock(queue_mutex_);
          queue_cv_.wait(lock, [this]
                         { return stopping_ || !tasks_.empty(); });
          if (stopping_)
            return;
          task = std::move(tasks_.front());
          tasks_.pop_front();
          busy_ = true;
        }
        const auto begin = Clock::now();
        const double queue_wait_ms = std::chrono::duration<double, std::milli>(begin - task.enqueued).count();
        record("queue_wait", task.index, task.stamp_ns, queue_wait_ms);
        try
        {
          Cloud::ConstPtr source, current;
          for (const auto &c : task.candidates)
          {
            if (faulted_)
              break;
            {
              std::lock_guard<std::mutex> lock(graph_mutex_);
              const auto &query = snapshot_.frames[task.index];
              if (!eligible(query.stamp_ns, query.map_pose.translation(), c.historical))
                continue;
              if (last_loop_ &&
                  (task.index <= *last_loop_ ||
                   task.index - *last_loop_ <
                       static_cast<std::size_t>(settings_.loop_min_interval)))
                break;
            }
            // Build query clouds once, after a candidate passes the latest graph checks.
            if (!source)
            {
              const auto source_begin = Clock::now();
              const auto &s = settings_.registration;
              source = task.source.cloud(s.voxel, s.max_source);
              current = downsample(task.cloud, s.voxel, s.max_source);
              record("source_submap", task.index, task.stamp_ns, milliseconds(source_begin));
            }
            const auto result = verify(task, c, source, current);
            if (result)
            {
              // 提交回环
              if (commit(task.index, c.historical, *result)) break;
            }
            if (milliseconds(begin) > settings_.registration_budget_ms)
              break;
          }
        }
        catch (const std::exception &e)
        {
          log(LogLevel::Error, "Registration task %zu failed: %s", task.index,
              e.what());
        }
        const double work_ms = milliseconds(begin);
        record("registration_task_total", task.index, task.stamp_ns, work_ms);
        log(LogLevel::Info,
            "Registration timing frame=%zu queue_wait=%.1f ms work=%.1f ms",
            task.index, queue_wait_ms, work_ms);
        {
          std::lock_guard<std::mutex> lock(queue_mutex_);
          busy_ = false;
        }
        idle_cv_.notify_all();
      }
    }

  private:
    Settings settings_;
    Callbacks callbacks_;
    std::mutex input_mutex_, event_mutex_;
    mutable std::mutex graph_mutex_;
    Snapshot snapshot_;
    LoopMeasurements loop_measurements_;
    std::unique_ptr<SessionRecorder> recorder_;
    std::unique_ptr<StageTiming> timing_;
    std::size_t submitted_loops_ = 0;
    solid::Extractor extractor_;
    SubmapWindow source_;
    struct Descriptor
    {
      Eigen::MatrixXd context, key;
    };
    std::vector<Descriptor> descriptors_;
    std::optional<std::uint64_t> last_id_;
    std::optional<std::int64_t> first_stamp_, last_stamp_;
    std::optional<std::size_t> last_loop_;
    Clock::time_point last_ingest_log_{};
    GraphOptimizer graph_;
    std::mutex queue_mutex_;
    std::condition_variable queue_cv_, idle_cv_;
    std::deque<Task> tasks_;
    bool busy_ = false;
    std::size_t dropped_ = 0;
    std::atomic<bool> stopping_{false}, faulted_{false};
    std::thread worker_;
  };

  Backend::Backend(Settings settings, Callbacks callbacks)
      : impl_(std::make_unique<Impl>(std::move(settings), std::move(callbacks)))
  {
  }
  Backend::~Backend() = default;
  IngestResult Backend::ingest(const Keyframe &keyframe)
  {
    return impl_->ingest(keyframe);
  }
  Snapshot Backend::snapshot() const { return impl_->snapshot(); }
  void Backend::wait() { impl_->wait(); }
  void Backend::finishSession() { finishSession(.2); }
  void Backend::finishSession(double map_voxel_size) { impl_->finishSession(map_voxel_size); }
  std::size_t Backend::saveMap(const std::string &path, double voxel_size)
  {
    wait();
    const auto state = snapshot();
    std::vector<OptimizedMapFrame> frames;
    frames.reserve(state.frames.size());
    for (const auto &f : state.frames)
      frames.push_back({f.map_pose, f.cloud});
    const auto begin = Clock::now();
    const auto points = writeOptimizedMap(frames, path, voxel_size);
    if (!state.frames.empty())
      impl_->record("map_export", state.frames.size() - 1, state.frames.back().stamp_ns,
                    milliseconds(begin));
    return points;
  }
} // namespace rpgo
