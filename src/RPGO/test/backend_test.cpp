#include "rpgo/core/Backend.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <pcl/io/pcd_io.h>
#include <random>
#include <sstream>
#include <stdexcept>
#include <unistd.h>

void check(bool condition, const std::string &message) {
  if (!condition)
    throw std::runtime_error(message);
}
rpgo::Cloud::Ptr scene() {
  rpgo::Cloud::Ptr cloud(new rpgo::Cloud);
  std::mt19937 generator(47);
  std::uniform_real_distribution<float> random(0, 1);
  const std::vector<std::pair<Eigen::Vector3f, Eigen::Vector3f>> boxes = {
      {{-15, -12, 0}, {15, 12, 5}},
      {{-8, -5, 0}, {-5, -2, 3}},
      {{1, -7, 0}, {4, -3, 2}},
      {{7, 3, 0}, {10, 6, 4}},
      {{-4, 5, 0}, {-1, 8, 2.5}}};
  for (const auto &[lo, hi] : boxes)
    for (int axis = 0; axis < 3; ++axis)
      for (int side = 0; side < 2; ++side)
        for (int n = 0; n < 700; ++n) {
          Eigen::Vector3f p;
          for (int k = 0; k < 3; ++k)
            p[k] = lo[k] + random(generator) * (hi[k] - lo[k]);
          p[axis] = side ? hi[axis] : lo[axis];
          pcl::PointXYZI point;
          point.x = p.x();
          point.y = p.y();
          point.z = p.z();
          point.intensity = 7;
          cloud->push_back(point);
        }
  return cloud;
}
void registration(const rpgo::Cloud::Ptr &target, const std::string &algorithm,
                  const std::string &device) {
  rpgo::RegistrationSettings settings;
  settings.algorithm = algorithm;
  settings.device = device;
  settings.voxel = 0.3;
  settings.num_threads = 2;
  settings.min_information_ratio = 1e-6;
  settings.max_iterations = 80;
  Eigen::Isometry3d truth = Eigen::Isometry3d::Identity();
  truth.linear() =
      Eigen::AngleAxisd(0.12, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  truth.translation() = Eigen::Vector3d(0.7, -0.3, 0.1);
  rpgo::Cloud::Ptr source(new rpgo::Cloud);
  for (auto p : *target) {
    const Eigen::Vector3d local =
        truth.inverse() * p.getVector3fMap().cast<double>();
    p.x = local.x();
    p.y = local.y();
    p.z = local.z();
    source->push_back(p);
  }
  auto initial = truth;
  initial.translation().x() += 0.1;
  const auto result =
      rpgo::registerSubmaps(source, target, source, settings, initial.matrix());
  check(result.accepted,
        algorithm + "/" + device + " rejected: " + result.reason);
  check((result.transform.block<3, 1>(0, 3) - truth.translation()).norm() <
            0.12,
        "Registration translation/direction is wrong: " + algorithm);
  check(Eigen::AngleAxisd(truth.rotation().transpose() *
                          result.transform.block<3, 3>(0, 0))
                .angle() < 0.05,
        "Registration rotation is wrong: " + algorithm);
  std::cout << "PASS registration " << algorithm << "/" << device
            << " mse=" << result.mse << '\n';
}
int main() {
  try {
    const auto devices = rpgo::detectDevices();
    check(devices.cpu_threads > 0, "No CPU detected");
    check(rpgo::Settings{}.registration.device == "cpu",
          "Default device changed from CPU");
    auto cloud = scene();
    const auto target = rpgo::downsample(cloud, 0.3);
    registration(target, "gicp", "cpu");
    registration(target, "gicp_st", "cpu");
    registration(target, "vgicp", "cpu");
    for (const auto &[algorithm, device] :
         {std::pair{"vgicp", "cuda"}, std::pair{"ndt", "cpu"}}) {
      rpgo::RegistrationSettings unsupported;
      unsupported.algorithm = algorithm;
      unsupported.device = device;
      bool rejected = false;
      try {
        rpgo::validateRegistrationSettings(unsupported);
      } catch (const std::exception &) {
        rejected = true;
      }
      check(rejected, "Unsupported registration algorithm or device was accepted");
    }
    rpgo::Settings settings;
    settings.loop_min_time_separation_s = 0;
    settings.loop_min_interval = 1;
    settings.submap.max_frames = 2;
    settings.loop_translation_sigma = 0.02;
    settings.loop_rotation_sigma = 0.01;
    settings.registration.num_threads = 2;
    const auto timing_path = std::filesystem::temp_directory_path() /
                             ("rpgo-timing-" + std::to_string(getpid()));
    settings.timing_dir = timing_path.string();
    std::uint64_t last_revision = 0;
    std::size_t updates = 0;
    rpgo::Backend *pointer = nullptr;
    std::atomic<bool> callback_error{false};
    rpgo::Callbacks callbacks;
    callbacks.log = [&](rpgo::LogLevel level, const std::string &message) {
      if (level == rpgo::LogLevel::Error)
        callback_error = true;
      std::cout << message << std::endl;
    };
    callbacks.on_update = [&](const rpgo::Snapshot &snapshot, bool) {
      check(snapshot.revision > last_revision, "Update revisions regressed");
      last_revision = snapshot.revision;
      ++updates;
      check(pointer->snapshot().revision == snapshot.revision,
            "snapshot() cannot be called from update callback");
    };
    auto owned_backend = std::make_unique<rpgo::Backend>(settings, callbacks);
    auto &backend = *owned_backend;
    pointer = &backend;
    for (std::uint64_t i = 0; i < 5; ++i) {
      rpgo::Keyframe keyframe;
      keyframe.id = 100 + 10 * i;
      keyframe.stamp_ns = 1000000000000LL + i * 1000000000LL;
      keyframe.odom_from_body.translation().x() = 0.25 * i;
      keyframe.cloud = cloud;
      check(backend.ingest(keyframe).accepted,
            "Valid external-LIO keyframe rejected");
      backend.wait();
    }
    auto snapshot = backend.snapshot();
    check(snapshot.frames.size() == 5,
          "Lost graph nodes for noncontiguous external IDs");
    check(!snapshot.loops.empty(), "No Scan Context/GICP loop accepted");
    check(snapshot.frames.back().map_pose.translation().norm() < 0.5,
          "PGO did not reduce 1m drift");
    check((snapshot.frames[1].map_pose.translation() -
           snapshot.frames[1].odom_pose.translation())
                  .norm() > 0.02,
          "History was not optimized");
    check((snapshot.map_from_odom.matrix() -
           (snapshot.frames.back().map_pose *
            snapshot.frames.back().odom_pose.inverse())
               .matrix())
                  .norm() < 1e-9,
          "Correction uses an old frame");
    check(!callback_error, "Backend or callback reported an error");
    check(updates >= 6, "Missing keyframe or loop update");
    rpgo::Keyframe invalid;
    invalid.id = 140;
    invalid.stamp_ns = 1005000000000LL;
    invalid.cloud = cloud;
    check(!backend.ingest(invalid).accepted, "Duplicate ID accepted");
    invalid.id = 150;
    invalid.stamp_ns = 1;
    check(!backend.ingest(invalid).accepted, "Backwards sensor time accepted");
    invalid.stamp_ns = 1005000000000LL;
    invalid.odom_from_body.linear()(0, 0) = 2;
    check(!backend.ingest(invalid).accepted, "Nonrigid input accepted");
    check(backend.snapshot().frames.size() == 5,
          "Rejected inputs mutated graph");
    const auto path = std::filesystem::temp_directory_path() /
                      ("rpgo-map-" + std::to_string(getpid()) + ".pcd");
    const auto points = backend.saveMap(path.string(), 0);
    rpgo::Cloud saved;
    check(pcl::io::loadPCDFile(path.string(), saved) == 0 &&
              saved.size() == points,
          "Map PCD is invalid");
    std::size_t expected = 0;
    for (const auto &f : snapshot.frames)
      expected += f.cloud->size();
    check(points == expected, "Full map export lost retained frame points");
    std::filesystem::remove(path);
    owned_backend.reset();
    std::ifstream samples(timing_path / "timing.csv");
    std::string line;
    std::getline(samples, line);
    check(line == "sequence_id,timestamp_ns,duration_ms,stage,historical_id,loop_count,active_loop_count",
          "Timing CSV header is invalid");
    std::size_t filter_samples = 0, pgo_samples = 0;
    while (std::getline(samples, line)) {
      std::istringstream row(line);
      std::string sequence, stamp, duration, stage, historical, loop_count, active;
      std::getline(row, sequence, ',');
      std::getline(row, stamp, ',');
      std::getline(row, duration, ',');
      std::getline(row, stage, ',');
      const auto index = std::stoull(sequence);
      check(index < snapshot.frames.size() && std::stoll(stamp) == snapshot.frames[index].stamp_ns,
            "Timing record has the wrong Session index or sensor timestamp");
      check(std::stod(duration) >= 0, "A stage has a negative duration");
      if (stage == "cloud_filter")
        ++filter_samples;
      if (stage == "pgo") {
        ++pgo_samples;
        std::getline(row, historical, ',');
        std::getline(row, loop_count, ',');
        std::getline(row, active);
        check(std::stoull(historical) < index && std::stoull(loop_count) == pgo_samples &&
                  std::stoull(active) <= pgo_samples,
              "PGO timing is missing its loop counts or candidate ID");
      }
    }
    check(filter_samples == 5 && pgo_samples > 0, "Missing filter or PGO timings");
    std::ifstream summary(timing_path / "timing_summary.csv");
    auto pgo_prefix = "pgo," + std::to_string(pgo_samples) + ",";
    bool summarized_pgo = false;
    while (std::getline(summary, line))
      summarized_pgo |= line.starts_with(pgo_prefix);
    check(summarized_pgo, "Timing summary did not count all PGO samples");
    std::filesystem::remove_all(timing_path);

    // Force geometric rejection so a query tries more than one historical submap.
    auto retry_settings = settings;
    retry_settings.submap.max_frames = 1;
    retry_settings.registration.min_points = 1000000;
    retry_settings.registration_budget_ms = 5000;
    {
      rpgo::Backend retry(retry_settings);
      for (std::uint64_t i = 0; i < 6; ++i) {
        rpgo::Keyframe frame;
        frame.id = i;
        frame.stamp_ns = 1000000000000LL + i * 1000000000LL;
        frame.cloud = cloud;
        check(retry.ingest(frame).accepted, "Retry fixture rejected a keyframe");
        retry.wait();
      }
    }
    std::ifstream retries(timing_path / "timing.csv");
    int query_sources = 0, candidate_targets = 0;
    while (std::getline(retries, line)) {
      if (!line.starts_with("5,"))
        continue;
      query_sources += line.find(",source_submap,") != std::string::npos;
      candidate_targets += line.find(",target_submap,") != std::string::npos;
    }
    check(query_sources == 1 && candidate_targets == 2,
          "Online query should reuse one source submap across both candidates");
    std::filesystem::remove_all(timing_path);
    settings.timing_dir.clear();
    // A 1ns boundary test uses an epoch far from zero and single-frame submaps.
    settings.loop_min_time_separation_s = 30;
    settings.submap.max_frames = 1;
    settings.candidate_radius_m = 0.6;
    rpgo::Backend boundary(settings);
    rpgo::Keyframe f;
    f.cloud = cloud;
    f.stamp_ns = 1700000000000000000LL;
    check(boundary.ingest(f).accepted, "Boundary frame 0 rejected");
    ++f.id;
    f.stamp_ns += 30000000000LL;
    f.odom_from_body.translation().x() = 0.25;
    check(boundary.ingest(f).accepted, "Boundary frame 1 rejected");
    boundary.wait();
    check(boundary.snapshot().loops.empty(),
          "Exactly 30s incorrectly produced a loop");
    ++f.id;
    ++f.stamp_ns;
    f.odom_from_body.translation().x() = 0.5;
    check(boundary.ingest(f).accepted, "Boundary frame 2 rejected");
    boundary.wait();
    check(!boundary.snapshot().loops.empty(),
          "30s+1ns failed candidate eligibility");
    ++f.id;
    f.stamp_ns += 1000000000LL;
    f.odom_from_body.translation().x() = 0.9;
    const auto corrected = boundary.snapshot();
    const auto &history = corrected.frames.front();
    const Eigen::Vector3d query_in_map = corrected.map_from_odom * f.odom_from_body.translation();
    check((history.odom_pose.translation() - f.odom_from_body.translation()).norm() >
              settings.candidate_radius_m &&
              (history.map_pose.translation() - query_in_map).norm() < settings.candidate_radius_m,
          "Map-radius fixture must be inside the corrected radius only");
    check(boundary.ingest(f).accepted, "Corrected-radius query rejected");
    boundary.wait();
    const auto loops = boundary.snapshot().loops;
    check(std::find(loops.begin(), loops.end(), std::pair<std::size_t, std::size_t>{0, 3}) != loops.end(),
          "Online loop inside only the corrected radius did not reach graph commit");
    std::cout
        << "PASS standalone backend: external IDs, asynchronous callbacks, "
           "PGO, input validation, full map, 1ns time boundary, optimized radius\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
