#include "rpgo/core/Backend.hpp"
#include "rpgo/core/CoarseRegistration.hpp"
#include "rpgo/core/LoopRegistration.hpp"
#include <pcl/common/transforms.h>
#include <iostream>
#include <random>
#include <stdexcept>
#include <atomic>
#include <vector>

using namespace rpgo;
void check(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}
Cloud::Ptr scene() {
  Cloud::Ptr cloud(new Cloud);
  std::mt19937 random(47);
  std::uniform_real_distribution<float> unit(0, 1);
  for (int box=0; box<5; ++box)
    for (int face=0; face<6; ++face)
      for (int k=0; k<500; ++k) {
        Eigen::Vector3f low(box*2.3f-5, box%2*3.1f-3, 0);
        Eigen::Vector3f extent(1.5f+box*.2f, 2.1f, 1.0f+box*.4f);
        auto p=(low+extent.cwiseProduct(Eigen::Vector3f(unit(random), unit(random), unit(random)))).eval();
        p[face/2]=low[face/2]+(face%2)*extent[face/2];
        pcl::PointXYZI point; point.getVector3fMap()=p; point.intensity=box+1;
        cloud->push_back(point);
      }
  return downsample(cloud, .25);
}

void testKissMatcher() {
  RegistrationSettings registration;
  registration.coarse_registration_method = "kiss_matcher";
  if (!kissMatcherAvailable()) {
    bool rejected = false;
    try { validateRegistrationSettings(registration); }
    catch (const std::invalid_argument &) { rejected = true; }
    check(rejected, "Build without KISS-Matcher accepted its configuration");
    return;
  }

  registration.kiss_matcher_voxel = .25;
  registration.coarse_min_ratio = .1;
  registration.voxel = .1;
  registration.max_mse = .2;
  registration.max_rotation_deg = 180;
  registration.num_threads = 2;
  validateRegistrationSettings(registration);
  const auto target = scene();
  Cloud::Ptr source(new Cloud);
  Eigen::Isometry3d truth = Eigen::Isometry3d::Identity();
  truth.linear() = Eigen::AngleAxisd(.35, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  truth.translation() << .7, -.4, .1;
  pcl::transformPointCloud(*target, *source, truth.inverse().matrix().cast<float>().eval());
  const auto matcher = makeCoarseRegistration(registration);
  const auto coarse = matcher->align(source, target, registration);
  check(coarse.accepted, ("KISS-Matcher could not register the fixture: " + coarse.reason).c_str());
  check((coarse.transform - truth.matrix()).norm() < .3, "KISS-Matcher returned the wrong transform direction");
  check(matcher->align(nullptr, target, registration).reason == "few_points",
        "Sparse KISS-Matcher candidate reused a previous result");

  Eigen::Matrix4d drifting = truth.matrix();
  drifting(0, 3) += 12;
  check(!registerSubmaps(source, target, source, registration, drifting).accepted,
        "Large-drift fixture unexpectedly passed direct GICP");
  check(registerSubmaps(source, target, source, registration, truth.matrix()).accepted,
        "Known good initial pose did not pass direct GICP");
  std::vector<std::string> stages;
  LoopRegistrationCallbacks registration_callbacks;
  registration_callbacks.coarse = [&](std::string_view method, const RegistrationResult &) {
    stages.emplace_back(std::string(method) + " coarse");
  };
  registration_callbacks.fine = [&](std::string_view initial, const Eigen::Matrix4d &,
                       const RegistrationResult &) {
    stages.emplace_back(std::string(initial) + " fine");
  };
  const auto fine = registerLoopCandidate(source, target, source, registration, truth.matrix(), .35,
                                          false, Eigen::Isometry3d::Identity(), registration_callbacks);
  check(fine.accepted && (fine.transform - truth.matrix()).norm() < .05,
        "KISS-Matcher did not initialize shared GICP refinement");
  check(stages == std::vector<std::string>{"kiss_matcher coarse", "kiss_matcher fine"},
        "KISS-Matcher must start with coarse registration and refine exactly once");

  auto strict = registration;
  strict.kiss_matcher_max_correspondences = 10000;
  strict.coarse_min_inliers = 10000;
  stages.clear();
  const auto rejected = registerLoopCandidate(source, target, source, strict, truth.matrix(), .35,
                                              false, Eigen::Isometry3d::Identity(), registration_callbacks);
  check(!rejected.accepted && rejected.reason == "few_kiss_matcher_pairs" &&
            stages == std::vector<std::string>{"kiss_matcher coarse"} && rejected.fine_ms == 0,
        "Rejected KISS-Matcher result must skip GICP and retain the rejection reason");
  // Exercise the actual async backend and graph commit path.
  Settings settings;settings.registration=registration;settings.submap.max_frames=1;
  settings.graph_solver="isam2";settings.candidate_radius_m=25;
  settings.loop_min_time_separation_s=0;settings.loop_min_interval=0;
  settings.sc_distance_threshold=2;settings.registration_budget_ms=5000;
  settings.cloud_voxel_size=.1;
  std::atomic<bool> logged_coarse=false, logged_initial=false;
  Callbacks callbacks;callbacks.log=[&](LogLevel,const std::string &line){
    if(line.find("KISS-Matcher 0 -> 2 CoarsePass")!=line.npos)logged_coarse=true;
    if(line.find("Initial=KISS-Matcher")!=line.npos)logged_initial=true;
    std::cout<<line<<'\n';
  };
  Backend backend(settings,callbacks);
  Keyframe keyframe;keyframe.cloud=target;keyframe.stamp_ns=1000000000;
  check(backend.ingest(keyframe).accepted,"Historical frame rejected");backend.wait();
  keyframe.id=1;keyframe.stamp_ns+=1000000000;keyframe.odom_from_body.translation().x()=1000;
  check(backend.ingest(keyframe).accepted,"Spacer frame rejected");backend.wait();
  keyframe.id=2;keyframe.stamp_ns+=1000000000;keyframe.cloud=source;keyframe.odom_from_body=Eigen::Isometry3d(drifting);
  check(backend.ingest(keyframe).accepted,"Query frame rejected");backend.wait();
  check(logged_coarse && logged_initial && !backend.snapshot().loops.empty(),
        "KISS-Matcher -> GICP did not reach graph commit");
  settings.target_window="auto";settings.submap.max_frames=2;
  settings.sc_distance_threshold=.3;
  settings.loop_translation_sigma=.01;
  settings.odom_translation_sigma=100;
  std::atomic<bool> forward_anchor=false;
  callbacks.log=[&](LogLevel,const std::string &line){
    if(line.find("KISS-Matcher 0 -> 3 CoarsePass")!=line.npos &&
       line.find("TargetWindow=Forward TargetFrames=2")!=line.npos)forward_anchor=true;
    std::cout<<line<<'\n';
  };
  Backend reverse(settings,callbacks);
  keyframe={};keyframe.cloud=target;keyframe.stamp_ns=1000000000;
  check(reverse.ingest(keyframe).accepted,"Reverse history anchor rejected");reverse.wait();
  // An additional historical scan with a distinct descriptor, and a different
  // odometry pose. It must not become the graph's historical loop endpoint.
  Cloud::Ptr lower(new Cloud);
  for(int k=0;k<50;++k){pcl::PointXYZI v;v.x=k*.3f;v.y=k%3;v.z=-100;lower->push_back(v);}
  keyframe.id=1;keyframe.stamp_ns+=1000000000;keyframe.cloud=lower;
  keyframe.odom_from_body.translation().x()=1;
  check(reverse.ingest(keyframe).accepted,"Reverse history member rejected");reverse.wait();
  keyframe.id=2;keyframe.stamp_ns+=1000000000;keyframe.cloud=target;
  keyframe.odom_from_body.translation().x()=1000;
  check(reverse.ingest(keyframe).accepted,"Reverse spacer rejected");reverse.wait();
  Eigen::Isometry3d opposite=Eigen::Isometry3d::Identity();
  opposite.linear()=Eigen::AngleAxisd(std::acos(-1.),Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Cloud::Ptr reverse_cloud(new Cloud);
  pcl::transformPointCloud(*target,*reverse_cloud,opposite.inverse().matrix().cast<float>().eval());
  keyframe.id=3;keyframe.stamp_ns+=1000000000;keyframe.cloud=reverse_cloud;
  keyframe.odom_from_body=opposite;keyframe.odom_from_body.translation().x()=12;
  check(reverse.ingest(keyframe).accepted,"Reverse query rejected");reverse.wait();
  const auto reverse_state=reverse.snapshot();
  check(forward_anchor && !reverse_state.loops.empty(),"Reverse loop did not select forward history");
  check(reverse_state.frames.back().map_pose.translation().norm()<.2,
        "Forward history changed the loop measurement anchor");
  std::cout << "PASS KISS-Matcher, shared GICP, and asynchronous loop insertion\n";
}

int main() {
  try {
    testKissMatcher();
    RegistrationSettings s;
    check(s.coarse_registration_method == "none", "Runtime default must use direct registration");
    // A forward historical window is expressed in the candidate's frame,
    // including nonzero extrinsic/odometry rotation, not its last member's.
    auto a=Eigen::Isometry3d::Identity(), b=a;
    a.linear()=Eigen::AngleAxisd(.7,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    a.translation()<<10,20,1; b=a; b.translation()+=Eigen::Vector3d(1,2,0);
    Cloud::Ptr point(new Cloud); pcl::PointXYZI p;p.x=1;p.y=2;p.z=3;point->push_back(p);
    SubmapWindow window({4,6,6}); window.append({0,0,a,point}); window.append({1,1,b,point});
    const auto in_candidate=window.cloudAt(a,0,0);
    check(((*in_candidate)[0].getVector3fMap()-p.getVector3fMap()).norm()<1e-5,
          "Historical anchor changed to last member");
    check(((*in_candidate)[1].getVector3fMap().cast<double>()-(a.inverse()*b*p.getVector3fMap().cast<double>())).norm()<1e-5,
          "Forward window transform direction incorrect");
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
