// Deterministic numerical replay: input records are exported by export_lio_input.py.
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include "lio/LioFrontend.h"
#include "lio/MeasurementSynchronizer.h"
#include "ros/ROSWrapper.h"
using namespace weg_lio;
using namespace BASIC;
template<class T> void read(std::ifstream& file, T& value) {
  if (!file.read(reinterpret_cast<char*>(&value), sizeof(T))) throw std::runtime_error("Truncated input record");
}
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto args = rclcpp::remove_ros_arguments(argc, argv);
    if (args.size() != 3) throw std::runtime_error("Usage: weg_lio_offline_node INPUT OUTPUT --ros-args --params-file CONFIG");
    auto adapter = std::make_shared<ROSWrapper>(rclcpp::NodeOptions{}, "weg_lio_offline_node");
    LioFrontend frontend(adapter->config());
    MeasurementSynchronizer sync;
    std::ifstream file(args[1], std::ios::binary);
    std::ofstream output(args[2]);
    if (!file || !output) throw std::runtime_error("Cannot open input/output");
    output << std::fixed << std::setprecision(9);
    std::size_t scans=0, imus=0, processed=0, tracked=0;
    char type;
    while (file.get(type)) {
      if (type == 'I') {
        double values[7];
        for (auto& v : values) read(file,v);
        IMUData imu;
        imu.secs=values[0]; imu.acc=V3(values[1],values[2],values[3]); imu.gyr=V3(values[4],values[5],values[6]);
        if (sync.pushImu(imu) != MeasurementSynchronizer::InputStatus::Accepted)
          throw std::runtime_error("Invalid or out-of-order IMU");
        ++imus;
      } else if (type == 'L') {
        LidarData scan; std::uint32_t size;
        read(file,scan.start_time); read(file,scan.end_time); read(file,size);
        scan.pc.reset(new pcl::PointCloud<PointXTZIT>);
        scan.pc->reserve(size);
        for (std::uint32_t i=0;i<size;++i) {
          float p[4]; double offset;
          for(auto& v:p)read(file,v);
          read(file,offset);
          scan.pc->emplace_back(p[0],p[1],p[2],p[3],offset);
        }
        if (!sync.pushLidar(std::move(scan))) throw std::runtime_error("Invalid scan");
        ++scans;
      } else throw std::runtime_error("Unknown input record");
      MeasureGroup measurements;
      while(sync.tryPop(measurements)) {
        ++processed;
        const auto start = std::chrono::steady_clock::now();
        if (!frontend.processFrame(std::move(measurements), false)) continue;
        const double frame_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start).count();
        ++tracked;
        const auto state=frontend.filter().GetNavState();
        const auto q=state.R.coeffs();
        output << state.timestamp << ' ' << state.p.x() << ' ' << state.p.y() << ' ' << state.p.z()
               << ' ' << q[0] << ' ' << q[1] << ' ' << q[2] << ' ' << q[3] << '\n';
        const auto& work=frontend.observations().workspace();
        std::cout << "FRAME " << state.timestamp << ' ' << work.plane_count << ' ' << 0
                  << ' ' << work.selected_points << ' ' << work.gain_batches << ' ' << work.plateau
                  << ' ' << work.last_gain << ' ' << work.target_met << ' ' << frame_ms << '\n';
      }
    }
    if (!output) throw std::runtime_error("Trajectory write failed");
    std::cout << "SUMMARY scans="<<scans<<" imu="<<imus<<" processed="<<processed<<" tracked="<<tracked<<'\n';
    if (scans != processed) throw std::runtime_error("Incomplete scan coverage");
    rclcpp::shutdown();
  } catch(const std::exception& error) {
    std::cerr << error.what() << '\n'; rclcpp::shutdown(); return 1;
  }
}
