#include <filesystem>
#include <fstream>
#include <iostream>
#include <pcl/io/pcd_io.h>
#include <rpgo/core/Backend.hpp>
#include <sstream>

// Any LIO can export: id stamp_ns tx ty tz qx qy qz qw body_cloud.pcd
int main(int argc, char **argv) {
  if (argc != 3) {
    std::cerr << "Usage: rpgo_external_lio keyframes.txt optimized.pcd\n";
    return 2;
  }
  try {
    std::ifstream input(argv[1]);
    if (!input)
      throw std::runtime_error("Cannot read keyframe manifest");
    rpgo::Backend backend;
    std::string line;
    while (std::getline(input, line)) {
      if (line.empty() || line[0] == '#')
        continue;
      rpgo::Keyframe frame;
      std::string filename;
      double x, y, z, qx, qy, qz, qw;
      std::istringstream row(line);
      if (!(row >> frame.id >> frame.stamp_ns >> x >> y >> z >> qx >> qy >>
            qz >> qw >> filename))
        throw std::runtime_error("Invalid keyframe row");
      const Eigen::Quaterniond q(qw, qx, qy, qz);
      if (!q.coeffs().allFinite() || q.norm() < 1e-6)
        throw std::runtime_error("Invalid quaternion");
      frame.odom_from_body.translation() = Eigen::Vector3d(x, y, z);
      frame.odom_from_body.linear() = q.normalized().toRotationMatrix();
      rpgo::Cloud::Ptr cloud(new rpgo::Cloud);
      auto path = std::filesystem::path(filename);
      if (path.is_relative())
        path = std::filesystem::path(argv[1]).parent_path() / path;
      if (pcl::io::loadPCDFile(path.string(), *cloud) < 0)
        throw std::runtime_error("Cannot load cloud: " + path.string());
      frame.cloud = cloud;
      const auto accepted = backend.ingest(frame);
      if (!accepted.accepted)
        throw std::runtime_error(accepted.reason);
    }
    std::cout << "Saved " << backend.saveMap(argv[2]) << " points\n";
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
