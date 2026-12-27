# KISS-Matcher C++ coarse registration

Retained: FasterPFH, ROBIN matching, GNC rigid registration, the C++ command-line tool,
and the ROS 2 registration visualizer with its Python launch file.
The command-line source is shared by standalone CMake and ROS 2 builds.
SLAM, inter-frame alignment, Python bindings, benchmarks and dataset downloads were removed.

## Dependencies

Use installed Eigen3, TBB, OpenMP, ROBIN (with PMC), FLANN and LZ4.
The command-line viewer and ROS visualizer also require PCL.
The nanoflann and tsl headers under `core/kiss_matcher` are required by feature extraction.
No third-party source trees are downloaded during configuration.

## Build

From this repository: `cmake -S cpp -B build -DCMAKE_BUILD_TYPE=Release`,
then `cmake --build build -j4`.
For the library alone use `-S cpp/kiss_matcher` instead.

ROS 2 Humble, from `/home/ros/rosws/corase_register`:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select kiss_matcher_ros teaserpp --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 run kiss_matcher_ros run_kiss_matcher example-data/scanscale/kitti_000540.bin example-data/scanscale/kitti_001319.bin 0.3
ros2 launch kiss_matcher_ros visualizer_launch.py base_dir:=/home/ros/rosws/corase_register/example-data
```

The CLI accepts source, target, resolution, then optional yaw and roll augmentation angles in degrees.
It supports PCD, PLY and KITTI float32 XYZI BIN files, prints the source-to-target matrix,
and saves `<source_stem>_warped.pcd` before opening its PCL viewer.
ROS visualization defaults to KAIST05 Aeva-to-Ouster; edit `ros/config/params.yaml` and rebuild to change the pair.
