# NarrowWide tracked-02 建图与数据保存

- 日期：2026-12-28
- 数据：`/home/ros/dataset/NarrowWide/tracked-02`
- 平台：Teledyne FLIR PackBot 510、Livox MID-70、VectorNav VN-100
- 传感器配置：[narrowwide_tracked.yaml](../src/Location/SuperLIO/config/common/narrowwide_tracked.yaml)
- 运行模式：自适应采样开启，DA-LIO 关闭，RPGO 关闭
- RViz 配置：[narrowwide_mapping.rviz](../src/Location/SuperLIO/rviz/narrowwide_mapping.rviz)

## 1. 输入与配置

tracked-02 的 ROS 2 bag 包含 `/livox/lidar`（`livox_ros_driver2/msg/CustomMsg`）
和 `/vectornav/IMU`。本次使用官方 NarrowWide / GenZ-LIO tracked-02 配置中的
LiDAR-IMU 外参：

```text
T_imu_lidar translation = [-0.017062, -0.003617, -0.019032] m
T_imu_lidar rotation    = identity
```

前端使用 Livox 点云、MID-70 量程 0.1–150 m、原始点率 `filter_rate=1`、
0.25 m 降采样、0.5 m OctVox 地图和自适应采样参数。地图保存使用完整去畸变点云
（`lio.map.if_filter=false`），因此自适应采样只影响前端估计，不影响保存的全局点云。

## 2. 运行结果

```text
回放时长：577.9 s
位姿数：5780
有效局部扫描数：5769
全局地图点数：49,451,312
全局地图文件：755 MiB
5 cm 体素地图点数：5,938,654
轨迹路径长度（LiDAR 系）：272.6 m
首末位置差（LiDAR 系）：约 0.21 m
```

实机建图数据在 `time` 模式下完成，前端 `StateProcess` 平均约 4.11 ms，
5750+ 帧均得到处理。地图保存正常结束，节点退出时打印了各阶段计时。

## 3. 保存内容

目录：`/home/ros/ros_ws/SuperLIO-SLAM/maps/narrowwide_tracked_02`

| 文件/目录 | 内容 |
| --- | --- |
| `map.pcd` | 完整全局点云（世界系，49.45M 点） |
| `map_voxel_0.05.pcd` | 5 cm 体素全局点云，约 5.94M 点，供 planner/TGS 使用 |
| `trajectory_imu.tum` | IMU/body 位姿，TUM 格式 `t x y z qx qy qz qw` |
| `trajectory_lidar.tum` | LiDAR/sensor 位姿，TUM 格式 |
| `local_scans_lidar/` | 每帧去畸变局部点云，LiDAR 系 |
| `local_scans_body/` | 每帧去畸变局部点云，IMU/body 系 |
| `scan_index.csv` | 扫描序号、时间戳、文件名和点数 |
| `metadata.yaml` | 坐标系、外参、时间范围、计数 |
| `PCD/run_*` | 建图时写出的点云分片（中间文件） |
| `groundtruth_check.json` | 与 `gt_tracked-02.txt` 的近似 ATE 检查 |

## 4. 精度检查

NarrowWide 官方 README 说明真值是平台 IMU 位姿（tracked robot 为 VN-100），
因此本次 `trajectory_imu.tum` 可以直接与 `gt_tracked-02.txt` 比较，无需额外外参。
使用真值时间插值、SE(3) Umeyama 对齐（不修正尺度）后的结果为：匹配 5779 个位姿，
全程 ATE 平移 RMSE 0.226 m、旋转 RMSE 2.50°。完整方法与 RPE 结果见
[NarrowWide tracked-02 精度评估](narrowwide_tracked_02_accuracy.md)。

## 5. RViz

RViz 配置显示：

- `/lio/local_map`：累计局部体素地图
- `/lio/cloud_world`：当前完整去畸变世界系扫描
- `/lio/path`：前端轨迹
- `/lio/odom`：前端 IMU 位姿

建图运行时 RViz 已随运行窗口打开，节点结束后窗口保留最后的累计地图供查看。
本轮结束时还启动了静态地图查看器，显示 5 cm 全局地图、完整轨迹以及一帧局部的
IMU 系扫描：

![NarrowWide tracked-02 建图结果](images/narrowwide_tracked_02_rviz.png)

静态查看使用 [narrowwide_map_view.rviz](../src/Location/SuperLIO/rviz/narrowwide_map_view.rviz)
和 [publish_mapping_view.py](../tools/publish_mapping_view.py)。该查看器当前仍在运行，
RViz 窗口保留全局地图（灰白）、轨迹（绿）和 003000 号局部扫描（橙色）。

手动复现：

```bash
cd /home/ros/ros_ws/SuperLIO-SLAM
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
source install/setup.bash
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$PWD/src/Location/SuperLIO/config/common/narrowwide_tracked.yaml" \
  rviz:=true rviz_config:="$PWD/src/Location/SuperLIO/rviz/narrowwide_mapping.rviz" \
  use_sim_time:=true
```

另开终端播放：

```bash
ros2 bag play /home/ros/dataset/NarrowWide/tracked-02 \
  --clock --rate 1 --topics /livox/lidar /vectornav/IMU
```

## 6. planner-ros2 接入

映射数据已在 planner 工作区建立软链接目录：

```text
/home/ros/ros_ws/planner-ros2/.ros/tgs_maps/narrowwide_tracked_02/
├── global_map.pcd -> map_voxel_0.05.pcd
├── global_map_full.pcd -> map.pcd
├── trajectory.txt -> trajectory_lidar.tum
├── trajectory_imu.txt -> trajectory_imu.tum
├── local_scans_lidar -> ...
├── local_scans_body -> ...
└── README.md
```

TGS 建图输入已经就绪（全局点云 + 同坐标系 TUM 轨迹）。当前 planner 工作区没有
构建 `tgs_build` mapper 二进制，需要先执行其 `tools/build_mapper.sh` 后再运行
`.ros/tgs_maps/narrowwide_tracked_02/README.md` 中的 TGS build 命令。
对于 SCAN 的实机接口，局部扫描使用 LiDAR 系，对应传感器位姿为 `trajectory.txt`，
IMU 位姿为 `trajectory_imu.txt`；本数据集的机器人 body 与 IMU 未单独标定，
因此当前使用 IMU 作为运动机体参考。
