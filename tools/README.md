# NarrowWide 真值话题

`publish_narrowwide_groundtruth.py` 读取 TUM 格式真值（`t x y z qx qy qz qw`），
按 bag 的 `/clock` 发布：

| 话题 | 消息类型 | 用途 |
|---|---|---|
| `/groundtruth/odom` | `nav_msgs/msg/Odometry` | 当前真值位姿 |
| `/groundtruth/path` | `nav_msgs/msg/Path` | 真值轨迹，最多 2 Hz 发布，保留最新一份 |

默认订阅 `/lio/odom`，用首个匹配时刻的位姿做一次固定的 SE(3) 对齐，输出坐标系为
`world`。匹配时对真值平移线性插值、旋转 SLERP，不外推，不修正尺度，不持续贴合 LIO。
所有输出保留真值采样时间，暂停 bag 时不重复发布里程计，时间倒退时清空轨迹并重新对齐。
前跳时补齐历史轨迹，但只发布最新的里程计，避免瞬时大量位姿输出。

## 启动

依赖 ROS 2、NumPy 和 SciPy。使用系统 `/usr/bin/python3`，不要使用没有 ROS 模块的虚拟环境。
各终端使用相同的 `ROS_DOMAIN_ID`，先加载环境：

```bash
cd /home/ros/ros_ws/SuperLIO-SLAM
source /opt/ros/humble/setup.bash
source install/setup.bash
```

终端 1：保留原有 SuperLIO 启动方式，例如：

```bash
ros2 launch super_lio_slam vlp16.launch.py
```

终端 2：启动真值发布：

```bash
/usr/bin/python3 tools/publish_narrowwide_groundtruth.py \
  --file /home/ros/dataset/NarrowWide/groundtruth/gt_handheld-A-02.txt
```

终端 3：回放（必须有 `--clock`）：

```bash
ros2 bag play /home/ros/dataset/NarrowWide/vlp16_handheld_a_01 --clock --rate 1
```

**文件配对应以 bag 内容为准**：上述目录虽然名为 `vlp16_handheld_a_01`，其中数据库名是
`handheld-A-02_ros2.db3`，时间范围对应 `gt_handheld-A-02.txt`。不要按目录名误选 A-01 真值。

RViz 中：

1. Fixed Frame 设为 `world`。
2. 添加 Path，Topic 设为 `/groundtruth/path`，建议绿色，与 `/lio/path` 使用不同颜色。
3. 添加 Odometry，Topic 设为 `/groundtruth/odom`；Keep 设为 1，Position/Angle Tolerance 设为 0。
4. RViz 使用 bag 时钟：可通过 `ros2 param set /super_lio_rviz use_sim_time true` 设置，
   节点名不同则使用其实际名称。真值脚本默认已启用 `use_sim_time`。

## 选项与比较边界

```bash
/usr/bin/python3 tools/publish_narrowwide_groundtruth.py --help
```

- `--alignment none --frame-id groundtruth`：不对齐，按真值原始坐标发布；此时与 `world` 不是同一坐标系，
  需要另行提供正确的坐标变换才能在 `world` 中显示。
- `--lio-topic /lio/imu/odom`：改用 IMU 高频位姿确定初始对齐；默认使用滤波更新后的 `/lio/odom`。
- `--topic-prefix /reference`：改话题前缀。
- `--time-offset 0.0`：加到真值时间戳上的固定秒数，默认不修改时间；不要为了让轨迹好看任意调时间。
- `--publish-tf`：额外发布 `world -> groundtruth_imu`，默认关闭，不抢占 LIO 的 `world -> imu`。
- `--gt-from-imu tx ty tz qx qy qz qw`：若真值描述的是机体/雷达而非 IMU，提供固定外参
  `T_GTbody_IMU`；脚本计算 `T_W_IMU = T_W_GTbody * T_GTbody_IMU`，然后做初始对齐。
  默认按两个轨迹描述同一刚体坐标系处理，未推断数据集外参。

该脚本用于可视化。首次位姿对齐不是全轨迹最小二乘对齐，也不会输出 ATE/RPE。
正式精度评估前，需要确认真值所代表的刚体坐标系并处理外参。

## 测试

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1 \
  /usr/bin/python3 -m unittest discover -s tools -p 'test_*.py' -v
```

测试覆盖格式校验、四元数归一化、插值、外参方向，以及真实 ROS 话题下的首次对齐、暂停、
前跳、倒退重对齐、轨迹清空和独立 TF 发布。测试会启动临时发布进程，并在结束时停止。

## 建图数据保存与 RViz 查看

`record_mapping.py` 订阅 `/lio/odom` 和 `/lio/cloud_world_dense`，按时间戳配对后保存
TUM 位姿、LiDAR 系局部点云、IMU/body 系局部点云和扫描索引：

```bash
python3 tools/record_mapping.py \
  --output maps/<run> \
  --config src/Location/SuperLIO/config/common/narrowwide_tracked.yaml \
  --bag /home/ros/dataset/NarrowWide/tracked-02
```

`publish_mapping_view.py` 将已保存的全局点云、轨迹和一帧局部扫描发布到
`/mapping/global_map`、`/mapping/trajectory`、`/mapping/local_scan`，配合
`src/Location/SuperLIO/rviz/narrowwide_map_view.rviz` 可在 RViz 中离线查看：

```bash
python3 tools/publish_mapping_view.py \
  --map maps/narrowwide_tracked_02/map_voxel_0.05.pcd \
  --trajectory maps/narrowwide_tracked_02/trajectory_lidar.tum \
  --local-scan maps/narrowwide_tracked_02/local_scans_body/003000.pcd \
  --imu-trajectory maps/narrowwide_tracked_02/trajectory_imu.tum
```
