# WEG-LIO

[查看 MCD 白天与夜间对比指标](#mcd-benchmarks) · 轨迹精度、单帧耗时、内存与 CPU 占用

**WEG-LIO** (Weak-Direction Evidence-Guided LiDAR–Inertial Odometry) is a fork of [Super-LIO](https://github.com/Liansheng-Wang/Super-LIO) for ROS 2 Humble with support for the RoboSense Airy. It draws on [GenZ-LIO](https://github.com/cocel-postech/genz-lio) for adaptive voxel downsampling and [DA-LIO](docs/da_lio_experiment.md) for degeneracy-aware observation selection and update suppression. WEG-LIO tracks how much each batch of observations improves the least-constrained directions and stops selecting points when the gain falls below a configurable threshold.

ROS 2 Humble 下的 **WEG-LIO 前端 + RPGO 回环与位姿图优化**独立工作区。

**WEG-LIO**（Weak-Direction Evidence-Guided LiDAR–Inertial Odometry）基于 Super-LIO，逐批累加观测信息，根据弱方向的信息增益决定是否提前停止选点。参见[弱方向早停配置](docs/weak_gain.md)。

本目录从 `LIO-SLAM-ROS2` 复制所需源码和直接依赖，保留原有相对路径与算法实现。当前仅包含两个 ROS 包：`weg_lio` 和 `rpgo`；不包含 SE(3)-LIO、GLIM、HBA/BALM、终身地图更新等其他系统。SC/SOLiD 在这里作为 RPGO 的描述子核心使用，不提供独立 SOLiD ROS 节点。

## 1. 算法与目录

```text
LiDAR + IMU
  → WEG-LIO：同步、初始化、IMU 传播、去畸变
  → 固定 / GenZ 自适应采样
  → 可选 DALIO 逐批选点与弱方向收益早停
  → 点到面迭代 ESKF、OctVox 局部地图
  → 点云与原始里程计
      → RPGO：关键帧、SC / SOLiD 检索
      → 可选 KISS-Matcher 粗配准 → small_gicp 精配准与质量验收
      → Kimera PCM3D + LM，或 Huber + iSAM2
      → 优化轨迹、地图、Session
```

```text
SuperLIO-SLAM/
├── colcon_defaults.yaml                  包发现、Release、GTSAM ABI 与 RPATH
├── src/
│   ├── Location/WEGLIO/                WEG-LIO、重定位、配置及观测曲线脚本
│   ├── RPGO/                            在线回环、图优化、Session 与离线补检
│   └── Descriptor/
│       ├── SC/cpp/module/Scancontext/    Scan Context 核心
│       └── SOLID/cpp/                   SOLiD 核心，COLCON_IGNORE 防止重复发现
└── thirdparty/
    ├── small_gicp/                      精配准
    └── kiss-matcher-simplify/            粗配准
```

WEG-LIO 保留原始里程计坐标系 `world`，发布 `world → imu`；RPGO 发布 `map → world`，不向前端 ESKF 回写闭环校正。RPGO 用相邻原始位姿的相对运动接续上一节点的优化位姿：

```text
Z_(i-1,i) = inverse(O_(i-1)) * O_i
X_i_initial = X_(i-1) * Z_(i-1,i)
T_map_world = X_latest * inverse(O_latest)
```

历史地图逐帧使用各自的优化位姿重建，不能仅对原始全局点云施加一个最新校正。

## 2. 环境与编译

目标环境为 Ubuntu 22.04、ROS 2 Humble、支持 C++20 的编译器及 Python 3。需要安装：

- ROS：rclcpp、rclpy、标准消息、TF2、PCL ROS、RViz2、消息生成工具和 Livox ROS 2 驱动。
- 系统库：Eigen、PCL、GTSAM、yaml-cpp、glog、gflags、TBB、OpenMP。
- KISS-Matcher：ROBIN、FLANN、LZ4；离线 Python 接口需要 pybind11 和 Python 开发文件。
- 实时曲线：matplotlib 和桌面图形后端，例如 `python3-matplotlib`、`python3-tk`。

本机已有 ROS、Livox 驱动和上述第三方库时，在**未加载旧 LIO 工作区**的新终端执行：

```bash
cd /home/ros/ros_ws/SuperLIO-SLAM
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash

colcon list
colcon build --executor sequential
source install/setup.sh
```

`colcon list` 应识别 `rpgo`、`weg_lio`。依赖库仍需系统安装；本目录不是包含所有系统依赖的离线安装包。只重新编译指定包时：

```bash
colcon build --executor sequential --packages-select rpgo weg_lio
```

根目录默认配置统一使用 `/usr/local/lib/cmake/GTSAM` 和 `/usr/local/lib` 的运行路径。不要混用另一套 GTSAM 的头文件和库。其他机器需要修改默认配置中的安装路径。命令行传入 `--cmake-args` 会替换默认参数列表，应保留 ABI 与 RPATH 设置。

`--executor sequential` 仅限制包间并行；需要限制包内编译线程时：

```bash
MAKEFLAGS=-j2 colcon build --executor sequential
```

源代码中已包含所需的配准与描述子依赖，不需要从原工作区软链接源码，也不需要复制原工作区的 `build/`、`install/`、`log/`。

编译后可运行 C++/Python 回归测试：

```bash
source install/setup.sh
ctest --test-dir build/rpgo --output-on-failure
ctest --test-dir build/weg_lio --output-on-failure
```

测试目标是否生成由 CMake 测试选项控制。源码复制校验与包发现检查不等于新工作区已经通过编译或数据集测试。

## 3. UrbanNav：WEG-LIO + RPGO

以下三个终端均先执行：

```bash
cd /home/ros/ros_ws/SuperLIO-SLAM
source install/setup.sh
```

### 终端 1：前端

显式指定 UrbanNav 配置，避免误用 VLP16 或 LiLOC 配置：

```bash
ros2 launch weg_lio lio.launch.py \
  sensor_config:="$PWD/src/Location/WEGLIO/config/common/urbannav.yaml" \
  use_sim_time:=true rviz:=false
```

该配置接收 `/velodyne_points` 和 `/imu/data`，雷达类型为 VELO32。

### 终端 2：RPGO 与结果保存

每次实验创建新的输出路径。只创建实验根目录，`session/` 由 RPGO 创建：

```bash
RUN="$PWD/maps/urbannav_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN"

ros2 launch rpgo rpgo.launch.py \
  backend_config:="$PWD/src/RPGO/config/backend/outdoor.yaml" \
  adapter_config:="$PWD/src/RPGO/config/adapter/weg_lio_urbannav.yaml" \
  descriptor_config:="$PWD/src/RPGO/config/descriptor/outdoor.yaml" \
  registration_config:="$PWD/src/RPGO/config/registration/outdoor.yaml" \
  descriptor:=solid enable_loop_closing:=true \
  coarse_registration_method:=kiss_matcher \
  registration_num_threads:=2 graph_solver:=kimera_pcm \
  use_sim_time:=true rviz:=true \
  rviz_config:="$PWD/src/RPGO/ros2/rviz/weg_lio.rviz" \
  session_dir:="$RUN/session" \
  save_map_path:="$RUN/optimized_map.pcd" \
  save_map_on_shutdown:=true
```

- `descriptor:=sc` 切换为 Scan Context，继续使用同一份场景配置。
- `coarse_registration_method:=none` 关闭粗配准，直接进入精配准。
- `graph_solver:=isam2` 切换为 Huber + iSAM2。
- `enable_loop_closing:=false` 关闭回环，仍可录制 Session。

### 终端 3：播放数据

按实际数据位置修改 `BAG`：

```bash
BAG=/home/ros/dataset/urbannav/2020-03-14-16-45-35
ros2 bag play "$BAG" --clock --rate 1.0 \
  --topics /velodyne_points /imu/data
```

算力不足时先降低 `--rate`。三条命令在不同终端执行，不要用反斜杠把不同的 `ros2 launch` / `ros2 bag play` 拼成一条命令。

## 4. 其他数据集与四类 RPGO 配置

| 数据 | WEG-LIO 传感器配置 | RPGO adapter | RPGO descriptor |
|---|---|---|---|
| UrbanNav | `common/urbannav.yaml` | `weg_lio_urbannav.yaml` | `outdoor.yaml` |
| Unitree L1 | `common/unitree_l1.yaml` | `weg_lio_unitree.yaml` | `solid_unitree.yaml` |
| LiLOC | `common/liloc.yaml` | `weg_lio_liloc.yaml` | `liloc.yaml` |
| MCD Ouster | `common/mcd_ouster.yaml` | `weg_lio_mcd.yaml` | `mcd.yaml` |
| Narrowwide VLP16 | `common/vlp16_narrowide.yaml` | 按话题、外参及坐标系核对后选择 | 按实际雷达视场设置 |
| NarrowWide tracked（Livox MID-70 + VN-100） | `common/narrowwide_tracked.yaml` | 按话题、外参及坐标系核对后选择 | 按实际雷达视场设置 |

传感器配置位于 `src/Location/WEGLIO/config/`；RPGO 配置位于 `src/RPGO/config/`：

| 类别 | 管理内容 |
|---|---|
| `backend/` | 回环候选门限、PCM、图噪声、队列和地图发布 |
| `adapter/` | 输入话题、坐标系、LiDAR–IMU 外参、同步和关键帧 |
| `descriptor/` | SC/SOLiD 选择、分箱、视场、量程和检索门限 |
| `registration/` | 粗/精配准、子图、采样、内点和覆盖率验收 |

不能仅根据“室内/室外”替换传感器外参和描述子视场。UrbanNav 不应加载 `weg_lio_liloc.yaml` 或 `descriptor/liloc.yaml`。

Unitree 的 adapter 默认接收 `/lio/cloud_world_dense`；前端需启用对应 dense 输出。通用输入契约是：同步的连续里程计与已去畸变点云，`cloud_coordinates` 必须与点云实际坐标系一致。

`narrowwide_tracked.yaml` 使用官方 NarrowWide tracked-02 的 LiDAR–IMU 外参，
同时保存完整全局地图、IMU/LiDAR 位姿和局部帧点云。tracked-02 的实测输出、
RViz 视图和 planner-ros2 接入目录见
[NarrowWide tracked-02 建图](docs/narrowwide_tracked_02_mapping.md)。

## 5. 自适应采样与 DALIO 实验模式

普通自适应采样可在通用前端 launch 中开启：

```bash
ros2 launch weg_lio lio.launch.py \
  sensor_config:="$PWD/src/Location/WEGLIO/config/common/vlp16_narrowide.yaml" \
  downsample_mode:=adaptive use_sim_time:=true rviz:=true
```

GenZ 控制器调整的是扫描采样边长；`lio.hash_map.vox_resolution` 是 OctVox 地图根体素边长，两者相互独立。自适应模式的估计点云使用边长 d，入图点云使用 d/2。

现成的 DALIO 实验入口为：

```bash
ros2 launch weg_lio lio.launch.py \
  sensor_config:="$PWD/src/Location/WEGLIO/config/common/vlp16_narrowide_dalio.yaml" \
  use_sim_time:=true rviz:=true
```

该实验配置在复制时的值为：

```yaml
lio.downsample.mode: adaptive
lio.dalio.enable: true
lio.dalio.min_eigenvalue: 60.0
lio.dalio.batch_size: 1000
lio.dalio.dense_max_points: 8000
```

使用未加权位姿 `HᵀH` 的最小特征值判据，逐批选择观测；信息不足时尝试更密候选池，仍退化时进行方向抑制及噪声调整，再执行整帧迭代 ESKF。关闭 `lio.dalio.enable` 恢复普通路径。

这是实验模式，阈值需要结合数据验证。首版批内关联为串行实现，不能预先承诺提速；它也不能从零有效关联中创造新的几何信息。细节见 [WEG-LIO 实验说明](src/Location/WEGLIO/README.md#实验genz-采样--dalio-批选择与方向抑制)。

另开终端观察每轮增量采用的有效平面数量：

```bash
cd /home/ros/ros_ws/SuperLIO-SLAM
source install/setup.sh
ros2 run weg_lio plot_observation_count.py \
  --history 2000 --refresh-ms 100
# 或直接查看消息
ros2 topic echo /lio/observation/count
```

蓝线表示有效平面数，灰线表示输入候选点数；同一扫描的多次迭代分别显示。DALIO 分支数量话题统计的是投影前有效平面数，需结合日志 `lambda_min` 和 `weak` 判断方向抑制情况；该分支暂不发布旧的逐点残差诊断和 metrics。

## 6. 输出、Session 与退出顺序

| 输出 | 内容 |
|---|---|
| `/lio/odom`、`/lio/path` | WEG-LIO 原始里程计与轨迹 |
| `/lio/cloud_world`、`/lio/cloud_world_dense` | 前端点云；具体发布内容由前端输出配置决定 |
| `/lio/observation/count` | 每轮增量的有效平面数量、候选数、扫描时间及迭代序号 |
| `/lio_slam/odom`、`/lio_slam/path` | RPGO 最新关键帧位姿与优化轨迹 |
| `/lio_slam/map`、`/lio_slam/loop_markers` | 优化地图与当前有效回环集合 |

`/lio_slam/odom` 在关键帧入图或图更新时发布，不是逐条前端 IMU/里程计的高频校正输出。高频地图系位姿可通过 `map → world → imu` TF 链获得。

正常完成后，实验目录包含：

```text
RUN/
├── optimized_map.pcd
└── session/
    ├── session.yaml
    ├── Scans/                   局部扫描
    ├── SCs/                     Scan Context 描述子
    ├── SCDs -> SCs              兼容目录链接
    ├── SOLiDs/                  SOLiD 描述子
    ├── posegraph.g2o
    ├── singlesession_posegraph.g2o -> posegraph.g2o
    ├── odom_poses.txt
    ├── optimized_poses.txt
    └── times.txt
```

Session 目录必须不存在；请每次使用新目录，不要预先创建 `RUN/session`。先停止 bag，等待后端处理完成，再在 RPGO 终端正常 Ctrl-C，等待 Session 和地图保存完成，最后关闭前端。强制终止不能保证输出完整。Session 和优化地图均不是动态物体或失效地图点剔除结果。

运行中保存地图：

```bash
ros2 service call /lio_slam/save_optimized_map std_srvs/srv/Trigger '{}'
```

参考地图重定位入口 `relocation.launch.py` 也随前端保留；输入要求、参考 Session 和初始化方式见 [WEG-LIO README](src/Location/WEGLIO/README.md)。

## 7. 排查与进一步阅读

- 没有里程计：核对 `sensor_config`、雷达类型、LiDAR/IMU 话题以及时间戳；先确认前端单独可运行。
- 使用 bag 时间：前端、后端和 RViz 设置 `use_sim_time:=true`，播放器附带 `--clock`。
- RViz 无地图：核对 Fixed Frame 为 `map`、TF 链、点云话题及 QoS。
- 回环少或被拒绝：先核对描述子视场和外参，再检查配准覆盖率与 PCM 日志；不要仅为增加回环数盲目放宽门限。
- GTSAM 符号错误：检查编译头文件、链接库和运行库是否同一版本，清理的是本工作区构建产物，不能复用原工作区安装目录。
- 相对路径或变量为空：从工作区根目录运行；本 README 的结果路径变量仅在 RPGO 终端定义，不依赖未声明的 `$SESSIONS`、`$SESSION`。

详细文档：[WEG-LIO](src/Location/WEGLIO/README.md) · [RPGO](src/RPGO/README.md)。包内文档从原工作区原样复制，部分链接会指向未随本次抽取复制的组件；本 README 中的独立工作区命令优先用于本目录。

各模块保留原有许可与版权声明，见源码目录的 LICENSE / licenses 文件。

<a id="mcd-benchmarks"></a>

## 8. MCD 白天与夜间对比指标

### 1 倍速回放（激进早停）

两条序列均启用可靠点云传输，同步覆盖率为 100%。仅统计 WEG-LIO 节点，整机有 12 个逻辑核，CPU 峰值采样窗口约 250 ms。

| 序列 | 同步帧 / 发布帧 | 平移 ATE (m) | 旋转 ATE (°) | 单帧均值 / P95 (ms) | 平均 / 峰值 RSS (MiB) | 平均 / 峰值等效逻辑核 |
|---|---:|---:|---:|---:|---:|---:|
| NTU Day 10 | 3248 / 3248 | 1.2613 | 2.2166 | 8.19 / 12.04 | 282.0 / 441.5 | 0.53 / 1.32 |
| NTU Night 04 | 2966 / 2966 | 1.5124 | 1.5258 | 7.68 / 10.95 | 272.8 / 453.2 | 0.52 / 1.10 |

### 离线全速回放（早停消融）

三组均开启自适应体素采样和 DA-LIO。基线关闭弱方向收益检测。常规早停与激进早停的 `min_gain / patience / min_batches` 分别为 `0.02 / 2 / 3` 和 `0.70 / 1 / 1`。详见[弱方向早停配置](docs/weak_gain.md)。

| 序列 | 模式 | 平移 ATE (m) | 旋转 ATE (°) | 平移 RPE₁₀ (m) | 旋转 RPE₁₀ (°) | 单帧均值 / P95 (ms) | 平均 / 峰值 RSS (MiB) | 平均 / 峰值等效逻辑核 | 平均选点数 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 白天 | 基线 | 1.44864 | 2.21321 | 0.08213 | 1.65892 | 9.994/15.847 | 256.1/387.5 | 3.98/4.95 | 994.9 |
| 白天 | 常规早停 | 1.44864 | 2.21321 | 0.08213 | 1.65892 | 9.959/16.145 | 253.8/387.2 | 4.00/5.11 | 994.9 |
| 白天 | 激进早停 | 1.26133 | 2.21661 | 0.08882 | 1.65833 | 9.679/15.672 | 256.7/388.7 | 3.94/5.07 | 886.9 |
| 夜间 | 基线 | 1.51244 | 1.50254 | 0.11469 | 0.42710 | 9.465/14.238 | 234.4/364.8 | 3.92/4.79 | 869.3 |
| 夜间 | 常规早停 | 1.51244 | 1.50254 | 0.11469 | 0.42710 | 9.829/14.980 | 236.0/370.7 | 3.90/4.82 | 869.3 |
| 夜间 | 激进早停 | 1.45357 | 1.51842 | 0.11993 | 0.42770 | 9.801/15.214 | 236.6/366.1 | 3.83/4.59 | 837.9 |

轨迹误差采用 RMSE，按 SE(3) 刚体对齐，保留原始尺度。RPE₁₀ 的间隔为共同真值时间网格上的 10 个采样间隔。离线耗时统计前端跟踪阶段，1 倍速耗时统计节点整帧处理时间。以上数据均采集于引入 Jet 配色之前。

与基线相比，激进早停使白天和夜间的平均选点数分别减少 10.9% 和 3.6%。两条序列的平移 ATE 均下降，短程平移 RPE₁₀ 均上升。白天平均耗时缩短 0.315 ms，夜间增加 0.336 ms。
