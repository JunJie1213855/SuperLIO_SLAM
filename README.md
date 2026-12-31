<div align="center">
  <h1>WEG-LIO</h1>
  <h2>Weak-Direction Evidence-Guided LiDAR–Inertial Odometry</h2>
  <h3>ROS 2 Humble · LiDAR-Inertial Odometry with RPGO Loop Closure</h3>
  <p>
    <img src="https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white" alt="ROS 2 Humble">
    <img src="https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white" alt="Ubuntu 22.04">
    <img src="https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white" alt="C++20">
    <img src="https://img.shields.io/badge/License-GPLv3-3DA639" alt="License GPL-3.0-or-later">
  </p>
</div>

**WEG-LIO**（Weak-Direction Evidence-Guided LiDAR–Inertial Odometry）是面向 ROS 2 Humble 的 LiDAR–惯性 SLAM 工作区。前端由 [Super-LIO](https://github.com/Liansheng-Wang/Super-LIO) 派生并扩展 RoboSense Airy 支持，借鉴 [GenZ-LIO](https://github.com/cocel-postech/genz-lio) 的自适应体素下采样与 [DALIO](https://github.com/hku-mars/DALIO) 的退化感知观测选择：逐批累计点到面观测信息，只保留足以约束位姿的观测，并在弱方向收益不再显著时提前停止选点；地图仍然使用整帧去畸变扫描构建。

后端集成 **RPGO**，负责 SC / SOLiD 回环检索、KISS-Matcher + small_gicp 配准、Kimera PCM3D / iSAM2 位姿图优化、Session 录制与优化地图保存。

## 更新动态

- **2026-12-30** — 项目正式更名为 WEG-LIO；优化自适应滤波与 WEG 选点并适配 OctVox；新增可视化与实验报告。
- **2026-12-28** — 新增轨迹评估器与统一配置方案；补充 Super-LIO / 自适应滤波 / WEG 组合对比报告。
- **2026-12-27** — 重构前端为独立于 ROS 的数值核心；加入 WEG 逐批次观测更新、退化方向抑制与相应测试。

## 亮点

### 按需计算：用足够的观测约束位姿

每帧去畸变扫描按批次送入点到面观测模型：以未加权 6×6 位姿信息矩阵 `HᵀH` 的最小特征值判断当前位姿是否已被充分约束，达到阈值后停止选点。若遍历全部批次后仍然退化，则沿弱方向抑制 LiDAR 修正；地图更新始终使用完整扫描。

- **逐批选择** — 以最小特征值为唯一停止判据，不使用条件数或特征值比例；候选顺序固定种子打乱，减轻体素哈希遍历顺序偏置。
- **弱方向收益早停** — 用冻结先验边缘协方差的弱方向方差下降比例衡量每批收益，连续低收益后提前结束选点，跳过全池与密集回退（[原理与配置](docs/weg_lio_experiment_summary.md)）。
- **退化方向抑制** — 全部批次仍不足时，将雅可比投影到弱方向并膨胀对应行噪声；整帧只调用一次 `UpdateObserve()`，其内部完成多轮重线性化与状态求解（[WEG 实验说明](docs/weg_lio_experiment_summary.md)）。

### 自适应多分辨率采样

控制器根据扫描实际点数与目标点数的偏差，在线调整扫描采样边长 `d`：估计使用 `d`，入图使用 `d/2`。`lio.downsample.mode` 可在 `fixed` 与 `adaptive` 之间切换；`lio.hash_map.vox_resolution` 是 OctVox 局部地图的根体素边长，与采样尺度相互独立。

### 前端 + RPGO 回环 SLAM

WEG-LIO 前端保留原始里程计坐标系 `world`（TF：`world → imu`）；RPGO 独立发布 `map → world`，不向前端 ESKF 回写闭环校正。RPGO 用相邻原始位姿的相对运动接续优化位姿，支持：

- **描述子** — Scan Context 或 SOLiD 检索；
- **配准** — 可选 KISS-Matcher 粗配准 + small_gicp 精配准，或直接精配准，并带残差、内点率与覆盖率验收；
- **优化** — Kimera PCM3D + LM，或 Huber + iSAM2；
- **输出** — Session（局部扫描、描述子、`posegraph.g2o`、轨迹与时间戳）与逐帧重建的优化地图。

### 建图、重定位与多传感器支持

前端同时提供参考地图重定位：SOLiD 检索候选关键帧，KISS-Matcher 粗配准通过后裁剪参考 PCD，并以 small_gicp / GICP 精配准，验收后切换到参考地图跟踪。状态流程为 `WAITING_FOR_IMU_ORIENTATION → LOCAL_TRACKING → WORLD_MAP_TRACKING`，支持 `stationary` 静止初始化与 `dynamic` 点云/IMU 联合初始化。

![NarrowWide tracked-02 建图结果（RViz）](docs/images/narrowwide_tracked_02_rviz.png)

*NarrowWide tracked-02 的全局点云与轨迹，详见 [建图记录](docs/weg_lio_experiment_summary.md)。*

仓库提供 Livox、Velodyne、RoboSense、Ouster、Hesai 等传感器 YAML，以及 UrbanNav、LiLOC、MCD、NCLT、M2DGR、NarrowWide 等数据集的配置与启动文件。

## 系统总览

![WEG-LIO + RPGO 系统流程](docs/images/weg_lio_system_overview.svg)

其中项目的整体目录层级如下：

```text
WEGLIO_SLAM/
├── colcon_defaults.yaml          # 包发现、Release、GTSAM ABI 与 RPATH
├── src/
│   ├── Location/WEGLIO/          # WEG-LIO 前端、重定位、配置与测试
│   ├── RPGO/                     # 在线回环、图优化、Session 与离线补检
│   ├── Descriptor/               # Scan Context / SOLiD 描述子核心
│   └── Map/                      # OctoMap 3D 体素到 2D 栅格/高度/坡度图转换
├── thirdparty/                   # small_gicp / kiss-matcher-simplify
├── docs/                         # 实验报告与结果图
├── results/                      # 历史基准测量数据
└── tools/                        # 轨迹评估、录制与可视化脚本
```

主流程包含两个 ROS 包：`weg_lio` 与 `rpgo`；描述子核心随 RPGO 使用，不提供独立的 SOLiD ROS 节点。`src/Map` 另提供可选的 `mapconversion` 与 `mapconversion_msgs`，用于把 OctoMap 转换为 2D 栅格地图。

## 快速开始

### 环境依赖

目标环境为 Ubuntu 22.04、ROS 2 Humble、支持 C++20 的编译器与 Python 3。需要：

- ROS：`rclcpp`、`rclpy`、标准消息、TF2、PCL ROS、RViz2、消息生成工具；
- 系统库：Eigen、PCL、GTSAM、yaml-cpp、glog、gflags、TBB、OpenMP；
- KISS-Matcher：ROBIN、FLANN、LZ4（离线 Python 接口另需 pybind11 与 Python 开发文件）；
- 使用 Livox 雷达时安装 Livox ROS 2 驱动；
- 实时观测曲线需要 `python3-matplotlib` 与 `python3-tk`。

### 编译

在**未加载旧 LIO 工作区**的新终端中执行：

```bash
cd /home/ros/rosws/SuperLIO_SLAM
source /opt/ros/humble/setup.bash
source /home/ros/rosws/livox_ros_ws/install/setup.bash   # 按本机 Livox 驱动安装位置调整

colcon list
colcon build --executor sequential
source install/setup.sh
```

`colcon list` 应识别 `rpgo`、`weg_lio`。只重新编译指定包：

```bash
colcon build --executor sequential --packages-select rpgo weg_lio
```

默认配置由根目录 `colcon_defaults.yaml` 提供：统一使用 `/usr/local/lib/cmake/GTSAM` 与 `/usr/local/lib` 的运行路径，不要混用另一套 GTSAM 的头文件与库。命令行传入 `--cmake-args` 会替换默认参数列表，需要自行保留 ABI 与 RPATH 设置。限制包内编译线程可用 `MAKEFLAGS=-j2 colcon build --executor sequential`。

编译后运行回归测试：

```bash
source install/setup.sh
ctest --test-dir build/rpgo --output-on-failure
ctest --test-dir build/weg_lio --output-on-failure
```

### 运行完整 SLAM 示例（UrbanNav）

三个终端均先执行：

```bash
cd /home/ros/rosws/SuperLIO_SLAM
source install/setup.sh
```

**终端 1：WEG-LIO 前端**

```bash
ros2 launch weg_lio lio.launch.py \
  sensor_config:="$PWD/src/Location/WEGLIO/config/common/urbannav.yaml" \
  use_sim_time:=true rviz:=false
```

该配置接收 `/velodyne_points` 与 `/imu/data`，雷达类型为 VELO32。

**终端 2：RPGO 回环后端与结果保存**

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

- `descriptor:=sc` 切换为 Scan Context，继续使用同一份场景配置；
- `coarse_registration_method:=none` 关闭粗配准，直接进入精配准；
- `graph_solver:=isam2` 切换为 Huber + iSAM2；
- `enable_loop_closing:=false` 关闭回环，仍可录制 Session。

**终端 3：回放数据**

按实际数据位置修改 `BAG`：

```bash
BAG=/home/ros/dataset/urbannav/2020-03-14-16-45-35
ros2 bag play "$BAG" --clock --rate 1.0 \
  --topics /velodyne_points /imu/data
```

三条命令在不同终端执行；算力不足时先降低 `--rate`。

### 数据集与配置对照

| 数据 | WEG-LIO 传感器配置 | RPGO adapter | RPGO descriptor |
|---|---|---|---|
| UrbanNav | `common/urbannav.yaml` | `weg_lio_urbannav.yaml` | `outdoor.yaml` |
| Unitree L1 | `common/unitree_l1.yaml` | `weg_lio_unitree.yaml` | `solid_unitree.yaml` |
| LiLOC | `common/liloc.yaml` | `weg_lio_liloc.yaml` | `liloc.yaml` |
| MCD Ouster | `common/mcd_ouster.yaml` | `weg_lio_mcd.yaml` | `mcd.yaml` |
| NarrowWide VLP16 | `common/vlp16_narrowide.yaml` | 按话题、外参与坐标系核对后选择 | 按实际雷达视场设置 |
| NarrowWide tracked（Livox MID-70 + VN-100） | `common/narrowwide_tracked.yaml` | 按话题、外参与坐标系核对后选择 | 按实际雷达视场设置 |

传感器配置位于 `src/Location/WEGLIO/config/`，RPGO 配置位于 `src/RPGO/config/`：

| 类别 | 管理内容 |
|---|---|
| `backend/` | 回环候选门限、PCM、图噪声、队列与地图发布 |
| `adapter/` | 输入话题、坐标系、LiDAR–IMU 外参、同步与关键帧 |
| `descriptor/` | SC / SOLiD 选择、分箱、视场、量程与检索门限 |
| `registration/` | 粗 / 精配准、子图、采样、内点与覆盖率验收 |

不能仅根据“室内 / 室外”替换传感器外参和描述子视场，例如 UrbanNav 不应加载 `weg_lio_liloc.yaml` 或 `descriptor/liloc.yaml`。

### 开启 WEG 实验模式

现成的 MCD Ouster 实验入口（自适应采样 + WEG + 弱方向收益早停）：

```bash
ros2 launch weg_lio lio.launch.py \
  sensor_config:="$PWD/src/Location/WEGLIO/config/common/mcd_ouster_adaptive_weg_gain.yaml" \
  use_sim_time:=true rviz:=false
```

实验配置的默认值为：

| YAML 参数 | 示例值 | 含义 |
|---|---|---|
| `lio.downsample.mode` | `adaptive` | 自适应扫描采样 |
| `lio.weg.enable` | `true` | 开启逐批选点与方向抑制 |
| `lio.weg.min_eigenvalue` | `30.0` | 6×6 信息矩阵最小特征值门限 |
| `lio.weg.batch_size` | `256` | 每批候选点数 |
| `lio.weg.dense_max_points` | `8000` | 密集候选池上限 |
| `lio.weg.weak_gain.enable` | `true` | 开启弱方向收益指标 |
| `lio.weg.weak_gain.early_stop` | `true` | 低收益时提前停止选点 |
| `lio.weg.weak_gain.min_gain` | `0.02` | 单批弱方向方差下降比例门限 |
| `lio.weg.weak_gain.patience` | `2` | 连续低收益批数 |
| `lio.weg.weak_gain.min_batches` | `3` | 早停前的最少完整批数 |

普通自适应采样可将配置换成 `mcd_ouster_adaptive.yaml`，关闭 WEG 时使用 `mcd_ouster.yaml`。阈值需结合数据验证。选型建议：实时性优先时推荐仅开启 WEG，存在较大室内外尺度变化或更看重全局精度时优先考虑自适应采样；两者同时开启在白天取得最佳平移 ATE，但耗时高于仅 WEG。详见 [组合对比报告](docs/weg_lio_experiment_summary.md)。

另开终端可实时查看每轮增量的有效平面数量与最小特征值：

```bash
ros2 run weg_lio plot_observation_count.py --history 2000 --refresh-ms 100
ros2 topic echo /lio/observation/count
```

### 输出与 Session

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

Session 目录必须不存在，请每次使用新目录。先停止 bag，等待后端处理完成，再在 RPGO 终端正常 Ctrl-C，等待 Session 与地图保存完成，最后关闭前端。强制终止不能保证输出完整。Session 和优化地图均不是动态物体或失效地图点剔除结果。

运行中保存地图：

```bash
ros2 service call /lio_slam/save_optimized_map std_srvs/srv/Trigger '{}'
```

### 2D 栅格地图转换（可选）

`src/Map` 中的 `mapconversion` 把 OctoMap 3D 体素地图转换为 2D 占据栅格、高度图与坡度图，供地面/空中机器人规划使用。需先安装 `ros-humble-octomap`、`ros-humble-octomap-msgs`、`ros-humble-octomap-ros` 与 `ros-humble-octomap-server`，并编译对应包（首次或新增 launch 文件后执行）：

```bash
colcon build --packages-select mapconversion_msgs mapconversion
```

在 SLAM 运行期间另开终端启动（用前端点云构建体素地图，依赖 `map → world` TF）：

```bash
source install/setup.sh
ros2 launch mapconversion octomap_map_conversion.launch.py \
  cloud_topic:=/lio/cloud_world_dense \
  frame_id:=map resolution:=0.2 use_sim_time:=true
```

输出 `/mapUGV`、`/mapUAV`（`nav_msgs/OccupancyGrid`）、`/heightMap`、`/slopeMap` 及 RViz 可视化话题。仅运行前端、没有回环后端时 TF 中没有 `map → world`，可改用 `frame_id:=world`。`resolution`、`minimum_z`、`max_slope_ugv`、`minimum_occupancy` 等参数见 `src/Map/README.md`；2D 路径转 3D 路径使用 `path_conversion.launch.py`。

可视化 2D 地图（数据包回放时加 `use_sim_time:=true`）：

```bash
ros2 launch mapconversion map_view.launch.py use_sim_time:=true
```

也可以在已有的 RViz 中加入 `OccupancyGrid`/`Map` 显示并订阅 `/mapUGV` 或 `/mapUAV`（Fixed Frame 设为 `map`，Durability 用 `Volatile`）。`/visualization_floor_map`、`/visualization_ceiling_map`、`/visualization_slope_map` 是 costmap 编码的热力图，仅在有人订阅时才发布。

## 基准结果

### MCD：Super-LIO、GenZ-LIO 与 WEG-LIO

加粗表示同一序列中各指标的最佳实测值，平均和峰值内存分别比较。

| MCD 序列 | 算法 | 平移 ATE (m) ↓ | 旋转 ATE (°) ↓ | 平均耗时 (ms/帧) ↓ | 处理速度 (帧/s) ↑ | 平均 / 峰值 RSS (MiB) | 平均等效逻辑核 |
|---|---|---:|---:|---:|---:|---:|---:|
| 白天 NTU Day 10 | Super-LIO（1×） | 1.4947 | **2.1537** | 12.36 | 80.89 | **272.7** / **434.9** | 0.87 |
| 白天 NTU Day 10 | GenZ-LIO（离线全速） | 1.8667 | 2.4065 | 144.00 | 6.94 | 3262.6 / 5877.4 | 3.64 |
| 白天 NTU Day 10 | WEG-LIO（1×） | **1.2529** | 2.1925 | **8.19** | **122.11** | 282.0 / 441.5 | **0.53** |
| 夜间 NTU Night 04 | Super-LIO（1×） | **1.3829** | **1.4203** | 11.70 | 85.48 | **248.9** / **434.9** | 0.86 |
| 夜间 NTU Night 04 | GenZ-LIO（离线全速） | 1.4862 | 1.6651 | 131.60 | 7.60 | 2769.6 / 5035.5 | 3.51 |
| 夜间 NTU Night 04 | WEG-LIO（1×） | 1.5112 | 1.5270 | **7.68** | **130.22** | 272.8 / 453.2 | **0.52** |

**精度**使用三条历史轨迹共同覆盖的 Ouster IMU 真值时间戳，白天 3043 个、夜间 2811 个。位置线性插值，姿态使用 SLERP，最大插值间隔 0.2 s。分别做 SE(3) 刚体对齐，保留原始尺度，表中 ATE 为 RMSE。白天 WEG-LIO 平移误差最低，夜间 Super-LIO 平移误差最低，两条序列均为 Super-LIO 旋转误差最低。

**速度与资源**来自各算法的历史运行和 GenZ-LIO 全包补测。Super-LIO 使用自适应采样、关闭 WEG 选点，WEG-LIO 使用[激进早停](docs/weg_lio_experiment_summary.md)，两者均按 1 倍速 ROS 2 回放。GenZ-LIO 0.1.2 离线全速直接读取数据包。平均耗时取各自内部计时，处理速度按 1000 除以平均毫秒数换算。RSS 为进程常驻内存，平均等效逻辑核为进程 CPU 时间除以墙钟时间。离线运行包含读包开销，1 倍速节点包含等待输入的时间，因此 CPU 占用不能直接用于同负载排名。各组均未开启 RViz 和回环后端。WEG-LIO 数据采集于加入 Jet 配色之前。

### 前端组合消融

在 MCD NTU day_10 / night_04 上，WEG-LIO 前端四种组合（原始 Super-LIO / +自适应采样 / +WEG / +自适应采样+WEG）的各阶段处理耗时如下（Release、1× 回放、关闭 RPGO 与 RViz，Intel i7-10750H / 16 GiB）：

![四种组合的各阶段处理耗时](docs/images/combination_compare_timing.png)

WEG 选点是主要收益来源：白天四阶段总处理从 13.926 ms 降至 5.320 ms，夜间从 11.724 ms 降至 5.093 ms；仅自适应采样在两条序列上均明显改善 ATE，但降采样阶段耗时增加。完整数据与精度 / 资源分析见 [组合对比报告](docs/weg_lio_experiment_summary.md)。

## 排查与文档

- **没有里程计** — 核对 `sensor_config`、雷达类型、LiDAR / IMU 话题与时间戳，先确认前端可单独运行。
- **使用 bag 时间** — 前端、后端与 RViz 设置 `use_sim_time:=true`，播放器附带 `--clock`。
- **RViz 无地图** — 核对 Fixed Frame 为 `map`、TF 链 `map → world → imu`、点云话题及 QoS。
- **回环少或被拒绝** — 先核对描述子视场与外参，再检查配准覆盖率与 PCM 日志，不要仅为增加回环数放宽门限。
- **GTSAM 符号错误** — 检查编译头文件、链接库与运行库是否同一版本，清理本工作区构建产物，不能复用旧工作区安装目录。
- **相对路径或变量为空** — 从工作区根目录运行。

进一步阅读：

- [WEG-LIO 实验总结报告（WEG 选点 / 自适应采样 / RPGO / NarrowWide）](docs/weg_lio_experiment_summary.md)
- [WEG-LIO 前端与参考地图重定位](src/Location/WEGLIO/README.md)
- [前端结构与维护约定](src/Location/WEGLIO/REFACTOR.md)
- [RPGO 回环、图优化与配置](src/RPGO/README.md)
- [工具说明](tools/README.md)

## 致谢与引用

WEG-LIO 直接建立在以下开源工作之上，感谢原作者与贡献者：

- [Super-LIO](https://github.com/Liansheng-Wang/Super-LIO) — 前端基础
- [GenZ-LIO](https://github.com/cocel-postech/genz-lio) — 自适应体素下采样
- [DALIO](https://github.com/hku-mars/DALIO) — 退化感知观测选择与弱方向抑制
- Kimera-RPGO、Scan Context、SOLiD、small_gicp、KISS-Matcher — 回环、描述子与配准组件

各模块保留原有许可与版权声明，许可证见各源码目录（`src/Location/WEGLIO/LICENSE`、`src/RPGO/LICENSE`、`src/Descriptor/SOLID/LICENSE` 等）。

本项目目前没有独立论文。若在研究中使用了 WEG-LIO，请引用其直接来源，例如 DALIO：

```bibtex
@article{zhu2026dalio,
  author  = {Zhu, Haoda and Zhu, Fangcheng and Fang, Yuhao and Han, Jiale
             and Ren, Yunfan and Liang, Siqi and Yin, Longji and Mei, Jie
             and Zhang, Fu},
  title   = {{DALIO}: Degeneracy-Aware, Efficient {LiDAR}-Inertial Odometry
             With Adaptive Multiresolution Mapping},
  journal = {IEEE/ASME Transactions on Mechatronics},
  year    = {2026},
  pages   = {1--12},
  doi     = {10.1109/TMECH.2026.3743676}
}
```
