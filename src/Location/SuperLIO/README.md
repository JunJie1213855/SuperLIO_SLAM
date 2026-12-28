# SuperLIO 前端与参考地图重定位

ROS 2 Humble 的 LiDAR/IMU 实时定位建图与参考地图重定位。回环的算法、头文件、源文件、ROS 节点、消息、配置和测试已全部迁入独立的 [RPGO 包](../../RPGO/README.md)。

局部体素地图发布到 `/lio/local_map`，有订阅时以约 1 Hz 更新。在线回环输入仍使用 `/lio/odom` 与逐帧去畸变点云。

## 模块

- `src/lio/LioFrontend.cpp`：独立于 ROS 的传播、去畸变、采样和地图更新。
- `src/lio/PlaneObservationModel.cpp`：普通与 DALIO 点到面迭代观测，共用平面和雅可比计算。
- `src/lio/super_lio.cpp`：普通节点编排、生命周期、输出和地图记录连接。
- `src/lio/ESKF.cpp`：18 维状态和协方差、预测与观测更新。
- `src/lio/super_lio_reloc.cpp`：局部地图初始化、异步参考地图配准、状态及协方差坐标变换、参考地图跟踪。
- `src/lio/RelocationRegistration.cpp` 通过 RPGO 接口调用 KISS-Matcher 粗配准和 small_gicp 精配准。
- `src/ros/ROSWrapper.cpp`：传感器输入、标准点云/里程计输出、TF 和诊断。

模块边界、C++20 用法、数据生命周期、兼容修正及性能脚本见 [重构与维护约定](REFACTOR.md)。自有头文件中的类与重要结构体提供功能、核心 API、边界及使用示例。

这里不再维护回环关键帧、Scan Context 检索、位姿图或回环工作线程。RPGO 不回写 SuperLIO 的滤波状态。

## 构建与运行

在仓库内启动 Bash，先将 `LIVOX_INSTALL` 设为 Livox 驱动的安装目录，例如 `export LIVOX_INSTALL="/path/to/livox/install"`。 [第三方依赖](../../../thirdparty/README.md)

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
source "${LIVOX_INSTALL:?请先设置 Livox 驱动的 install 目录}/setup.bash"
colcon build --executor sequential --packages-select rpgo super_lio_slam
source "$WS_DIR/install/setup.bash"
```

选择与雷达、IMU 和外参匹配的 YAML。在节点终端启动前端。

```bash
SENSOR_CONFIG="/path/to/sensor.yaml"
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$SENSOR_CONFIG" use_sim_time:=true rviz:=true
```

在另一个已加载同一工作区的终端回放 ROS 2 bag。

```bash
BAG_DIR="/path/to/rosbag2_directory"
ros2 bag play "$BAG_DIR" --clock
```

接实时传感器时设 `use_sim_time:=false`。回环配置和运行见 [RPGO](../../RPGO/README.md)。算法与数据流见 [前端和回环实现](../../../docs/1.lio_loop_rpgo.md)。 `downsample_mode` 可用 `fixed` 或 `adaptive`。

Unitree L1 使用 `config/common/unitree_l1.yaml`，UrbanNav 使用 `config/common/urbannav.yaml`。联用 RPGO 时，在前端设置 `rviz:=false`，由 RPGO 打开 `superlio.rviz`。 [Unitree 示例](../../../docs/quickstart.md#二unitree-四阶段流程) · [UrbanNav 示例](../../../docs/quickstart.md#三urbannav-在线回环与地图保存)

## 输入输出

### MCD NTU OS1-128

MCD 重定位可使用 `imu_initialization_mode:=dynamic`，并加载
`config/relocation/mcd_dynamic.yaml`。该模式用连续扫描 GICP 估计短时运动，
结合原始 IMU 的旋转、位置和速度约束估计初速度、重力与零偏。
默认至少积累 3 秒和 12 帧，使用 0.5 m 初始化体素。
加速度零偏带 0.3 m/s² 标准差的显式先验，运动不足以完全区分重力和零偏时估计会受该先验影响。
IMU 时间缺口、扫描配准失败或联合残差超限时继续收集窗口。
日志依次为 `DYNAMIC_INITIALIZING`、`LOCAL_TRACKING`、`WORLD_MAP_TRACKING`。
真实 MCD 的完整全局重定位效果尚待完整验证。


`config/common/mcd_ouster.yaml` 用于 `/os_cloud_node/points` 和 Ouster 自带的
`/os_cloud_node/imu`，与原有 Livox/VN100 的 `MCD_ATH.yaml` 不同。
NTU 使用官方 ATV 标定。雷达到 Ouster IMU 的平移为
`[-0.006253, 0.011775, -0.007645]` 米，旋转为单位阵。

MCD Ouster 的头时间戳为扫描终点，逐点 `t` 是相对起点的纳秒时间。
设置 `lio.sensor.ouster_stamp_at_end: true` 与 `lio.sensor.scan_period: 0.1` 后，
读取器按 `header - 0.1 + t/1e9` 计算点时间。该开关默认关闭，其他 Ouster 配置沿用起点语义。

```bash
# 工作区根目录，两个终端先 source install/setup.bash
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$PWD/src/Location/SuperLIO/config/common/mcd_ouster.yaml" \
  use_sim_time:=true rviz:=false

# 另一终端
ros2 bag play /home/ros/dataset/MCD/ntu_day_10_os1_128 \
  --clock --rate 0.75 --read-ahead-queue-size 300
```

该配置关闭地图显示和保存，用于纯前端轨迹测试；里程计输出仍为 `/lio/odom`，
其位姿对应 Ouster IMU。评估 `pose_inW.csv` 前，须用 `atv_calib.yaml` 把官方
VN100 body 真值变换到同一个 Ouster IMU 坐标系；`spline.csv` 的控制点不能直接作为逐帧真值。

开启 PD 自适应采样时，改用 [mcd_ouster_adaptive.yaml](config/common/mcd_ouster_adaptive.yaml)。
该配置初始尺度 0.5 米，范围 0.02–1.0 米，目标点数 1000–4000；
其余设置与固定 MCD 配置一致。自适应模式使用尺度 `d` 估计、`d/2` 入图，
日志会显示实际估计点数、入图点数及尺度变化；点数目标为软约束。

实验性 DA-LIO 使用 [mcd_ouster_dalio.yaml](config/common/mcd_ouster_dalio.yaml)。
它与固定 MCD 配置相同，仅打开 `lio.dalio.enable`，当前阈值为 30、批大小为 256。
自适应采样与 DA-LIO 同时开启时使用
[mcd_ouster_adaptive_dalio.yaml](config/common/mcd_ouster_adaptive_dalio.yaml)。

传感器配置支持 Livox、Velodyne、Robosense、Unitree 等。点云逐点时间、IMU 同步和 LiDAR/IMU 外参应正确。启动需短暂静止或低动态初始化。

- `/lio/odom`：扫描更新后的连续位姿。
- `/lio/imu/odom`：IMU 预测位姿。
- `/lio/cloud_world`：里程计世界系当前扫描，可直接接 RPGO 的 `cloud_coordinates=odom` 输入。
- `/lio/cloud_world_dense`：启用 dense 输出时的完整去畸变扫描。
- `/lio/observation/points`、`/lio/observation/metrics`：点到面残差和观测统计。
- `/lio/observation/count`：每次 ESKF 增量求解所采用的有效点到面观测数（DALIO 下为方向投影前的关联数），以及 DALIO 实验路径的最小特征值，类型 `super_lio_slam/msg/ObservationCount`。普通路径的 `min_eigenvalue` 为 `NaN`。

前端 TF 为 `world → imu`。回环后端独立发布 `map → world`。点云、位姿和 TF 保留传感器时间，重播到过去或更换会话时重启节点。

## 实时查看每次增量的观测数

正常启动 SuperLIO 后，另开终端运行：

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source install/setup.sh
ros2 run super_lio_slam plot_observation_count.py --history 2000 --refresh-ms 100
# 查看原始消息：
ros2 topic echo /lio/observation/count
```

蓝线为实际参与求解的点到面标量残差数，灰色虚线为降采样后的输入点数。横轴按收到的每次增量递增，同一扫描内的多次迭代分别保留；标题显示扫描时间、扫描序号和迭代序号。窗口保留最近 `--history` 个样本，GUI 刷新频率不改变 ROS 接收频率。

计数在每轮线程归并完成、ESKF 计算增量之前发布，包含零观测的实际迭代；它排除了未通过平面/残差检查的点和 IMU 先验。初始化阶段、空扫描没有执行观测增量求解时不发布。提前收敛后不补发剩余迭代。`scan_id` 从 1 开始，`iteration` 在每次扫描内从 1 开始，`header.stamp` 为扫描结束的传感器时间。仅订阅此话题不会开启完整残差点云复制。

脚本依赖 `rclpy`、matplotlib 和桌面图形环境，可通过 `sudo apt install python3-matplotlib python3-tk` 安装绘图库和 Tk 后端。也可以从源码运行 `/usr/bin/python3 src/Location/SuperLIO/scripts/plot_observation_count.py`，其他参数见 `--help`。

按传感器时间实时查看观测数和 DALIO 最小特征值，使用工作区工具：

```bash
python3 tools/online_view_metrics.py --config tools/configs/metrics.yaml
```

它在同一话题上订阅 `min_eigenvalue`，上图为有效点到面观测数和输入点数，下图为 DALIO 最小特征值随传感器时间的变化；未开启 DALIO 时该字段为 `NaN`，曲线留空。话题、字段、显示区域、时间窗口和开关均由 [configs/metrics.yaml](../../../tools/configs/metrics.yaml) 配置，其中 DALIO 参考线应改为实际使用的 `lio.dalio.min_eigenvalue`。详见 [工具说明](../../../tools/README.md)。

## 已有地图重定位

```bash
SENSOR_CONFIG="/path/to/sensor.yaml"
REFERENCE_MAP="/path/to/reference_map.pcd"
ros2 launch super_lio_slam relocation.launch.py \
  sensor_config:="$SENSOR_CONFIG" \
  map_path:="$REFERENCE_MAP" use_sim_time:=true rviz:=true
```

重定位使用参考 PCD 和生成它的 RPGO Session。默认读取 PCD 同目录下的 `session/`。SOLiD 先检索候选关键帧，KISS-Matcher 粗配准通过后，在候选附近裁剪参考 PCD 并用 small_gicp 精配准。验收成功后切换到参考地图跟踪。

以下示例显式指定 Session，适用于 Session 与 PCD 分开存放的情况。

```bash
export WS="$(git rev-parse --show-toplevel)"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export SENSOR_CONFIG="/absolute/path/to/sensor.yaml"
export RELOCATION_CONFIG="$WS/src/Location/SuperLIO/config/relocation/relocation.yaml"
export REFERENCE_MAP="/absolute/path/to/reference_map.pcd"
export REFERENCE_SESSION="/absolute/path/to/session"
ros2 launch super_lio_slam relocation.launch.py \
  sensor_config:="$SENSOR_CONFIG" relocation_config:="$RELOCATION_CONFIG" \
  map_path:="$REFERENCE_MAP" reference_session:="$REFERENCE_SESSION" \
  use_sim_time:=true rviz:=true
```

在 [relocation.yaml](config/relocation/relocation.yaml) 中，`coarse_registration_method` 默认且只接受 `kiss_matcher`。`kiss_matcher_voxel_size_m` 默认 `0.5` 米，控制 KISS-Matcher 内部采样尺度和特征邻域。`kiss_matcher_max_correspondences` 默认 `1000`，限制特征对应点数量。粗解按 `coarse_residual_threshold_m`、`coarse_min_inliers`、`coarse_min_inlier_ratio` 和 `coarse_max_inlier_rmse_m` 验收，通过后进入 GICP。使用旧自定义配置时，按 [粗配准配置迁移](../../RPGO/README.md#旧粗配准配置迁移) 更新参数。

精配准默认使用 small_gicp 的 CPU GICP。可在 `config/relocation/relocation.yaml` 选择 `gicp`、`gicp_st` 或 `vgicp`，并调整线程数和 VGICP 体素尺寸。

默认状态流程为 `WAITING_FOR_IMU_ORIENTATION → LOCAL_TRACKING → WORLD_MAP_TRACKING`，通过 `/lio/relocation/status` 发布。收到有效 IMU 姿态即可启动局部建图。

重定位前，RViz 显示黄色局部地图、当前扫描和局部轨迹，默认视角使用 `world`，启动时即可显示参考地图。成功接管参考地图后，局部预览清除，显示参考地图和校正后的轨迹，场景文字、终端 `Relocation succeeded: method=kiss_matcher` 与 `WORLD_MAP_TRACKING` 状态标绿。启动时的 `Relocation coarse profile` 用于确认配置，最终成功以接管日志为准。

当前 YAML 将 `relocation.visualize_reference_before_alignment` 设为 `true`，可提前显示参考地图。参考地图按 Transient Local QoS 发布，晚打开 RViz 也能收到。

[重定位实现](../../../docs/5.relocation.md)及[协方差推导](../../../docs/relocation_math.md)；[完整运行流程](../../../docs/quickstart.md)。

<a id="parameters"></a>
## 执行入口与参数说明

执行命令见上方“构建与运行”和“已有地图重定位”。通用入口为
`ros2 launch super_lio_slam lio.launch.py sensor_config:=<传感器YAML>`；
参考地图定位使用 `relocation.launch.py`。Launch 非空覆盖项优先于对应 YAML。

| Launch 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `sensor_config` | `config/common/robosense_airy.yaml` | 点云、IMU、外参及滤波器配置 |
| `downsample_mode` | 空 | 沿用 YAML；或指定 `fixed` / `adaptive` 采样模式 |
| `use_sim_time` | `false` | 使用 `/clock`；回放 bag 时配合 `--clock` |
| `rviz` | LIO `false`，重定位 `true` | 是否打开 RViz |
| `log_level` | `info` | 节点日志级别 |
| `imu_initialization_mode` | 空值，沿用 YAML | `dynamic` 点云/原始 IMU 联合初始化、`stationary` 静止初始化、`imu_orientation` 姿态输入初始化 |
| `window_size` | 空值，YAML 默认 20 | 最近成功跟踪的入图点云帧数，整数 1–1000；如 `window_size:=5` |
| `relocation_config` | `config/relocation/relocation.yaml` | 重定位入口的配准参数文件 |
| `coarse_registration_method` | 空值，使用重定位 YAML | 粗配准方法为 `kiss_matcher` |
| `reference_session` | YAML 路径或 PCD 同目录的 `session/` | 用于全局地点检索的 RPGO Session，与参考 PCD 使用同一坐标系 |
| `map_path` | 空 | 重定位入口覆盖参考 PCD 路径；空值沿用配置 |
| `rviz_config` / `rviz_log_level` | `relocation.rviz` / `warn` | 重定位窗口的配置路径与日志级别 |

常用 YAML 字段见 [Unitree 配置](config/common/unitree_l1.yaml)：

| YAML 参数 | 含义 |
| --- | --- |
| `lio.ros.lidar_topic` / `lio.ros.imu_topic` | 输入点云和 IMU 话题 |
| `lio.sensor.lidar_type` / `lio.sensor.scan_line` | 传感器读取器编号及线数，按实际雷达选择 |
| `lio.sensor.timestamp_unit` | 点时间单位；Unitree 配置中 `0` 表示秒 |
| `lio.sensor.blind` / `lio.sensor.maxrange` | 最近、最远有效距离，米 |
| `lio.sensor.filter_rate` | 点过滤间隔 |
| `lio.downsample.mode` | `fixed` 固定尺度或 `adaptive` 自适应采样 |
| `lio.sensor.enable_downsample` / `lio.sensor.voxel_fliter_size` | 是否启用扫描采样及体素尺寸，米；保留源码字段拼写 |
| `lio.extrinsic.lidar_imu` | LiDAR 到 IMU 的外参：`[tx,ty,tz,R11,...,R33]`，米，旋转行优先 |
| `lio.hash_map.vox_resolution` | 局部地图体素尺寸，米 |
| `lio.kf.kf_max_iterations` / `lio.kf.kf_quit_eps` | ESKF 最大迭代数及停止阈值 |
| `lio.output.dense` | 是否发布完整去畸变扫描 |

重定位的 `window_size` 默认 20，表示局部地图保留最近 20 个成功跟踪的去畸变点云帧。
每帧保存对应的 `T_S_I`，窗口移出旧帧后按保留帧重建局部匹配地图。
配准快照和黄色预览也使用这一窗口，局部坐标系 S 的原点和位姿连续。
启动可追加 `window_size:=10`，或在重定位 YAML 的 `ros__parameters` 下填写 `window_size: 10`。
配准日志的 `frames` 为本次窗口帧数，最多为 `window_size`。
该参数按帧数限制地图，时间跨度取决于成功跟踪帧率。

动态初始化参数放在重定位 YAML 的 `ros__parameters` 下。MCD 示例见
[配置](config/relocation/mcd_dynamic.yaml) 和 [Quickstart](../../../docs/quickstart.md#mcd-运动片段动态初始化与窗口重定位)。

| YAML 参数 | 默认值 | 含义 |
|---|---|---|
| `relocation.dynamic_init_duration_s` | 3.0 | 联合初始化最短观测时长，秒，须大于 0 且不超过 8 |
| `relocation.dynamic_init_min_frames` | 12 | 联合初始化最少扫描数，整数 6–80 |
| `relocation.dynamic_init_voxel_m` | 0.5 | 初始化扫描间 GICP 的点云体素尺寸，米 |
| `relocation.initial_accel_bias_m_s2` | `[0,0,0]` | dynamic 模式的加速度零偏先验均值；先验标准差为 0.3 m/s² |

初始化的短时观测窗口和局部建图的 `window_size` 分别控制两个阶段。
整体状态、检索与配准流程见 [重定位指南](../../../docs/5.relocation.md)。

[重定位 YAML](config/relocation/relocation.yaml) 中，`relocation.session_candidates` 控制每轮最多验证的候选数，默认 4。粗配准通过后按 `relocation.session_crop_radius_m` 裁剪参考图，默认 45 m。`relocation.reference_map_voxel_size_m` 控制地图加载时的采样尺寸，`0` 关闭。
配准算法、线程和设备参数见 [RPGO 参数说明](../../RPGO/README.md#parameters)。
观测数绘图的 `--topic` 指定消息话题，`--history` 保留最近样本数，
`--refresh-ms` 为界面刷新间隔（毫秒），不改变消息接收频率。

### 移动片段使用已有 IMU 姿态启动

重定位默认使用 `imu_orientation` 模式，可从 UrbanNav 的 `session-2` 等移动片段直接启动。UrbanNav 的 `/imu/data` 提供融合姿态。消息四元数必须有效，`orientation_covariance[0]` 应非负，姿态应把 IMU 机体系转到 Z 轴向上的坐标系。首帧采用距离扫描结束不超过 0.1 秒的 IMU 姿态，后续使用原有 IMU 传播、LiDAR 观测和 KISS-Matcher/GICP 重定位流程。

```bash
export WS=/home/ros/ros_ws/LIO-SLAM-ROS2
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export SUPERLIO_WARN_MISSING_TIME=0
export SENSOR_CONFIG="$WS/src/Location/SuperLIO/config/common/urbannav.yaml"
export RELOCATION_CONFIG="$WS/src/Location/SuperLIO/config/relocation/relocation.yaml"
export REFERENCE_MAP="$WS/maps/urbannav/se3_teaser/optimized_map.pcd"
ros2 launch super_lio_slam relocation.launch.py \
  sensor_config:="$SENSOR_CONFIG" relocation_config:="$RELOCATION_CONFIG" \
  map_path:="$REFERENCE_MAP" \
  use_sim_time:=true rviz:=true
```

此模式的零偏和初速度从 `relocation.initial_gyro_bias_rad_s`、`relocation.initial_accel_bias_m_s2`、`relocation.initial_velocity_local_m_s` 读取，默认零值。初速度在局部 S 系，零偏在 IMU 系。已知标定和初速度时应填写实际值，运动中启动的精度受这些初值影响。参考地图重力对齐提供目标坐标系的重力方向，当前 IMU 姿态由消息提供。

没有有效姿态消息时，默认模式显示 `WAITING_FOR_IMU_ORIENTATION`。加载有效初值后进入 `LOCAL_TRACKING`。显式选择 `stationary` 时可使用静止样本估计姿态与陀螺仪零偏。

## 实验：GenZ 采样 + DALIO 批选择与方向抑制

推荐方案：如果没有比较极端的狭窄场景，推荐采用 Super-LIO + DALIO 批选择与方向抑制即可，如果存在较大的室内和室外尺度变化，推荐采用 Super-LIO + GenZ-LIO 自适应滤波。详情依据参考报告 [性能报告](docs/superlio_combination_compare.md)。

仅 SuperLIO 前端支持此实验分支，默认关闭。现成的 [vlp16_narrowide_dalio.yaml](config/common/vlp16_narrowide_dalio.yaml) 开启实验模式；普通 `vlp16_narrowide.yaml` 保持关闭。工作区根目录运行：

```bash
source install/setup.sh
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$PWD/src/Location/SuperLIO/config/common/vlp16_narrowide_dalio.yaml" \
  use_sim_time:=true rviz:=true
```

LiLOC Session A 可直接使用 [liloc_dalio.yaml](config/common/liloc_dalio.yaml)：与 `liloc.yaml` 的传感器、自适应采样和输出配置一致，开启分批选点与退化方向抑制，阈值 20、每批 256 点、密集候选池上限 8000 点。

在其他传感器 YAML 的 `ros__parameters` 下同样可以添加：

```yaml
lio.downsample.mode: adaptive
lio.dalio.enable: true
lio.dalio.min_eigenvalue: 20.0
lio.dalio.batch_size: 256
lio.dalio.dense_max_points: 8000
```

使用未加权 6×6 位姿 `H^T H` 的最小特征值决定是否继续处理候选批次；不使用条件数、特征值比例或其他退化判据。该最小值同步写入每轮 `ObservationCount.min_eigenvalue`；普通路径为 `NaN`。256 是每批候选点数，不是有效残差数。固定种子打乱候选顺序，以减轻体素哈希遍历顺序偏置。

初次线性化信息不足时，用更密的 d/2 入图点云替换候选池（最多 8000 点），重新选择，不重复累计两个分辨率。后续迭代若选中前缀信息下降，先使用池中全部候选，再按同一特征值门限投影雅可比；被移除的敏感度通过传播先验协方差膨胀逐行噪声。整个扫描仅调用一次 `UpdateObserve()`；该调用内部按 `lio.kf.kf_max_iterations` 执行多轮重线性化与状态增量求解，达到收敛门限时可提前退出；地图仍使用原有完整视场入图云。此处逐行噪声模型是实验近似，不保证长期退化下不漂移。

日志 `DALIO` 输出候选池大小、已选候选数、有效平面数、是否切换密集池、最小特征值和弱方向数。`/lio/observation/count` 持续输出每轮关联有效平面数（投影前），不是可靠方向数。存在订阅者时，实验分支也发布 `/lio/observation/points` 和 `/lio/observation/metrics`：点云包含投影前的有效关联平面点，诊断中的雅可比是经方向投影后的值，`information` 为对应行的 `1/variance`。关闭 `lio.dalio.enable` 恢复原有路径。修改启动参数后须重启；阈值 20 是复现实验起点，尚未通过真实数据标定。

候选点面关联在 TBB 中并行执行，合并时保持原有的确定性打乱顺序；批次循环和每批后的特征值判断仍为串行，以保留阈值早停语义。迭代内重关联和逐行信息累加也为并行，状态迭代本身仍按顺序执行。真实数据对比仍应同时检查轨迹误差、弱方向持续时间和处理耗时。

## 处理时间统计

将 `lio.eva.timer: true` 后，节点会在进程退出时打印每个阶段的 `average`、`called times`、`median`、`p95`、`max` 和 `total`。计时使用单调时钟，只统计已进入正常扫描处理的帧，不包含启动初始化。

| 标签 | 统计内容 |
| --- | --- |
| `undistort` | IMU 传播与逐点运动补偿 |
| `downsample_avg` | 自适应/固定降采样 |
| `batch_select` | DALIO 更新前的初始分批选点（批内点面关联并行，批次循环串行）；普通路径无此阶段 |
| `state_estimation` | 一次 `kf_->UpdateObserve()` 迭代更新，包含其内部并行点面关联、矩阵构建和 ESKF 更新 |
| `map_update` | 当前扫描降采样点插入局部体素地图 |
| `Observe` | `Observe()` 或 `ObserveDalio()` 的总时间 |
| `StateProcess` | `undistort`、`downsample_avg`、`Observe`、`map_update` 的总时间 |
| `Output` | 里程计、点云发布和可选地图缓存写入 |

DALIO 迭代过程中因信息下降而触发的额外补选和密集池替换计入 `state_estimation`，不计入 `batch_select`。比较两种算法时应使用相同数据、回放倍率、线程配置和日志级别，并避免同时打开 RViz 或逐点观测订阅，以免诊断发布改变 DALIO 的处理时间。
