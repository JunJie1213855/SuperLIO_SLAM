# RPGO

独立的松耦合回环与位姿图优化库。核心依赖 Eigen、PCL、small_gicp、Scan Context、SOLiD 和 GTSAM；PCM 与求解器源码已由 Kimera-RPGO 移植并内置；不依赖 ROS、SuperLIO、IMU 状态或前端内部地图。ROS 2 适配层是同名的独立 `rpgo` 包。

工作区路径为 `src/RPGO`。可直接运行的 SuperLIO / SE3LIO 启动、bag 播放与地图保存步骤见 [Quickstart 在线回环示例](../../docs/quickstart.md#三urbannav-在线回环与地图保存)。通过 [独立描述子配置](#描述子独立配置) 选择 SC/SOLiD，通过 `session_dir` 启用 Session 录制。录制目录在正常退出时完成；默认分箱格式支持现有离线对齐，自定义几何的限制见配置说明。见 [四阶段流程](../../docs/quickstart.md#二unitree-四阶段流程)。

## 目录与职责

```text
RPGO/
  include/rpgo/core/              通用 API、图适配器与求解器头文件
  include/rpgo/outlier/           PCM 与外点筛选接口
  include/rpgo/max_clique_finder/ 最大团搜索头文件
  include/rpgo/utils/             几何、图与日志工具头文件
  src/core/                      后端、配准、地图、图适配器及求解器
  src/max_clique_finder/          最大团搜索实现
  src/utils/                     日志和图工具实现
  licenses/                      移植代码的许可、版权及来源说明
  ros2/include/      ROS 节点头文件
  ros2/src/          标准话题/关键帧输入、时间同步、TF、可视化、保存服务
  ros2/msg/          RPGO 自己的 KeyFrame 消息
  ros2/launch/       RPGO 独立启动入口
  config/            后端、室内/室外配准与适配参数
  test/              无 ROS 的集成测试
  examples/          独立 find_package(rpgo) 外部 LIO 消费示例
```

源码位于 `src/RPGO`。工作区从 `src/` 自动发现该包。Scan Context 源码位于 `src/Descriptor/SC`，small_gicp 位于根目录的 `thirdparty/small_gicp`。可通过 CMake 参数 `RPGO_THIRD_PARTY_DIR`、`RPGO_SMALL_GICP_DIR` 或 `RPGO_KISS_MATCHER_DIR` 覆盖默认路径。 [第三方依赖](../../thirdparty/README.md)

## 精配准算法

| `registration_algorithm` | small_gicp 的 CPU 算法 |
| --- | --- |
| `gicp` | 多线程 GICP，默认 |
| `gicp_st` | 单线程 GICP |
| `vgicp` | 多线程 VGICP |

`registration_device` 使用 `cpu`。`registration_num_threads` 控制多线程算法的并行度，`registration_voxel_resolution_m` 控制 VGICP 的内部体素尺寸。
VGICP 搜索当前体素及 6 个面邻接体素，以保持跨体素边界处的对应关系。
RPGO 回环和 SuperLIO 重定位共用同一个精配准入口，使用同一套覆盖率、MSE、修正幅度和几何退化检查。

## 构建

工作区已安装 GTSAM 和 PCL 的情况下，在工作区根目录执行：

```bash
WS_DIR="$(git rev-parse --show-toplevel)"
cd "$WS_DIR"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
colcon build --executor sequential --packages-select rpgo
source "$WS_DIR/install/setup.bash"
```

只重新编译后端：`colcon build --executor sequential --packages-select rpgo`。根目录的 `colcon_defaults.yaml` 自动发现嵌套包并统一 GTSAM 路径，无需单独编译 Kimera 或手工设置库搜索路径。工作区默认编译 KISS-Matcher。
独立构建仅需直接 GICP 时可设置 `RPGO_WITH_KISS_MATCHER=OFF`。
粗配准由 `coarse_registration_method` 选择，默认 `none`。NCLT 配准配置使用 `kiss_matcher`。
离线补检工具默认一并构建，需要 yaml-cpp；仅构建核心库时可设置 `RPGO_BUILD_SESSION_RECHECK=OFF`。
离线 GUI 的 pybind11 模块默认随离线 CLI 一起构建，需要 `pybind11-dev` 与 `python3-dev`。
只构建 CLI 时可设置 `-DRPGO_BUILD_OFFLINE_PYTHON=OFF`。

PCM、求解器和最大团源码已整合到 RPGO，统一编译进 `librpgo.so`。上游来源和许可证见 [licenses](licenses/README.md)。

移植来源、原始提交、许可证和文件映射见 [licenses/README.md](licenses/README.md)。内部求解器命名空间统一为 `rpgo::detail`，最大团模块为 `rpgo::detail::FMC`；对外接口仍为 `rpgo::Backend` 等。统一使用 `rpgo/core/Backend.hpp`、`rpgo/core/Registration.hpp`、`rpgo/core/MapWriter.hpp`，所有转发头文件已移除，工作区内调用及示例均使用实际定义所在的路径。PCM 为头文件模板实现，位于 `include/rpgo/outlier/`。

纯 C++ 构建与安装（无需 source ROS）：

```bash
cmake -S src/RPGO -B build/rpgo_standalone \
  -DCMAKE_BUILD_TYPE=Release -DRPGO_BUILD_ROS2=OFF \
  -DGTSAM_DIR=/usr/local/lib/cmake/GTSAM
cmake --build build/rpgo_standalone --parallel 2
ctest --test-dir build/rpgo_standalone --output-on-failure
cmake --install build/rpgo_standalone --prefix "$PWD/install/rpgo_standalone"
cmake -S src/RPGO/examples -B build/rpgo_consumer \
  -DCMAKE_PREFIX_PATH="$PWD/install/rpgo_standalone"
cmake --build build/rpgo_consumer --parallel 2
```

## Kimera PCM 回环筛选

RPGO 仅保留三维位姿路径：`gtsam::Pose3` / `SE(3)`，包含 XYZ 和 roll/pitch/yaw 六自由度。保留 `PCM3D` 和 `PcmSimple3D`，在线后端默认使用前者；二维 PCM 参数、类型、求解分支和二维 G2O 导出代码已移除。PCM 模板显式限制为 `Pose3`。Scan Context 的极坐标矩阵仍用于描述三维点云。

默认处理链为（PCM 源码内置于 RPGO）：

```text
连续 LIO → Scan Context 候选 → small_gicp 精配准与几何验证
        → Kimera PCM3D 一致性筛选 → iSAM2 增量优化 → 校正轨迹 / 地图
```

此版本 Kimera 使用启发式最大团搜索，不保证求得数学上的全局最大团。PCM 的外点是回环约束，不是点云中的动态物体；它不能自动删除行人、车辆或过期地图点。

ROS 参数（也可直接通过 `rpgo.launch.py` 同名参数覆盖）：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `graph_solver` | `kimera_pcm` | 在线使用 PCM3D + iSAM2；`isam2` 使用 Huber + iSAM2 |
| `pcm_odom_threshold` | `-1.0` | 与原始里程计的一致性 Mahalanobis 距离门限；负数关闭此检查，避免直接否定累积漂移较大的真回环 |
| `pcm_lc_threshold` | `5.0` | 回环两两一致性的 Mahalanobis 距离门限，必须为正，不是米或弧度 |

两项门限均受里程计/回环协方差影响，`graph_*_sigma` 仍需按数据设置。PCM 模式使用高斯回环噪声计算一致性，`graph_loop_huber_k` 仅在 `isam2` 模式使用，当前未启用 GNC。

```bash
ros2 launch rpgo rpgo.launch.py graph_solver:=kimera_pcm pcm_lc_threshold:=5.0
# 使用 Huber 核处理配准通过的回环
ros2 launch rpgo rpgo.launch.py graph_solver:=isam2
```

GICP 的绿色 `Accept` 表示通过几何验收；`Loop ... Accept` 且 `Stage=GraphSelected` 表示当前被图优化器选中，红色 `Loop ... Rejected` 且 `Stage=PCMNotSelected` 表示当前未被 PCM 选中。一条孤立错误回环在没有其他证据时仍可能入选，PCM 不保证首次回环正确。新回环到来后可能重新选择一致集合；`Snapshot.loops` 和 RViz 回环线均表示当前集合，轨迹、地图和 `map_from_odom` 同步更新。

GICP 日志使用 ANSI 局部颜色和首字母大写的字段名：`Initial`、`MSE`、`Overlap`、`CurrentOverlap`、`Inliers`、`InfoRatio`、`FineMs`、`Stage`、`Algorithm`、`Device`。`Rejected` 和未达到门限的已计算指标标红；通过验收时 `Accept`、`Overlap` 和 `CurrentOverlap` 标绿。数值旁附比较符及门限，与代码的严格/非严格边界一致。尚未计算的指标显示 `N/A`；例如覆盖率检查提前拒绝时，不能把信息矩阵尚未计算的比值当作零值退化。点数不足时额外输出 `SourcePoints` / `TargetPoints` / `CurrentPoints`，修正量过大时额外输出 `RefinementTranslation` / `RefinementRotation`。通过 `tee` 保存的原始日志会保留颜色转义序列，程序解析前可先剥离 ANSI 控制码。

为保持里程计链与回环边可区分，后端仅检索非相邻历史节点。在线节点持续复用内存中的因子图和 iSAM2 状态。新关键帧只添加相邻里程计边，新回环只将 PCM 选中集合中变化的回环因子提交给 iSAM2。PCM 重选回环时，iSAM2 会移除旧集合中被撤销的因子。长序列可查看计时文件中的 `pgo` 阶段。离线 Session 补检的 `kimera_pcm` 仍使用批量 LM。

## 连接 SuperLIO 或其他 LIO

先启动所选 LIO。SuperLIO 示例：

```bash
ros2 launch super_lio_slam vlp32.launch.py rviz:=true
# 另一个终端启动 RPGO，默认使用 CPU GICP
ros2 launch rpgo rpgo.launch.py
# 选择 VGICP
ros2 launch rpgo rpgo.launch.py registration_algorithm:=vgicp
```

SE(3)-LIO 使用 `ros2 launch se3_lio run.launch.py` 启动前端，在另一个终端用 `ros2 launch rpgo rpgo.launch.py` 启动后端。UrbanNav 前端用 `urbannav.yaml`，RPGO 四类配置选择各自的 `outdoor.yaml`，前后端均设置 `use_sim_time:=true`。TF 为 `map → world → base_link`，可通过 `save_map_on_shutdown:=true` 在退出时保存地图。
前端通过 YAML 的 `lidar_type: velodyne` 选择读取器，无需按雷达类型重新编译。其 `/local/odometry` 和
`/local/cloud_registered_body` 采用相同扫描末端时间；点云已在 body 系，
`config/adapter/se3_lio.yaml` 采用 `cloud_coordinates=body`。
联用时在前端关闭 RViz，在 RPGO 中按数据集和前端选择 `adapter_config` 与 `rviz_config`。

| 数据集 | Super-LIO 适配器 | SE(3)-LIO 适配器 |
| --- | --- | --- |
| Unitree L1 | [superlio_unitree.yaml](config/adapter/superlio_unitree.yaml) | [se3_lio_unitree.yaml](config/adapter/se3_lio_unitree.yaml) |
| UrbanNav | [superlio_urbannav.yaml](config/adapter/superlio_urbannav.yaml) | [se3_lio.yaml](config/adapter/se3_lio.yaml) |

RViz 配置按前端选择。 [SE(3)-LIO RViz](ros2/rviz/se3_lio.rviz) · [Super-LIO RViz](ros2/rviz/superlio.rviz)

完整启动和播放命令见 Quickstart。 [Unitree](../../docs/quickstart.md#二unitree-四阶段流程) · [UrbanNav](../../docs/quickstart.md#三urbannav-在线回环与地图保存)

### 用自己的配置连接 LIO

按四类分别准备 YAML：从 RPGO 安装目录的 `config/` 复制 `backend/slam.yaml`、
`descriptor/sc.yaml`（或 SOLiD 配置）、`registration/loop_indoor_gicp.yaml`
（或室外配置）及 `adapter/default.yaml`。在 adapter 中填写话题、帧名和必要的外参。

```bash
ADAPTER_CONFIG="/path/to/lio_adapter.yaml"
LOOP_CONFIG="/path/to/slam.yaml"
REGISTRATION_CONFIG="/path/to/registration.yaml"
DESCRIPTOR_CONFIG="/path/to/descriptor.yaml"
RUN_DIR="$(mktemp -d)"

ros2 launch rpgo rpgo.launch.py \
  adapter_config:="$ADAPTER_CONFIG" backend_config:="$LOOP_CONFIG" \
  registration_config:="$REGISTRATION_CONFIG" descriptor_config:="$DESCRIPTOR_CONFIG" \
  session_dir:="$RUN_DIR/session" save_map_path:="$RUN_DIR/optimized_map.pcd" \
  save_map_on_shutdown:=true use_sim_time:=true
```

回放时在前端终端使用 `BAG_DIR` 变量，另一个终端执行 `ros2 bag play "$BAG_DIR" --clock`。实时运行时关闭仿真时间。处理顺序及录制格式见 [前端和回环实现](../../docs/1.lio_loop_rpgo.md)。

输入契约：

- `nav_msgs/Odometry` 为连续、未受 RPGO 校正反馈的 `T_odom_body`；header/child frame 必须与配置匹配。
- `PointCloud2` 已完成运动去畸变；时间戳对应这片点云采用的参考时刻。
- `cloud_coordinates=body`：点云已经在配置的机体系。
- `cloud_coordinates=odom`：点云在里程计世界系；适配层按同一时刻位姿逆变换回机体系。
- `cloud_coordinates=sensor`：点云在 sensor_frame_id；须在 adapter YAML 中设置真实的 `body_from_sensor=[x,y,z,roll,pitch,yaw]`，单位米/度。
- 相同时间直接使用位姿，否则用相邻里程计样本插值平移和四元数。两侧时间差须各自不超过 sync_tolerance_s；不外推。不接受时间倒退，重播/换会话时重启节点。
- 关键帧按位移、转角或时间间隔触发。回环后端无需前端提供专用消息。

若外部程序已有关键帧，也可使用 `input_mode:=keyframes`，发布 `rpgo/msg/KeyFrame` 到 `/rpgo/keyframe_input`，或直接调用 C++ API。

C++ 接口：

```cpp
rpgo::Backend backend(settings, callbacks);
rpgo::Keyframe frame;
frame.id = external_id;
frame.stamp_ns = sensor_time_ns;
frame.odom_from_body = T_odom_body;
frame.cloud = deskewed_body_cloud;
auto result = backend.ingest(frame);
backend.wait();
auto state = backend.snapshot(); // 优化轨迹、回环边、T_map_odom
backend.saveMap("optimized.pcd", 0.2);
```

库会复制/过滤输入点云，任务使用不可变快照；输入 ID 允许有间断，但必须严格递增。关键帧始终入图，排队过载仅淘汰旧检测任务。异步配准得到 `T_historical_current`，只向既有节点加边；迟到回环按最新图节点计算当前校正。停止生产者后再 wait/save/destroy。更新回调可调用 snapshot，但不能重入 ingest/wait 或销毁后端；日志回调可能从不同线程调用。

`examples` 可读取任意 LIO 导出的清单，逐行格式为 `id stamp_ns tx ty tz qx qy qz qw body_cloud.pcd`；输出合并优化地图。

## 前端位姿如何接入优化图

令 `O_i = odom_pose` 为前端原始位姿，`X_i = map_pose` 为图中的优化位姿。RPGO 保存原始位姿，通过相邻原始位姿计算里程计边，并在上一节点的优化位姿上接续新节点：

```text
里程计边测量：Z_(i-1,i) = inverse(O_(i-1)) * O_i
新节点初值：  X_i_initial = X_(i-1) * Z_(i-1,i)
当前校正：    T_map_odom = X_latest * inverse(O_latest)
后续位姿接续：X_new_initial = T_map_odom * O_new
```

这些运算均为 SE(3) 变换复合。首节点使用原始位姿并添加先验；之后的原始绝对位姿不会直接作为地图系位姿。回环更新全部图节点的 `map_pose`，保留原始 `odom_pose` 和里程计测量。异步回环返回时，校正使用图中最新节点，回环边仍连接原来的两个端点。

两种在线模式都通过 iSAM2 增量加入里程计节点。默认 `kimera_pcm` 在回环更新时执行 PCM 筛选，再把回环因子的增删交给 iSAM2。`isam2` 模式使用带 Huber 核的回环因子。

公式、数值示例与代码对应见 [关键帧与里程计图的建立](docs/loop_pgo_path.md#3-关键帧与里程计图的建立) 和 [最新 map→world 修正和前端输出](docs/loop_pgo_path.md#18-最新-mapworld-修正和前端输出)。

### 使用前端协方差为里程计边赋权

C++ SE(3)-LIO 将当前位姿的 $6\times6$ 边缘协方差随 `/local/odometry` 发布在
`pose.covariance` 中。对照实验可在原有 RPGO 启动命令追加 `graph_odom_covariance_mode:=pose_marginals`，
或在 `backend_config` 的 `ros__parameters` 中设置 `graph_odom_covariance_mode: pose_marginals`。
基线使用 `fixed`（默认）。

`pose_marginals` 在 `topics` 模式按点云时间戳读取前端协方差，转换为 GTSAM 的
机体系右扰动和旋转在前的分量顺序。相邻入图关键帧的边测量仍是
$Z_{ij}=O_i^{-1}O_j$，权重使用 $\Sigma_j+\operatorname{Ad}_{Z_{ij}^{-1}}\Sigma_i\operatorname{Ad}_{Z_{ij}^{-1}}^\top$。
这是忽略两帧互协方差的近似，轨迹共同漂移可能使后段的边被过度降权。

两个端点都需要同时间戳的有效正定协方差。任一端使用插值位姿、协方差缺失、全零或无效时，
该边使用 `graph_odom_translation_sigma` 和 `graph_odom_rotation_sigma`。输入的
`rpgo/msg/KeyFrame` 暂无协方差字段，因此 `keyframes` 模式也使用固定权重。
启动日志中的 `Odometry covariance mode` 显示当前配置的赋权模式。

此选项用于在线 PGO 和 PCM 的里程计边。首帧先验、GICP/VGICP 回环权重和 Session G2O
导出的边信息矩阵继续使用各自的固定 YAML 噪声设置。

## 输出与保存

沿用 `/lio_slam/odom`、`/lio_slam/path`、`/lio_slam/map`、`/lio_slam/loop_markers`。`/lio_slam/keyframe` 由 RPGO 发布已接收关键帧，类型改为 `rpgo/msg/KeyFrame`，可供 GLIM 导出工具录制。

`/lio_slam/odom` 在关键帧入图或回环图更新时发布最新关键帧的优化位姿，时间戳为该关键帧时间，不是每条前端里程计消息对应的高频输出。高频地图系位姿可由当前 `T_map_odom` 与同一时刻的前端位姿复合获得；历史优化轨迹和地图则逐帧使用各节点自己的 `map_pose`。

TF 为 `map_frame_id → odom_frame_id → body_frame_id`；前端负责后一段。PGO 校正仅通过第一段和优化输出体现，前端状态连续。TF 时间来自输入数据，不以墙钟推进。

```bash
MAP_PATH="/path/to/reference_map.pcd"
ros2 launch rpgo rpgo.launch.py save_map_path:="$MAP_PATH" save_map_on_shutdown:=true
ros2 service call /lio_slam/save_optimized_map std_srvs/srv/Trigger '{}'
```

先停止输入再调用保存服务。保存等待配准队列完成，使用全部保留关键帧，不受可视化帧数上限影响。正常退出可自动保存；导出采用完整写入后原子替换。

## 验证记录

见 [拆分验证记录](docs/validation.md)。


## 配置目录与分工

四个目录都提供 `indoor.yaml` 和 `outdoor.yaml`，场景示例优先使用同名的一组：

```text
config/
├── backend/
│   ├── indoor.yaml            # Unitree 室内后端
│   └── outdoor.yaml           # UrbanNav 室外后端
├── descriptor/
│   ├── indoor.yaml            # SC + SOLiD 室内几何和门槛
│   └── outdoor.yaml           # SC + SOLiD 室外几何和门槛
├── registration/
│   ├── indoor.yaml            # 室内配准，覆盖率 >90%
│   └── outdoor.yaml           # 室外配准，覆盖率 >80%
└── adapter/
    ├── indoor.yaml            # SE(3)-LIO + Unitree L1
    └── outdoor.yaml           # SE(3)-LIO + UrbanNav
```

原有 `slam.yaml`、`unitree_slam.yaml`、`sc.yaml`、`solid*.yaml`、`loop_*_gicp.yaml`
及前端专用 adapter 仍保留，供已有任务和单独调参使用。Super-LIO 的话题和坐标系
不同，使用 `adapter/superlio_unitree.yaml` 或 `adapter/superlio_urbannav.yaml`；
其余三类仍选择对应场景。不能仅凭室内/室外名称，把 SE(3)-LIO adapter 用于 Super-LIO。

### 室内 / 室外参数对比

| 参数 | indoor：Unitree 室内 | outdoor：UrbanNav 室外 | 所在目录 |
| --- | --- | --- | --- |
| SC 距离上限 `sc_distance_threshold` | `0.10` | `0.20` | `descriptor/` |
| SOLiD 最低相似度 `solid_min_similarity` | `0.99` | `0.95` | `descriptor/` |
| 优化地图坐标系候选半径 `loop_candidate_radius_m` | `10.0` m | `25.0` m | `backend/` |
| 配准对应距离 `gicp_max_correspondence_distance_m` | `1.0` m | `3.0` m | `registration/` |
| 内点判定半径 `quality_nn_radius_m` | `0.5` m | `1.0` m | `registration/` |
| 源子图覆盖率 `quality_min_source_overlap` | `0.90` | `0.80` | `registration/` |
| 当前帧覆盖率 `quality_min_current_frame_overlap` | `0.90` | `0.80` | `registration/` |
| 内点 MSE 上限 `quality_max_inlier_mse_m2` | `0.10` m² | `0.20` m² | `registration/` |

SC 距离越小越严格，SOLiD 相似度越高越严格。源码使用 `distance < threshold`、
`similarity >= threshold`；配准对覆盖率使用严格下限，因此恰好 90% / 80% 也会
被拒绝。源子图和当前帧需要**同时**通过。覆盖率按给定内点半径内的最近邻计算，
不是整个环境地图的覆盖百分比；MSE 也不是描述子距离。

室内描述子沿用 Unitree L1 的视场/量程；室外 SOLiD 沿用已有
[独立 SOLiD 的 UrbanNav 配置](../Descriptor/SOLID/slam/config/urbannav.yaml) 的视场 `[-30.67, 10.67]`°
和 `3–60` m 量程。SC 分箱保持 20×60，保留现有 `SCDs/` 兼容格式。
这些是按要求区分严格程度的起始配置，仍需用实际回环和公共结构验证效果；外参和
视场属于具体传感器，不能作为所有室内/室外数据的通用标定。

启动命令实际有 **四类配置**，每个 launch 参数对应一个子目录：

| Launch 参数 | 目录 | 管理内容 | 什么时候修改 |
| --- | --- | --- | --- |
| `backend_config` | `backend/` | 图求解器、PCM/图因子噪声、公共候选筛选、保留点云采样、队列、地图发布与保存 | 调整图优化、回环冷却/时间间隔、地图保存和显示负载 |
| `descriptor_config` | `descriptor/` | SC/SOLiD 选择、分箱、量程、视场、候选数与相似度门槛 | 切换描述子或适配雷达描述子几何 |
| `registration_config` | `registration/` | GICP 等配准算法、CPU/GPU、线程、子图窗口、对应距离、覆盖率和误差验证门槛 | 适配室内/室外几何、调整配准速度与回环验收 |
| `adapter_config` | `adapter/` | 前端输入话题、点云坐标系、帧名、外参、时间同步和关键帧选取间隔 | 更换 Super-LIO/SE(3)-LIO、数据集、话题或传感器安装 |

例如，改点云话题或 `body_from_sensor` 去 `adapter/`；改 `sc_distance_threshold`
去 `descriptor/`；改 GICP 最大迭代数去 `registration/`；改 `pcm_lc_threshold`
去 `backend/`。前端接口负责选取关键帧，后端文件中的点云采样参数负责控制
已经选中关键帧的保留点数，二者作用不同。

原先平铺在 `config/` 根目录的 YAML 已迁移到这些子目录；`adapter.yaml` 改名为
`adapter/default.yaml`。显式指定旧路径的命令需要按新目录修改，默认 launch 路径已更新。

### 描述子独立配置

通过 `descriptor_config:=` 读取描述子 ROS 参数 YAML，文件中的 `descriptor`
同时选择 `sc` 或 `solid`，无需额外传同名算法开关。未传此参数时保留旧行为：
读取原有 backend/adapter YAML 中的描述子字段，缺少的字段使用节点默认值。
`unitree_slam.yaml` 中的旧 SOLiD 字段继续保留；独立文件后加载并覆盖同名参数。

```bash
export WS=/absolute/path/to/LIO-SLAM-ROS2
export SCENE=outdoor       # Unitree 室内改为 indoor
export DESCRIPTOR=solid    # 可选 sc / solid，同一套场景配置同时包含两者参数
export RUN="$WS/maps/rpgo_${SCENE}_$(date +%Y%m%d_%H%M%S)"
source /opt/ros/humble/setup.bash
cd "$WS"
colcon build --packages-select rpgo --executor sequential
source "$WS/install/setup.bash"
ros2 launch rpgo rpgo.launch.py \
  backend_config:="$WS/src/RPGO/config/backend/$SCENE.yaml" \
  descriptor_config:="$WS/src/RPGO/config/descriptor/$SCENE.yaml" \
  registration_config:="$WS/src/RPGO/config/registration/$SCENE.yaml" \
  adapter_config:="$WS/src/RPGO/config/adapter/$SCENE.yaml" \
  descriptor:="$DESCRIPTOR" use_sim_time:=true rviz:=true \
  rviz_config:="$WS/src/RPGO/ros2/rviz/se3_lio.rviz" \
  session_dir:="$RUN/session" save_map_path:="$RUN/optimized_map.pcd" \
  save_map_on_shutdown:=true
```

前端与 bag 回放仍按 Quickstart 启动；`adapter_config` 必须匹配实际前端和数据集。
参数在启动时读取；运行中修改 YAML 或调用 `ros2 param set` 不会重建核心描述子。
更换几何配置时重启后端，并为新的录制使用新的 Session 目录。
要修改参数，先把描述子文件复制到自己的实验目录再编辑。`descriptor_config`
为空时不自动推断传感器，也不会因为 `descriptor:=solid` 自动选择 Unitree 文件。
显式 `descriptor:=...` 拥有最终优先级。场景文件同时配置 SC 和 SOLiD，因此可用
`descriptor:=sc` / `solid` 切换算法而保留本场景门槛。算法专用的 `sc.yaml`、
`solid.yaml`、`solid_unitree.yaml` 则保留原默认门槛，不自动跟随场景。

| 描述子参数 | 节点/算法专用文件默认值 | 说明 |
| --- | --- | --- |
| `sc_num_rings` / `sc_num_sectors` | `20` / `60` | SC 极坐标分箱；决定保存的 SCD 行列数 |
| `sc_max_radius` | `80.0` m | SC 最大水平半径；减小会排除远处结构 |
| `sc_lidar_height` | `2.0` m | 叠加到传感器系点高度的偏移，不会发布/修改 TF |
| `sc_candidate_count` | `10` | 比较的候选数量 |
| `sc_distance_threshold` | `0.13` | 严格距离上限；越小越严格 |
| `solid_num_range` / `solid_num_angle` / `solid_num_height` | `40` / `60` / `32` | 距离、方位、高度分箱；R-SOLiD/A-SOLiD 长度分别为前两者 |
| `solid_candidate_count` | `30` | SOLiD 候选数量 |
| `solid_min_similarity` | `0.99` | 最低相似度，取值 `[0,1]`，越大越严格；与 SC 距离阈值方向不同 |
| `solid_fov_up` / `solid_fov_down` | `2.0` / `-24.8`° | 通用起始垂直视场；Unitree 文件为 `90.0` / `0.0`° |
| `solid_min_range` / `solid_max_range` | `3.0` / `80.0` m | 距离过滤与距离分箱范围；Unitree 文件为 `0.5` / `60.0` m |
| `solid_voxel_size` | `0.4` m | SOLiD 内部降采样；Unitree 为 `0.3`，`0` 表示关闭 |

上述几何参数均已接入核心，非法分箱数、无效范围与非有限值会被拒绝。源码
继续复用 `Descriptor/SC` 和 `Descriptor/SOLID`，没有复制另一份算法。
`loop_candidate_radius_m`、时间近邻排除和配准验证仍在公共后端/配准配置中，
两种描述子都需要通过这些检查；放宽描述子门槛不等于自动接受回环。

**在线与 Session 的一致性。** 两种描述子统一在传感器坐标系提取；在线 SC/SOLiD
与 Session 导出使用相同的几何设置，yaw 初值经 `body_from_sensor` 转回机体系
后用于配准。Session 仍保存两种描述子，未选中算法的参数来自其他已加载 YAML
或节点默认值。需要自定义两套几何时，可以在同一份描述子 YAML 中同时填写
`sc_*` 和 `solid_*` 字段，再用 `descriptor` 选择在线算法。

`session.yaml` 保持 `version: 1`，新增 `descriptor_frame`、`scan_context` 和
`solid` 几何记录。在线描述子使用后端降采样点云，Session 保存的是完整有效扫描；
采样不同可能使描述子数值有差异，但坐标系和参数一致。修改几何后重新录制同一
任务的所有会话，不要把不同参数生成的描述子混用，也不要将改配置视为更新旧 Session。

**离线对齐限制。** `SCDs/` 兼容格式目前使用 `20×60`；修改 SC 分箱数后，
在线 RPGO 和 Session 导出可以运行，但依赖旧格式的下游工具需要同步配置。SOLiD 离线对齐也
必须使用与录制相匹配的分箱、视场和范围配置。当前改动没有自动把 `session.yaml`
的新元数据写入离线对齐器配置。默认分箱数保持原格式兼容。

<a id="parameters"></a>
## 独立执行与参数说明

先运行连续 LIO 前端，再在另一个加载了工作区的终端启动后端。NCLT 示例：

```bash
cd /home/ros/ros_ws/LIO-SLAM-ROS2
source install/setup.bash
RUN="$PWD/maps/rpgo_$(date +%Y%m%d_%H%M%S)"
ros2 launch rpgo rpgo.launch.py \
  backend_config:="$PWD/src/RPGO/config/backend/slam.yaml" \
  registration_config:="$PWD/src/RPGO/config/registration/loop_indoor_gicp.yaml" \
  adapter_config:="$PWD/src/RPGO/config/adapter/se3_lio_nclt.yaml" \
  descriptor_config:="$PWD/src/RPGO/config/descriptor/sc.yaml" \
  enable_loop_closing:=true graph_solver:=kimera_pcm \
  use_sim_time:=true rviz:=false \
  session_dir:="$RUN/session" save_map_path:="$RUN/optimized_map.pcd" \
  save_map_on_shutdown:=true
```

配置加载顺序为 `backend_config → registration_config → adapter_config → 非空 descriptor_config → 非空 Launch 覆盖项`。
同名参数由后者覆盖。除配置路径、显示、时钟和日志外，Launch 覆盖项默认均为空，沿用 YAML。

| Launch 参数 | 含义及有效值 |
| --- | --- |
| `backend_config` | 后端 YAML，默认 `config/backend/slam.yaml`：关键帧图、地图保存；仍兼容旧描述子字段 |
| `descriptor_config` | 独立描述子 YAML；默认空值兼容旧命令，见上面的描述子配置说明 |
| `registration_config` | 配准 YAML，默认 `config/registration/loop_indoor_gicp.yaml`；算法以文件内容为准 |
| `adapter_config` | 话题/坐标系适配 YAML，默认 `config/adapter/default.yaml`；必须与前端匹配 |
| `descriptor` | 检索描述子，`sc` 或 `solid` |
| `enable_loop_closing` | 是否进行在线闭环；关闭后仍可录制 Session |
| `coarse_registration_method` | `none` 直接精配准，`kiss_matcher` 先粗配准再精配准 |
| `session_dir` | Session 输出目录；空值关闭录制，正常退出完成位姿图 |
| `timing_dir` | 独立计时输出目录，须为新目录；留空时随 Session 写入 `session_dir/timing/` |
| `graph_solver` | 在线可选 `kimera_pcm`（PCM3D + iSAM2）或 `isam2`（Huber + iSAM2） |
| `graph_odom_covariance_mode` | `fixed`（默认）或 `pose_marginals`，从同步的前端位姿协方差近似计算在线里程计边权重 |
| `pcm_odom_threshold` / `pcm_lc_threshold` | 里程计一致性/回环两两一致性 Mahalanobis 门槛，非米/度；前者负值关闭对应检查 |
| `registration_algorithm` | `gicp`、`gicp_st` 或 `vgicp` |
| `registration_device` | `cpu` |
| `registration_num_threads` | CPU 配准线程数 |
| `registration_voxel_resolution_m` | VGICP/NDT 内部体素尺寸，米，不是输入预采样尺寸 |
| `input_mode` | `topics` 接标准点云/里程计；`keyframes` 接 RPGO KeyFrame 消息 |
| `cloud_topic` / `odom_topic` | 已去畸变点云和连续里程计话题 |
| `cloud_coordinates` | 输入点所在系，`body`、`odom` 或 `sensor` |
| `map_frame_id` / `odom_frame_id` | 全局地图系/连续里程计系 |
| `body_frame_id` / `sensor_frame_id` | 机体系/实际雷达系，需与输入和外参一致 |
| `save_map_path` | 全局 PCD 输出路径，相对路径以启动目录为基准 |
| `save_map_voxel_size` | 保存地图的体素融合尺寸，米，`0` 保留所有后端保留点 |
| `save_map_on_shutdown` | 正常退出时是否保存地图 |
| `use_sim_time` | 默认 `false`；回放时设置 `true` 并发布 `/clock` |
| `rviz` / `rviz_config` | 默认 `false` / `slam.rviz`；是否打开窗口及显示配置路径 |
| `log_level` | 默认 `info`，支持 `warn`、`error` 和 `fatal`；旧命令中的 `debug` 按 `info` 运行 |

以下在对应 YAML 中配置，不是新增 Launch 参数：

| YAML 参数 | 含义 |
| --- | --- |
| `body_from_sensor` | adapter 中 `[x,y,z,roll,pitch,yaw]`，米/度；实际雷达在机体系中的位姿，用于扫描坐标转换及 Session 导出 |
| `sync_tolerance_s` / `sync_queue_size` | 时间匹配容差（秒）及同步队列容量 |
| `keyframe_distance_m` / `keyframe_angle_deg` / `keyframe_max_interval_s` | 根据前端原始里程计，位移、转角、时间任一达到时选择关键帧 |
| `keyframe_cloud_voxel_size` / `keyframe_cloud_max_points` | 后端保留关键帧点云的采样尺度与点数上限；显示设置不能恢复已丢弃的输入点 |
| `sc_*` / `solid_*` | 独立描述子配置中的几何、检索门槛；完整说明见上文 |
| `loop_min_interval` | 上次已接受回环之后的关键帧冷却间隔，抑制过密重复检测 |
| `loop_candidate_radius_m` | 在线候选检索的三维距离上限，米。历史帧取各自的优化位姿，当前帧用最新 `map_from_odom` 投到地图系；提交回环前用图中的当前位姿复核 |
| `loop_min_time_separation_s` | 候选与当前关键帧的最少时间间隔，秒，排除时间近邻 |
| `registration_voxel_size_m` | 配准输入的预采样体素尺寸，米 |
| `registration_target_window` | `past` 仅取历史锚点及之前的帧；`auto` 在相对传感器朝向超过 90° 时取锚点及之后已经录入的历史帧，仍以原锚点计量 |
| `registration_soft_budget_ms` | 每个查询的软预算；超时后不再尝试后续候选，不中断正在执行的 GICP/KISS-Matcher；NCLT 为 4000 ms |
| `coarse_residual_threshold_m` / `coarse_min_inliers` / `coarse_min_inlier_ratio` / `coarse_max_inlier_rmse_m` | 独立验证粗解的残差半径、内点数、内点比例和 RMSE；与最终 GICP 的 MSE/覆盖率门限分别检查 |
| `registration_submap_max_keyframes` / `registration_submap_max_duration_s` / `registration_submap_max_travel_distance_m` | 配准子图帧数、时间、路程范围 |
| `gicp_max_correspondence_distance_m` / `gicp_max_iterations` | 最大对应距离（米）及配准迭代上限 |
| `quality_min_source_overlap` / `quality_min_current_frame_overlap` | 子图/当前帧覆盖率下限，取值为比例 |
| `quality_max_inlier_mse_m2` | 内点残差均方上限，平方米；越小越严格 |
| `quality_max_refinement_translation_m` / `quality_max_refinement_rotation_deg` | 相对候选初值允许的细化平移、旋转上限 |
| `quality_min_information_ratio` / `quality_min_inlier_count` | 几何信息比和内点数量下限 |
| `graph_*_translation_sigma` / `graph_*_rotation_sigma` | 图因子平移/旋转噪声标准差，米/弧度，`*` 为 prior、odom、loop |
| `map_publish_stride` | 每隔多少个关键帧请求在线地图更新；有回环更新时也会请求发布 |
| `map_max_keyframes` / `map_max_points_per_keyframe` / `map_voxel_size` | 在线地图显示范围和点密度限制；与完整地图文件保存分开 |
| `path_max_poses` / `tf_publish_rate_hz` | 发布轨迹的位姿上限及 TF 发布频率 |

运行时也可保存地图：

```bash
ros2 service call /lio_slam/save_optimized_map std_srvs/srv/Trigger '{}'
```

保存文件按 [Open3D 全量显示](../../docs/6.visualization.md) 查看；
`save_map_voxel_size:=0` 仍仅能保存后端已保留的点，并不等于原始雷达所有点。

## 性能优化

### 在线回环

| 环节 | 提速方式 | 对应配置或观测项 |
| --- | --- | --- |
| 关键帧与检索 | 按里程计运动量和时间选择关键帧。先做冷却、时间间隔和优化地图系距离筛选，再对描述子键做部分排序，只对入围候选计算完整分数和偏航。 | `keyframe_*`、`loop_min_interval`、`loop_min_time_separation_s`、`loop_candidate_radius_m`、`sc_candidate_count`、`solid_candidate_count` |
| 子图与配准 | 限制子图的帧数、时间和路程，并对输入做体素采样和限点。同一个在线查询只组装一次源子图并采样一次当前扫描，后续候选复用。KISS-Matcher 粗解通过后才做一次精配准。small_gicp 并行计算近邻、协方差和配准归约，质量验收复用重复命中的目标点法向。 | `registration_submap_*`、`registration_voxel_size_m`、`registration_max_*_points`、`registration_num_threads`、`source_submap`（每查询）、`target_submap`（每候选） |
| 异步配准 | 后台处理配准任务。队列满时淘汰最旧的待处理任务，每个查询的软预算限制后续候选尝试数量。 | `registration_queue_capacity`、`registration_top_k`、`registration_soft_budget_ms`、`queue_wait` |
| 增量 PGO | 在线复用 iSAM2，普通关键帧追加节点和里程计边。PCM 重选回环后只增删变化的因子，复用其余因子槽。 | `odometry_update`、`pgo`、`pose_update` |
| 在线地图 | 按关键帧步长和回环事件请求重建，限制显示地图的帧数、每帧点数和体素密度。完整 PCD 的导出参数单独设置。 | `map_publish_stride`、`map_max_keyframes`、`map_max_points_per_keyframe`、`map_voxel_size` |

[在线后端](src/core/Backend.cpp) · [图优化](src/core/GraphOptimizer.cpp) · [精配准](src/core/GicpRegistration.cpp)

### 离线 GUI 补检

GUI 默认通过 pybind11 在同一进程内调用常驻 C++ 后端。用 `--binary` 指定 CLI 时，每轮启动独立子进程。常驻模式的主要收益来自同一 Session 的连续补检。

| 环节 | 提速方式 | 对应配置或观测项 |
| --- | --- | --- |
| 图恢复 | 首轮从已保存的图恢复历史约束。后续轮次在 Session、外参和图参数匹配时复用内存里的优化器。更改图求解、PCM 或图噪声参数会触发恢复。 | `summary.yaml` 的 `reused_optimizer`、`pgo_restore` |
| 描述子与扫描 | 按 SC、SOLiD 分别缓存解析后的描述子。按需读取候选扫描，缓存完成外参变换和降采样的点云，缓存上限为 400 万点。 | `reused_descriptors`、`scan_cache_hits`、`descriptor_load`、`scan_load` |
| 候选与子图 | 按选定的查询帧补检，使用上一轮优化轨迹做距离筛选，跳过已有的回环帧对。每个查询的源子图只组装一次，多个历史候选复用它。 | `loop_candidate_radius_m`、`registration_top_k`、`registration_soft_budget_ms` |
| 结果写盘 | 连续补检更新同一个 `result/`。本轮先写暂存结果，复用扫描和描述子等源文件，成功后再发布。全局校正 PCD 按需导出。 | `session_finalize`、`map_export` |
| 校正前后显示 | 默认共用最多 100 万个传感器局部采样点，切换视图时用对应位姿重投影。需要完整细节时可开启全量显示。 | GUI 的 **对比时显示全量地图** |

`pgo_restore` 反映离线恢复旧图的开销，`pgo` 记录通过配准验收的新回环提交图优化的耗时。比较常驻模式和子进程模式时，可固定输入 Session、查询帧、图参数和地图导出选项，分别查看首轮与后续轮次的阶段计时。

[离线后端](tools/OfflineSession.cpp) · [GUI 操作说明](../../docs/6.visualization.md#交互式离线-rpgo-gui)

## 阶段耗时

在线录制 Session 时会在 `$RUN/session/timing/` 写出计时文件。单独记录耗时可在 Launch 命令追加 `timing_dir:="$RUN/timing"`。离线补检将计时随结果写入 `$OUT/timing/`，GUI 更新结果时同步更新该目录。

- `timing.csv` 的前三列为 `sequence_id`、`timestamp_ns` 和 `duration_ms`，分别对应 Session 中从 0 开始的关键帧号、原始传感器时间戳（纳秒）和本阶段耗时（毫秒）。`stage` 标记阶段，候选相关记录带 `historical_id`。异步线程按记录产生顺序写入，按帧查看时可按 `sequence_id` 排序。
- `pgo` 记录提交新回环后求解器执行 PCM 和图优化的耗时。根据求解器配置，iSAM2 直接做增量优化。 `loop_count` 是累计提交给图的回环数，`active_loop_count` 是该次更新后生效的回环数。离线恢复旧约束单独记为 `pgo_restore`。常规里程计节点更新记为 `odometry_update`，回环优化后的位姿读取和写回记为 `pose_update`。
- 在线阶段还包括点云滤波、描述子提取、候选检索、Session 写入、排队等待、子图组装、粗配准和精配准。精配准耗时包含覆盖率、残差和退化验收，多个初值各记一条。离线另计缓存描述子和扫描读取。处理总耗时与子阶段有重叠，子图生成也可能包含扫描读取。
- `timing_summary.csv` 在正常结束后按阶段统计样本数、总耗时、均值、最小值、中位数（P50）、P95 和最大值。只统计实际执行的阶段，冷却跳过或队列丢弃的配准任务没有粗、精配准计时。


<a id="nclt"></a>
## NCLT 长时间室外建图配置

本组合适用于 `tools/nclt_se3_publisher.py` 的原始数据输出，
以及 SE(3)-LIO 的 `ros/ros2/config/nclt.yaml`，覆盖 `2012-02-02`、`2012-02-18`。
四类配置分工如下：

| Launch 参数 | 文件 | 选择依据 |
| --- | --- | --- |
| `backend_config` | [backend/nclt.yaml](config/backend/nclt.yaml) | 室外 25 m 优化地图系候选半径、在线 PCM3D + iSAM2，降低长序列在线地图重建开销 |
| `adapter_config` | [adapter/se3_lio_nclt.yaml](config/adapter/se3_lio_nclt.yaml) | NCLT 真实外参、body 输入、`map → world → base_link` |
| `descriptor_config` | [descriptor/nclt.yaml](config/descriptor/nclt.yaml) | 与当前点坐标约定一致的视场；同时保存 SC/SOLiD 几何设置 |
| `registration_config` | [registration/nclt.yaml](config/registration/nclt.yaml) | KISS-Matcher → CPU GICP（2 线程）、反向历史窗口、0.5 m 预采样、3 m 对应距离和双覆盖率 >80% |

**不能只按文件名选择四份 outdoor。** `adapter/outdoor.yaml` 使用 UrbanNav 外参，
`descriptor/outdoor.yaml` 的上下视场也不对应当前 NCLT 发布器的输出坐标。

发布器对原始点采用 `F=diag(1,-1,-1)`。分别读取两期前 30 个原始扫描，
按 ring 检查 `atan2(z,hypot(x,y))`，在当前输出系中测得 ring 中值覆盖约
**−10.67° 到 +30.67°**。因此 NCLT 的 `solid_fov_down=-10.67`、`solid_fov_up=30.67`；
不是直接照抄 HDL-32E 标称 `−30.67°..+10.67°`。
SOLiD 实现对高度分箱做边界钳制，错误的视场会使部分高度信息堆入边界箱，
而非简单删除视场外点。后端现已在传感器系提取描述子，外参必须与前端保持一致。
新配置不会改写旧 Session 中已保存的描述子。跨日期合并时，两期应采用一致的描述子几何；
旧结果需要按新配置从局部扫描重新提取描述子，或重新录制，不能只修改 session.yaml。

当前 NCLT 检索配置为 `solid_min_similarity=0.85`；备选 SC 保留 20×60、80 m、距离门槛 0.20。
这些值以实际加载的 YAML 为准，并非完整序列精度/召回率优化的结论。

长序列设置与限制：

- 在线地图每 100 个关键帧或图更新时请求重建，最多显示最近 300 个关键帧、每帧 1000 点，
  显示体素 0.5 m。即使 `rviz:=false`，当前实现仍会重建在线地图，所以需要限制这部分工作量。
- 上述显示设置不删除图节点或 Session 扫描，不截断保存的完整 PCD；
  保存仍使用所有后端保留关键帧，`save_map_voxel_size` 默认 0.2 m，`0` 关闭保存融合。
- 图、关键帧云和描述子仍随序列增长，不能把在线显示上限当作总内存上限。
  配准队列容量为 2，溢出淘汰旧检测任务，不删除图节点。
- 25 m 候选门槛在地图坐标系中计算。历史帧使用各自的优化位姿，当前帧用最新的 `map_from_odom` 投影到地图系。
- NCLT 配准要求双覆盖率 >0.80、内点 MSE <0.2 m²、相对初值的细化平移 ≤10 m。
  其中 180° 细化旋转上限很宽，不能充当有效的强旋转拒绝条件；
  这套新描述子几何与公共配准门槛尚未完成全序列精度验证，须结合 accepted/PCM 日志和地图重合检查。


### 回环粗配准和精配准

- `none` 用描述子偏航和连续里程计提供初值，直接进入精配准。
- `kiss_matcher` 用 KISS-Matcher 计算初始刚体变换。

在线和离线使用同一流程。粗解通过后以该变换为初值执行一次精配准，粗解被拒绝时结束该候选。精配准结果通过双覆盖率、MSE、修正幅度和几何退化验收后交给 PCM / PGO。

KISS-Matcher 位于 [工作区 thirdparty](../../thirdparty/README.md)，依赖 Eigen3、TBB、OpenMP、ROBIN（含 PMC）、FLANN 和 LZ4。构建命令如下。

```bash
colcon build --executor sequential --packages-select rpgo super_lio_slam
source install/setup.bash
```

在 `registration_config` 指定的 ROS 参数 YAML 中选择 `coarse_registration_method: kiss_matcher`，也可附加 `coarse_registration_method:=kiss_matcher` 覆盖 Launch 参数。`kiss_matcher_voxel_size_m` 默认 `0.5` m，`kiss_matcher_max_correspondences` 默认 `1000`。粗配准使用 `coarse_residual_threshold_m`、`coarse_min_inliers`、`coarse_min_inlier_ratio` 和 `coarse_max_inlier_rmse_m` 验收粗解。

| 配准配置 | 粗配准设置 | 精配准覆盖率要求 |
| --- | --- | --- |
| [indoor.yaml](config/registration/indoor.yaml) | `none` | 源子图和当前帧均 >90% |
| [outdoor.yaml](config/registration/outdoor.yaml) | `none` | 源子图和当前帧均 >80% |
| [nclt.yaml](config/registration/nclt.yaml) | `kiss_matcher` | 源子图和当前帧均 >80% |

`registration_voxel_size_m` 控制子图送入配准前的采样，`kiss_matcher_voxel_size_m` 控制 KISS-Matcher 内部采样及特征邻域。`coarse_min_inlier_ratio` 衡量粗配准特征对应的内点比例。精配准覆盖率分别由 `quality_min_source_overlap` 和 `quality_min_current_frame_overlap` 验收。

NCLT 使用 `registration_target_window=auto`：反向重访时取历史锚点之后已经存在的帧，
遵守同一帧数/时间/路程上限，并排除与当前源窗口共享的帧。所有点仍变换到原历史锚点，图中回环端点不改变。

```bash
# 追加到完整 RPGO launch 命令，选择粗配准或直接精配准
# coarse_registration_method:=none
# coarse_registration_method:=kiss_matcher
```

启动日志会输出选择的 `coarse_registration_method`、窗口策略和查询预算。
`KISS-Matcher h -> q CoarsePass` 表示粗解通过，精配准日志显示 `GICP ... Initial=KISS-Matcher`。

#### 旧粗配准配置迁移

自定义 YAML 或 Launch 若指定了 `teaserpp`，将 `coarse_registration_method` 改为 `kiss_matcher`。离线补检命令改用 `--coarse-registration-method kiss_matcher`。删除旧的 `teaser_*`、`fpfh_*`、`correspondence_min_unique`、`correspondence_max_unique` 和 `correspondence_min_baseline_m`，再按场景填写 KISS-Matcher 参数。`gicp_max_correspondence_distance_m` 仍用于精配准。

已录制的 Session 可直接继续离线补检。新参数用于本轮候选，已保存的扫描、描述子和回环约束仍可读取。
`Loop ... Stage=GraphSelected` 表示回环被图优化器选中。
NCLT 每次查询软预算为 4000 ms，最多三个候选；队列仍有界。若出现队列丢弃，可降低发布速率（如 `--rate 0.5`）。
局部 4 组失败帧对与 4 组不同地点对照已验证；这不是完整序列的精度或 PCM 接受率保证。

启动后端（先启动前端，等后端 ready 后再发布数据）：

```bash
cd /home/ros/ros_ws/LIO-SLAM-ROS2
source install/setup.bash
DATE=2012-02-02
mkdir -p "$PWD/maps/nclt"
RUN="$(mktemp -d "$PWD/maps/nclt/${DATE}_solid_XXXXXX")"
CONFIG="$PWD/src/RPGO/config"

ros2 launch rpgo rpgo.launch.py \
  backend_config:="$CONFIG/backend/nclt.yaml" \
  adapter_config:="$CONFIG/adapter/se3_lio_nclt.yaml" \
  descriptor_config:="$CONFIG/descriptor/nclt.yaml" \
  registration_config:="$CONFIG/registration/nclt.yaml" \
  descriptor:=solid enable_loop_closing:=true graph_solver:=kimera_pcm \
  use_sim_time:=true rviz:=false \
  session_dir:="$RUN/session" \
  save_map_path:="$RUN/optimized_map.pcd" save_map_on_shutdown:=true
```

只比较 SC 时将 `descriptor:=solid` 改为 `descriptor:=sc`，继续加载同一份 NCLT 描述子配置，
以免导出的 SOLiD 又回到默认 KITTI 视场。
完整三终端命令见 [Quickstart](../../docs/quickstart.md)，
保存后的大地图见 [全量 Open3D 显示](../../docs/6.visualization.md)。

## 交互式 Python GUI

```bash
cd /home/ros/ros_ws/LIO-SLAM-ROS2
python3 tools/rpgo_offline_gui.py \
  --session "$PWD/maps/nclt/2012-02-02_solid_bGRCTo/session"
```

左上角选择 Session，矩形添加/移除多个查询位姿，调整 GICP/VGICP、描述子、KISS-Matcher、PCM 及质量门限，
再点 `Run selected`。后台原生程序保留已有图，读取精确帧号文件补检；完成后可切换原始/校正视图。
校正前后默认共用同一份采样点，面板支持收起。每轮单独保存 YAML 快照、查询帧和日志，同一个会话的补检结果持续更新到一个 `result/`。
操作、ID 过滤及全部控件说明见 [可视化指南](../../docs/6.visualization.md#交互式离线-rpgo-gui)。

## 现有 Session 离线回环补检与校正

`rpgo_session_recheck` 读取已有 Session 的逐帧 PCD、缓存描述子、`odom_poses.txt`、
`optimized_poses.txt` 和 `posegraph.g2o`。恢复全部图节点和已有回环测量后，
对指定查询区间重新检索、配准并交给 PCM/PGO。配准与在线后端共用 `registerLoopCandidate`。
无需重新运行 LIO、播放原始数据或启动 ROS 节点。

离线补检不要求整段时间戳递增，允许合并来源间回跳或相同时间戳。
`times.txt` 仅作为记录保存，仍校验格式及帧数，不按时间间隔筛选回环候选，
也不按时间跨度截断子图；`loop_min_time_separation_s` 和
`registration_submap_max_duration_s` 在离线入口中不生效，GUI 已移除对应控件。
子图按帧序、最大帧数和行驶距离构建；回环冷却仍按帧计，配准计算预算仍生效。
`summary.yaml` 中记录 `timestamp_policy: record_only` 和关闭的时间筛选标志。
在线后端的时间规则不变。

离线 GUI 的“启用 PCM 筛选 / Enable PCM”可以开关 PCM：勾选使用 `kimera_pcm`，
取消勾选使用 `isam2` + Huber，不做 PCM 一致性筛选；配准质量门限仍生效。
关闭后 PCM 阈值控件置灰。初始状态沿用所加载配置，NCLT 默认开启。
离线配置快照的 `backend/nclt.yaml` 可设置 `enable_pcm: true/false`，该项优先于
`graph_solver`；缺省时继续按 `graph_solver` 选择，兼容旧任务。
`summary.yaml` 的 `pcm_enabled` 和结果 Session 的 `graph_solver` 记录实际运行模式。

离线补检按输入 Session 的 `optimized_poses.txt` 应用 `loop_candidate_radius_m`。
图恢复直接读取 `posegraph.g2o` 的原始约束及信息矩阵，不再根据拼接的 `odom_poses.txt` 重建相邻边。
合并 Session 按来源清单（含嵌套来源）和原图的连续链划分独立轨迹，PCM 使用独立的轨迹编号。
不在来源拼接处生成里程计边，子图不跨越来源轨迹边界。
恢复使用一个固定全局基准及各来源首帧的弱基准先验，避免某组 PCM 假设暂时不连通时数值奇异；
这些基准先验不是跨来源里程计测量，不写成虚假的 `EDGE_SE3:QUAT`。
已有回环仍参与 PCM 筛选；最终保留的原始边原样导出，新回环由点云配准测得。
输出的 `summary.yaml` 记录 `graph_restore_policy: saved_edges_multitrack`、来源轨迹数和恢复边数。
旧恢复逻辑生成的合并补检结果可能包含虚假拼接边，不应继续累积使用；GUI 自动发现旧结果时会跳过它们，
显式加载此类结果运行时会提示改用原始合并 Session。原始结果保留，不自动覆盖或删除。
GUI 连续运行时复用最近一轮成功输出的 `result/`，也可直接打开已完成的结果继续更新。
扫描、描述子、原始里程计和时间戳跨轮复用，成功后再替换位姿图和优化位姿。全局 PCD 默认按需导出。
命令行补检下一轮时，将 `--session` 指向上一轮的 `result/`，并为 `--output` 指定新的目录。

以 02-02 的局部重访段为例：

```bash
cd /home/ros/ros_ws/LIO-SLAM-ROS2
source install/setup.bash
SESSION="$PWD/maps/nclt/2012-02-02_solid_bGRCTo/session"
OUT="$PWD/test_results/nclt_session_recheck_01"

ros2 run rpgo rpgo_session_recheck \
  --session "$SESSION" --output "$OUT" \
  --config-root "$PWD/src/RPGO/config" \
  --query-begin 3697 --query-end 3727 \
  --coarse-registration-method kiss_matcher --save-map --map-voxel 0.2
```

`OUT` 必须尚不存在，且不能在源 Session 内；工具拒绝覆盖已有输出。
省略 `--query-begin` / `--query-end` 会补检全序列，耗时随候选数量增加。
范围为闭区间，只限制新回环的查询帧；历史检索仍覆盖之前符合门限的所有帧，位姿图保留全部节点。
已有的同一帧对不重复添加，冷却间隔和候选软预算仍然生效。

| 参数 | 意义 |
| --- | --- |
| `--session` | 完成录制的源 Session，必填；`session.incomplete` 存在时拒绝读取 |
| `--output` | 新输出目录，必填 |
| `--config-root` | 包含 `backend/nclt.yaml`、`registration/nclt.yaml`、`adapter/se3_lio_nclt.yaml`、`descriptor/nclt.yaml` 的配置根目录，必填；实际使用的配置写入报告 |
| `--query-ids` | 精确查询帧号文件，空白分隔的非负整数，可离散、多区间；空列表会拒绝，不能与范围参数同时使用；GUI 自动生成此文件 |
| `--query-begin` / `--query-end` | 新回环补检的起止帧号，包含两端；默认全部 |
| `--descriptor` | `solid` 或 `sc`，覆盖描述子 YAML 中的选择；直接加载对应缓存，几何必须匹配 Session 清单 |
| `--coarse-registration-method` | `none` 或 `kiss_matcher`，覆盖 YAML 中的粗配准方法 |
| `--save-map` | 在完整 Session 之外额外生成校正后的全局 PCD |
| `--map-voxel` | 地图导出融合尺度，米，默认 `0.2`，`0` 为全量流式导出；与查看器的显示采样参数独立 |

`--output` 本身就是可以独立移动的 RPGO Session。GUI 首次生成 `result/`，后续补检更新同一个目录。

- `Scans/`、`SCs/`、`SOLiDs/` 保存传感器局部扫描和源 Session 已有的描述子缓存。整段复制，帧号和内容沿用源数据。只有一种缓存时输出同一种。
- `odom_poses.txt` 和 `times.txt` 沿用源 Session。`optimized_poses.txt` 与 `posegraph.g2o` 保存校正后的全量位姿和图，原来的关键帧编号可直接对应。位姿是 KITTI 3×4，约定为 `parent_from_sensor`。
- `session.yaml` 记录帧数、坐标约定和描述子几何配置，以及本次补检使用的描述子与图求解器。
- `baseline_poses.txt`：恢复已有图后的基线轨迹；当前 YAML 的图噪声用于重建，报告给出它与原保存轨迹的最大平移差。
- `candidates.csv`：描述子分数、初始化分支、粗/精配准原因、几何指标、插入时及最终的 PCM 选边、约束平移残差前后对比。未计算的指标留空。
- `registration.log`、`summary.yaml`：配准诊断、有效开关、配置快照、旧/新回环保留数量及轨迹变化。
- `timing/`：逐阶段耗时明细与汇总。
- `optimized_map.pcd`：仅 `--save-map` 时生成，保留强度。

单段优化后，可把 `--output` 或 `result/` 直接传给 HBA 或 BALM2 的 `session_dir`。
多段分别补检后，把校正后的 Session 目录填到 SessionAlign 任务 YAML 的 `sessions`。参与对齐的目录需要不同的名字。合并后做地图更新和 BA 时，沿用 SessionAlign 的 `align → update → ba` 流程。 [会话对齐](../Lifelong/SessionAlign/README.md) · [HBA](../BA/HBA/README.md#直接读取-rpgo-session) · [BALM2](../BA/BALM/README.md#直接读取-rpgo-session)

输出中的 `recheck.incomplete` 或 `session.incomplete` 表示任务未完成。源 Session 按只读方式使用。
配准初值来自原始里程计和描述子。已有优化位姿用于候选检索、图初始化和基线对照。
这是几何与图一致性校正测试，不能代替有真值的轨迹精度评估。

查看输出地图及对应轨迹：

```bash
python3 tools/view_global_map.py "$OUT/optimized_map.pcd"
```

查看器自动读取输出目录的 `optimized_poses.txt`。若只查看局部重影，可放大到对应路段；
完整操作见 [可视化指南](../../docs/6.visualization.md)。
