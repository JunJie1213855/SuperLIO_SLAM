# 拆分验证记录（2026-11-26）

本页前几节记录的是迁移到 small_gicp 之前的版本。当前构建命令见 [RPGO README](../README.md)。

环境：WSL Ubuntu 22.04、ROS 2 Humble、GCC、CUDA 12.1、RTX 4060 Ti。源码所在工作区 `/home/ros/rosws/SuperLIO_GLIM_ROS2`。验证使用独立的 `build/refactor_ros` 和 `install/refactor_ros`。验证完成后已按要求移除 `src/rpgo` 软链接；这些历史构建产物引用旧源码路径，重新构建应使用 README 中显式指定包路径的命令及新的构建目录。

## 已通过

- 独立纯 C++ CPU 构建：`RPGO_WITH_CUDA=AUTO`，通过 `CMAKE_DISABLE_FIND_PACKAGE_CUDAToolkit=TRUE` 模拟无 CUDA toolkit；正常生成 CPU 版本。测试通过，`ldd` 确认不链接 CUDA runtime。
- 独立安装后，由 `examples` 使用 `find_package(rpgo)` 构建和运行；不需要 ROS/SuperLIO，能接收外部位姿与机体系 PCD 并导出地图。
- 实际 CPU 算法：FastGICP、FastGICPSingleThread、FastVGICP；实际 GPU 算法：FastVGICPCuda、NDTCuda，均通过已知刚体变换检查。
- 最终 ROS 构建：独立 `rpgo` 和 `super_lio_slam` 两包完成。
- RPGO CTest：3/3（异步回环与图优化、完整地图导出、子图与配准验收边界）。
- SuperLIO CTest：7/7（自适应采样、LIO 采样、点到面观测、参考地图粗/精配准、重定位状态、运动重定位及自适应模式）。
- ROS 回归：12 项通过，涵盖在线回环、非零姿态/位移、配准拒绝、时间门限、三种点云坐标输入、GPU 标准话题输入、异步队列淘汰与迟到结果、传感器时间及仿真时间、保存服务与退出自动保存。
- 真实 `relocation_node` 合成运动测试：经历 IMU 初始化、局部跟踪、异步配准和参考地图跟踪。
- 启动参数：RPGO 独立入口、SuperLIO/RPGO 组合入口、SuperLIO 传感器入口均通过 `--show-args`。
- 设备错误检查：不支持的算法/设备组合、隐藏 GPU 后显式请求 CUDA，均返回清楚的失败原因。
- 新 `rpgo/msg/KeyFrame`（含超过 uint32 范围的 ID）实际写入 rosbag，成功导出 3 帧优化位姿、世界系点云，共 60 点。
- Python 入口语法与 `git diff --check` 通过；SuperLIO 源文件/头文件不再包含回环节点、Scan Context、iSAM2 或专用关键帧发布。

## 重现

```bash
source /opt/ros/humble/setup.bash
source install/refactor_ros/setup.bash
export LD_LIBRARY_PATH=/usr/local/lib:${LD_LIBRARY_PATH:-}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=1
export CYCLONEDDS_URI=file://$PWD/src/Location/SuperLIO/config/common/cyclonedds_wsl.xml
ctest --test-dir build/refactor_ros/rpgo --output-on-failure
ctest --test-dir build/refactor_ros/super_lio_slam --output-on-failure
```

本机 ROS 通信验证使用已有的 Cyclone DDS WSL 配置。默认 Fast DDS 在本次隔离进程测试中未能完成发现，因此不将其记为已验证。构建仍有原工作区 `/usr/local/lib` 与系统 TBB 的搜索路径警告，运行时使用已选定的库路径完成上述检查。

详细日志与机器可读结果保存在工作区 `test_results/rpgo_refactor/verification_summary.json` 及同目录日志。未进行完整实测 bag 的精度或实时性能评估。

## Kimera-RPGO 接入验证（2026-11-29）

本次工作区为 `/home/ros/ros_ws/SuperLIO_GLIM_ROS2`，使用 ROS 2 Humble、CPU FastGICP、Release 构建和 `/usr/local` 的 GTSAM。Kimera 源码提交为 `d28b4df0570d642a2bb00e511344ce1110f87519`，供应商源码未修改。

默认后端改为 `kimera_pcm`（PCM3D + LM，未启用 GNC），保留 `graph_solver=isam2`（Huber + iSAM2）。默认 `pcm_odom_threshold=-1.0` 关闭原始里程计门控，`pcm_lc_threshold=5.0` 用于两两一致性检查；均为 Mahalanobis 距离尺度。上游使用启发式团搜索，不保证全局最大团或首次回环正确。

已完成的检查：

- 普通构建：`colcon build --executor sequential --packages-select rpgo`，通过。工作区默认参数恢复 Release、统一 GTSAM 和 RPATH；无需单独编译 Kimera。
- CTest 4/4：PCM 图适配、后端、地图写入、子图配准。新增 PCM 测试验证先选中错误回环、随后被两条一致正确回环替换；被排除约束不再影响优化结果；同时覆盖后续位姿传播、里程计门控和原 iSAM2 分支。
- ROS 标准点云/里程计输入测试（odom 坐标）通过。
- ROS 默认静态场景回环测试通过，合成 1 m 漂移降至约 0.375 m。
- ROS 非零平移和旋转、单帧子图回环测试通过，合成 1 m 漂移降至约 0.0105 m。
- ROS 24 帧异步压力测试通过：保留全部图节点，淘汰 19 个待处理检测任务，迟到回环仍使用最新帧发布校正及地图。
- 独立 `find_package(rpgo)` 消费程序配置、链接和运行通过，使用临时合成点云保存 27 点地图。
- 启动参数显示、Python/YAML 语法、文档本地链接和 `git diff --check` 通过。动态链接确认 RPGO 与 Kimera 均使用 `/usr/local/lib/libgtsam.so.4`；Kimera RPATH 为 `$ORIGIN:/usr/local/lib`。

历史合成运动验证使用默认四帧子图时，Kimera LM 的误差约为 `0.555449454 m`，原 iSAM2 模式约为 `0.555449428 m`，均超过测试的 `0.5 m` 阈值。另一次单帧运动验证用于检查图优化、位姿方向和 TF。实际数据仍需评估配准误差、轨迹精度和批量 LM 耗时。

复现主要检查：

```bash
source install/setup.sh
ctest --test-dir build/rpgo --output-on-failure
```

这些验证仅使用合成数据和临时目录，没有播放数据集、运行 BA 或修改 `maps/` 中的结果。构建仍有现有 PCL/CMake 策略、上游代码弃用及 TBB 搜索路径警告，运行时库解析及上述检查通过。

## PCM / 求解器源码内化验证（2026-11-29）

本阶段将上一节的外部库接入改为源码整合。当前源码布局为 `include/rpgo/{core,outlier,utils,max_clique_finder}` 和 `src/{core,utils,max_clique_finder}`。PCM 模板、求解器及团搜索全部编译进 `librpgo.so`，内部命名空间为 `rpgo::detail` / `rpgo::detail::FMC`，没有独立的 `rpgo_kimera` 构建目标。头文件统一位于 `include/rpgo/core/` 等实际目录；迁移初期保留的转发入口已在后续清理阶段移除；上游许可和来源保存在 [licenses](../licenses/README.md)。

本阶段用内化后的源码替代上一节的独立 `librpgo_kimera.so`。上游代码的来源和许可见 [licenses](../licenses/README.md)。

验证结果：

- 普通 ROS 2 构建通过：`colcon build --executor sequential --packages-select rpgo`，4/4 CTest 通过。
- 从全新 `build/rpgo_integrated_clean` 构建纯 C++ CPU 版本，4/4 CTest 通过，并安装到独立的 `install/rpgo_integrated_clean`。
- 迁移前保存了旧库和确定性 SE(3) 图探针输出。迁移后使用同一输入对比 PCM 与 iSAM2 两种模式，各包含原始里程计、错误回环、第一条正确回环、第二条正确回环、优化后继续传播五个状态，共十个图状态。所选回环集合完全相同，位姿矩阵最大绝对差为 **0**。
- 编译依赖文件、链接命令和全新导出配置均不引用原 `third_party/Kimera-RPGO/`。运行时 `librpgo.so` 不依赖 `librpgo_kimera.so`，GTSAM 仍来自 `/usr/local/lib`。
- 从全新安装目录通过 `find_package(rpgo)` 编译外部示例，迁移初期验证了外部调用并临时导出 27 点合成地图（当时保留的转发入口已在后续清理阶段移除）；动态链接确认使用全新安装的库。
- ROS 单帧子图非零平移/旋转测试通过，1 m 合成漂移降至约 0.0105 m；标准点云/里程计输入通过。
- ROS 24 帧异步测试通过：保留所有图节点，淘汰 18 个待处理检测任务，迟到回环仍发布最新时刻的校正和地图。
- 启动参数、文档链接和 shell 语法、`git diff --check` 通过。原 Kimera 仓库 `git status --short` 为空。

上一节记录的默认四帧子图运动配准限制继续保留，本阶段未修改配准算法或放宽精度门限。仅使用合成数据验证，未修改 `maps/` 中的结果。

全新构建与安装示例：

```bash
cmake -S src/RPGO -B build/rpgo_integrated_clean \
  -DCMAKE_BUILD_TYPE=Release -DRPGO_BUILD_ROS2=OFF \
  -DGTSAM_DIR=/usr/local/lib/cmake/GTSAM \
  -DCMAKE_INSTALL_PREFIX="$PWD/install/rpgo_integrated_clean"
cmake --build build/rpgo_integrated_clean --parallel 2
ctest --test-dir build/rpgo_integrated_clean --output-on-failure
cmake --install build/rpgo_integrated_clean
```

## 统一头文件入口清理（2026-11-29）

按用户要求，移除迁移初期的三个顶层转发头文件。Backend、Registration、MapWriter 的定义仅保留在 `include/rpgo/core/`，ROS 节点、测试、示例及 SuperLIO 统一直接引用实际头文件；源码和安装目录不再保留旧入口。相关文档链接同步更新。

验证：RPGO 与 SuperLIO 联合编译通过；RPGO CTest 4/4、SuperLIO CTest 7/7 通过；独立安装示例改用新入口后重新编译通过。全工作区源码与文档检查没有旧头文件路径引用，`git diff --check` 通过。原 Kimera-RPGO 源码仍按用户要求保留，未删除。

## 仅保留三维路径（2026-11-29）

移除内置代码中的二维 PCM 枚举、参数设置接口、类型别名和构造分支，同时清理二维先验处理以及二维位姿、地标和边的 G2O 导出。PCM 及其位姿几何模板增加 `gtsam::Pose3` 类型限制。保留 PCM3D、PcmSimple3D；在线默认仍为 PCM3D + LM，备用 iSAM2 路径同样使用六自由度位姿。原 Kimera-RPGO 参考目录继续保留，未修改。

验证结果：

- 普通 RPGO 构建通过，CTest **5/5** 通过。
- 新增三维工具测试覆盖 PcmSimple3D、按前缀移除 Pose3 先验、带高度及 roll/pitch/yaw 的 SE3 G2O 导出、六维信息矩阵顺序和三维地标导出。
- 使用同一确定性图探针对比原三维数值基线：PCM / iSAM2 共十个图状态，所选回环一致，位姿矩阵最大绝对差 **0**。
- 临时负向编译检查确认非 Pose3 类型无法实例化 PCM，并触发预期的类型断言。
- RPGO 源码、测试、示例和当前安装头文件中均无二维位姿 / PCM / G2O 分支；动态符号检查没有本库的二维 PCM、位姿因子或值实例。
- `git diff --check` 和文档链接检查通过。未播放数据集或运行 BA。

## 彩色回环诊断日志（2026-11-29）

GICP 日志的 `Rejected` 及未达到门限的已计算指标标红；`Accept` 与通过验收的两项覆盖率标绿。字段统一使用 `Initial`、`MSE`、`Overlap`、`CurrentOverlap`、`Inliers`、`InfoRatio`、`FineMs`、`Stage`、`Algorithm`、`Device` 等样式，保留配置中的原始参数名。数值附带实际验收门限。点数和修正量拒绝分支补充对应指标；尚未计算的指标显示 `N/A`。精配准在计算信息比值之前用 NaN 标记该诊断值，区分“未计算”与实际测得的零值，未改变验收门限或配准算法。图后端日志同样使用局部红绿颜色，并以 `Stage=PCMNotSelected` 区分 PCM 未入选。

验证：构建通过，CTest 6/6 通过。新增日志测试覆盖用户给出的低覆盖率示例、严格覆盖率/MSE 边界、点数不足、修正量过大及未计算指标；ROS 合成接受和拒绝测试均通过，并检查日志中的实际 ANSI 红绿控制码。接受测试仍将 1 m 合成漂移降至约 0.0105 m；拒绝测试没有修改轨迹。未播放数据集。

## 独立描述子配置验证（2026-12-04）

- ROS 2 `rpgo` 包编译安装成功，三份 `config/descriptor/*.yaml` 与 launch 均已安装。
- 七项原生 CTest 全部通过；新增 `rpgo_descriptor_config_test` 使用非默认 SC/SOLiD
  分箱及带旋转、平移的外参，检查在线回环、SC 半径裁剪、传感器坐标、保存扫描与
  描述子的对应关系、Session 元数据，以及非法几何参数拒绝。
- 隔离 ROS domain 下实际启动后，通过参数服务验证 SC、通用 SOLiD、Unitree SOLiD、
  旧 Unitree 命令及自定义分箱/显式 launch 覆盖。无输入数据、无 RViz 窗口。
- 不存在的 `descriptor_config` 在节点启动前明确报错。
- README/Quickstart 的 Bash 代码块语法检查通过。

默认几何与文件格式保留。`SCDs/` 兼容格式仍为 20×60；本轮没有修改
离线对齐器或自动同步其几何参数。测试使用合成点云，不代表真实数据集的对齐精度。

## 配置目录分组验证（2026-12-04）

- 原有 11 份平铺配置迁移到 `backend/`、`registration/`、`adapter/`；三份描述子
  配置继续位于 `descriptor/`。参数值保留，两个 backend 文件仅修订注释。
- `rpgo` 包重新构建安装成功，安装目录含四类共 14 份 YAML；仅清理包曾经安装的
  11 个旧平铺文件名，保留运行时库路径清单及其他自定义文件。
- 实际启动验证 SC、通用 SOLiD、Unitree SOLiD、既有算法选择入口及显式参数覆盖；
  缺失描述子文件仍在节点启动前报错。默认配置路径与别名 launch 的参数展示正确。
- NCLT 发布器/前端外参配置的 5 项测试通过，相关测试路径已迁移到 `adapter/`。
- 维护中的 RPGO 配置引用与 Bash 示例已检查，显式旧路径命令需使用新子目录。

## 四类 indoor / outdoor 场景配置验证（2026-12-04）

- `backend/`、`descriptor/`、`registration/`、`adapter/` 各新增 `indoor.yaml`
  和 `outdoor.yaml`，保持现有四个 launch 参数，不新增总入口或加载层。
- 室内 SC 距离上限 0.10、SOLiD 最低相似度 0.99；室外分别为 0.20、0.95。
  源子图与当前帧覆盖率分别使用严格 >90% / >80% 门槛。
- 每套四类配置字段无重叠；adapter 外参与既有 SE(3)-LIO Unitree/UrbanNav
  配置相同，室外 SOLiD 视场与量程复用已有 UrbanNav 传感器配置。
- 包构建安装通过，八份源配置与安装配置解析后内容一致。
- 隔离 ROS domain、无输入数据、无 RViz 下实际启动六组组合：两场景×两描述子
  的 SE(3)-LIO 组合，以及两场景的 Super-LIO 专用 adapter 组合。通过参数服务
  核对每组 81/82 个有效参数，包括两个覆盖率门槛与外参。
- README 与 Quickstart 场景命令、文件链接和 Bash 语法检查通过。

这些数值是按场景区分严格程度的起始参数；本轮未进行真实数据集精度评估。
