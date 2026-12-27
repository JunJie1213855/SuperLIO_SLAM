# DA-LIO 实验性实现与结果报告

- 日期：2026-12-27
- 代码位置：`src/Location/SuperLIO`
- 实验平台：Intel i7-10750H（6 核 12 线程）、15 GiB 内存、Ubuntu 22.04、ROS 2 Humble、Release 构建
- 适用范围：SuperLIO 前端，不包含 RPGO 回环后端和参考地图重定位

本报告记录当前工作区中 DA-LIO 实验分支的实现方式、并行化改动、观测诊断能力，以及 UrbanNav 和 MCD NTU 数据集上的速度、内存和精度测量结果。

## 1. 概述

DA-LIO（代码中称为 `DALIO`，由 `lio.dalio.enable` 控制）是 SuperLIO 普通点到面 ESKF 路径之外的一个实验模式。它保留相同的 IMU 传播、去畸变、局部体素地图和 18 维迭代 ESKF，但在观测阶段增加了：

1. 按批选点：不是把当前扫描全部点直接送入一次更新，而是按固定随机顺序分批处理候选点，直到位姿信息矩阵的最小特征值达到阈值；
2. 退化方向投影：在位姿信息矩阵的特征空间中只保留满足阈值的强方向，把弱方向的雅可比投影掉；
3. 逐行噪声放大：用当前迭代的姿态先验协方差，对落入弱方向的敏感度放大对应行的方差。

该模式默认关闭。普通路径和 DALIO 路径共用同一套状态传播、地图插入、时间同步和输出逻辑。

实现入口是 [super_lio.cpp](../../src/Location/SuperLIO/src/lio/super_lio.cpp) 中的 `SuperLIO::Observe()` 和 `SuperLIO::ObserveDalio()`。

## 2. 实现结构

### 2.1 路径分派

`Observe()` 根据 `dalio_enable_` 选择路径：

```cpp
if (dalio_enable_) {
  ObserveDalio();
  return;
}
```

普通路径在一个 `Observe()` 调用中完成点到面关联、信息矩阵累加和 ESKF 更新；普通路径没有 `batch_select` 阶段。

### 2.2 配置项

```yaml
lio.dalio.enable: true
lio.dalio.min_eigenvalue: 30.0
lio.dalio.batch_size: 256
lio.dalio.dense_max_points: 8000
```

当前工作区中有三套实验配置：

| 配置 | 传感器/数据 | 阈值 | 批大小 |
| --- | --- | ---: | ---: |
| [vlp16_narrowide_dalio.yaml](../../src/Location/SuperLIO/config/common/vlp16_narrowide_dalio.yaml) | VLP16 NarrowWide | 60 | 1000 |
| [urbannav_dalio.yaml](../../src/Location/SuperLIO/config/common/urbannav_dalio.yaml) | UrbanNav VLP32 | 30 | 256 |
| [mcd_ouster_dalio.yaml](../../src/Location/SuperLIO/config/common/mcd_ouster_dalio.yaml) | MCD NTU Ouster OS1-128 | 30 | 256 |

`min_eigenvalue` 的物理意义是未加权位姿信息矩阵


$$\begin{aligned} 
H = \sum_j J_j J_j^\top 
\end{aligned}$$

的最小特征值阈值；`batch_size` 是每批输入的候选点数，不是最终有效观测数，也不是最终选中点数。

### 2.3 分批选点

选点过程如下：

1. 从当前估计点云 `ds_undistort_` 构造候选池；
2. 用固定随机种子打乱候选索引，避免体素哈希遍历顺序造成空间偏置；
3. 每批取 `batch_size` 个候选点，计算点到面关联；
4. 对通过平面拟合和残差门限的点累加未加权信息矩阵；
5. 每批结束后检查最小特征值；达到阈值即停止；
6. 若当前候选池全部处理完仍不足，切换到更密的 $d/2$ 入图点云（最多 `dense_max_points` 点）重新选点；不重复累计两个分辨率。

关联函数对每个候选点执行地图 KNN、平面拟合、残差门限、雅可比计算。选点阶段允许提前停止，所以批次循环本身保持串行；批内的候选点面关联使用 TBB 并行。

候选点面关联的并行实现见 [super_lio.cpp](../../src/Location/SuperLIO/src/lio/super_lio.cpp) 中的 `associate_indices()`。并行结果按原批次顺序合并，因此固定随机顺序、`selected` 前缀和每批后的阈值判断仍与顺序实现保持一致。

### 2.4 数学形式

对一个机体系点 $p_b$ 和地图平面 $n^\top p+d=0$，当前位姿为 $(R,t)$，点到面残差和雅可比为：

$$r = n^\top(Rp_b+t)+d$$

$$J = \begin{bmatrix}(p_b \times R^\top n)^\top & n^\top\end{bmatrix}$$

位姿信息矩阵为：

$$H=\sum_j J_jJ_j^\top$$

当最小特征值不足时，构造强方向投影矩阵：

$$\Pi=\sum_{\lambda_i\ge\lambda_{\mathrm{th}}}u_iu_i^\top$$

令

$$J^\parallel=\Pi J,\qquad J^\perp=(I-\Pi)J$$

实际送入 ESKF 的逐行权重为：

$$\sigma_j^2=0.001+\max\!\left(0,\ (J_j^\perp)^\top P_{6}\,J_j^\perp\right)$$

其中 $P_6$ 是更新前 IMU 先验协方差在当前迭代姿态附近的 6×6 位姿块。信息矩阵和梯度累加为：

$$A=\sum_j\frac{J_j^\parallel J_j^{\parallel\top}}{\sigma_j^2},\qquad b=-\sum_j\frac{J_j^\parallel r_j}{\sigma_j^2}$$

因此，落入弱方向的位姿分量不参与信息更新；与弱方向相关的残差敏感度通过增大该行方差来降权。

### 2.5 迭代更新和回退

选点完成后，整个扫描只调用一次迭代 ESKF。第一次迭代复用初始选点的关联结果，后续迭代需要重关联：

- 若当前选中的前缀在重线性化后信息不足，先扩展到完整候选池；
- 若仍不足且尚未使用密集池，则切换密集池重新选点；
- 每轮迭代重新计算特征值、投影矩阵和逐行方差，然后调用 `UpdateObserve()` 更新 18 维误差状态。

选点阶段的 `batch_select` 只包括更新前的初始选点和该阶段内的密集池切换。迭代过程中发生在 `UpdateObserve()` 内部的补选、全池回退和重关联都计入 `state_estimation`。

### 2.6 并行化

当前实现包含以下并行化：

- 批内候选点面关联：TBB 并行；
- 迭代内已选点的重关联：TBB 并行；
- 全池回退时的点面关联：TBB 并行；
- 迭代内逐行投影、方差和信息矩阵累加：TBB 加线程局部队列归并；
- 选点的批次循环、每批后的特征值判断和 ESKF 状态迭代：保持串行，因为这些步骤逐步决定下一批输入。

并行化改动对应 [super_lio.cpp](../../src/Location/SuperLIO/src/lio/super_lio.cpp) 中的 `associate_indices()` 和 `tbb::enumerable_thread_specific<ThreadACC>` 累加逻辑。

### 2.7 诊断与观测统计

- `/lio/observation/count`：每轮 ESKF 迭代的有效点到面观测数和 DALIO 最小特征值；
- 普通路径的 `min_eigenvalue` 为 `NaN`；
- DALIO 存在 `/lio/observation/points` 或 `/lio/observation/metrics` 订阅者时，发布逐点诊断；
- 诊断点云是方向投影前的有效关联平面点，诊断雅可比为投影后的值，`information` 为对应行的 `1/variance`；
- [online_view_metrics.py](../../tools/online_view_metrics.py) 通过 [metrics.yaml](../../tools/configs/metrics.yaml) 配置时间窗口、话题、区域和曲线开关。

### 2.8 处理时间统计

在 `lio.eva.timer: true` 时，节点退出会输出 `undistort`、`downsample_avg`、`map_update`、`batch_select`、`state_estimation`、`StateProcess`、`Observe` 和 `Output` 的平均值、中位数、p95、最大值和总时间。

`state_estimation` 是一次 `kf_->UpdateObserve()` 的总时间，包含其内部的点面关联、矩阵构建和 ESKF 更新；`StateProcess` 是四个任务阶段的总时间，不含 `Output`。

## 3. 实验条件

### 3.1 UrbanNav

- 数据：`/home/ros/dataset/UrbanNav/2020-03-14-16-45-35`
- 回放：30 s，rate 1.0，每次运行一个 30 s 区间
- 每种模式 3 次
- 普通模式：`urbannav.yaml`
- DALIO 模式：`urbannav_dalio.yaml`
- 自适应/固定采样：两份配置均为固定体素 0.5 m
- 无 RViz、无 `/lio/observation/points` 订阅、日志级别 `warn`

### 3.2 MCD

- 数据：`/home/ros/dataset/MCD/ntu_day_10_os1_128`
- 完整序列：324.68 s
- 回放：rate 1.0
- 普通模式：`mcd_ouster.yaml`
- DALIO 模式：`mcd_ouster_dalio.yaml`
- 无 RViz、无逐点观测订阅、日志级别 `warn`
- 每种模式各完成一次完整序列
- 内存仅统计 `super_lio_node` 进程，通过 `/proc/<pid>/status` 每 0.5 s 读取 `VmRSS`/`VmHWM`
- 精度真值：`pose_inW.csv`，先用 `atv_calib.yaml` 将 VN100 body 真值变换到 Ouster IMU 坐标系：

$$T_{W,\mathrm{os\_imu}} = T_{W,\mathrm{body}} \cdot T_{\mathrm{body},\mathrm{os\_imu}}$$

然后用 `evo_ape` 做 SE(3) Umeyama 对齐（不修正尺度），时间戳关联容差 0.02 s。启动后前 2 s 的位姿存在初始化旋转瞬态，因此同时报告全程和排除前 2 s 的结果。

## 4. UrbanNav 结果

### 4.1 并行化前

并行化前的三次运行平均结果如下：

| 阶段 | DA-LIO 关闭 | DA-LIO 开启（串行选点） |
| --- | ---: | ---: |
| `undistort` | 0.229 ms | 0.225 ms |
| `downsample_avg` | 0.604 ms | 0.603 ms |
| `map_update` | 0.177 ms | 0.159 ms |
| `state_estimation` | 1.450 ms | 1.181 ms |
| `batch_select` | — | 0.940 ms |
| **`StateProcess`** | **2.477 ms** | **3.115 ms** |

![UrbanNav 并行化前耗时](images/urbannav_serial.png)

在串行实现下，虽然 DALIO 的 `state_estimation` 低于普通路径，但新增的 `batch_select` 开销更大，因此总时间上升。

### 4.2 并行化后

| 阶段 | DA-LIO 关闭 | DA-LIO 开启（并行实现） |
| --- | ---: | ---: |
| `undistort` | 0.215 ms | 0.204 ms |
| `downsample_avg` | 0.646 ms | 0.644 ms |
| `map_update` | 0.206 ms | 0.282 ms |
| `state_estimation` | 1.739 ms | 0.409 ms |
| `batch_select` | — | 0.233 ms |
| **`StateProcess`** | **2.827 ms** | **1.783 ms** |

![UrbanNav 并行化后耗时](images/urbannav_parallel.png)

DALIO 的 `StateProcess` 从并行化前的 **3.115 ms** 降至 **1.783 ms**（约 42.8%），并行化后低于本次会话普通路径的 2.827 ms。普通路径代码未改变，本次会话绝对时间略高于早先的 2.477 ms，说明主机负载会影响绝对数值；同一会话的普通/DALIO 对比和 DALIO 自身的并行前后对比不受这一影响。

### 4.3 参数敏感性

并行化前还做过一次参数探索，说明阈值和批大小对选点数量的影响：

| threshold / batch | 选点数 | `StateProcess` |
| --- | ---: | ---: |
| 普通路径 | — | 2.477 ms |
| 30 / 256 | 512 | 3.115 ms |
| 20 / 256 | 256–512 | 2.844 ms |
| 10 / 128 | 128–256 | 2.304 ms |
| 10 / 64 | 64–192 | 2.121 ms（单次） |
| 20 / 64 | 128–3370（出现全池回退） | 2.927 ms（单次） |
| 30 / 512 | 512 | 3.352 ms（单次） |

当阈值降低、批大小减小时，选点数减少，`state_estimation` 显著降低；但阈值过低或批大小过小可能在迭代重线性化后触发全池回退，导致耗时和方差上升。这部分是串行实现下的参数探索，当前并行实现的 30/256 已经低于普通路径。

## 5. MCD NTU 全序列结果

### 5.1 处理时间

完整 `ntu_day_10_os1_128` 序列约 324.7 s，普通模式处理 3171 帧，DALIO 模式处理 3166 帧。

| 阶段 | DA-LIO 关闭 平均 / p95（ms） | DA-LIO 开启 平均 / p95（ms） |
| --- | ---: | ---: |
| `undistort` | 0.449 / 0.578 | 0.416 / 0.500 |
| `downsample_avg` | 1.213 / 1.436 | 1.104 / 1.325 |
| `map_update` | 2.046 / 3.264 | 1.847 / 2.535 |
| `state_estimation` | 8.940 / 14.293 | 1.114 / 7.056 |
| `batch_select` | — | 0.352 / 0.478 |
| **`StateProcess`** | **12.703 / 19.240** | **4.843 / 10.342** |

![MCD 速度、内存和精度对比](images/mcd_summary.png)

结论：

- `StateProcess` 平均耗时 **12.703 → 4.843 ms**，下降约 **61.9%**，约 **2.62 倍**加速；
- `state_estimation` **8.940 → 1.114 ms**，下降约 **87.5%**；
- `batch_select` 平均 0.352 ms，p95 仅 0.478 ms；
- DALIO 的 `state_estimation` p95 为 7.056 ms，明显高于中位数 0.544 ms，说明少数帧发生了迭代补选、全池回退或密集池切换；
- 两种模式都能在 10 Hz 扫描周期内实时处理。

### 5.2 内存

只统计 `super_lio_node` 进程，不含 bag player 和 odometry 记录脚本。

| 模式 | 平均 RSS | 峰值 RSS |
| --- | ---: | ---: |
| DA-LIO 关闭 | 279.0 MiB | 438.9 MiB |
| DA-LIO 开启 | 280.1 MiB | 437.0 MiB |

两者内存基本相同，差异约 1% 以内。内存主要来自局部体素地图和点云缓存。

### 5.3 精度

真值为 `ntu_day_10_os1_128/pose_inW.csv`，离散真值间隔约 0.1 s；使用 `atv_calib.yaml` 的 body→Ouster IMU 变换。轨迹总长约 1783.3 m。

| 指标 | DA-LIO 关闭 | DA-LIO 开启 |
| --- | ---: | ---: |
| ATE 平移 RMSE，全程 | 1.800 m | 1.586 m |
| ATE 平移 RMSE，排除前 2 s | 1.791 m | 1.581 m |
| ATE 旋转 RMSE，全程 | 2.404° | 2.433° |
| ATE 旋转 RMSE，排除前 2 s | 1.442° | 1.494° |
| RPE 平移 RMSE，1 帧 | 0.0266 m | 0.0261 m |
| RPE 旋转 RMSE，1 帧 | 0.4951° | 0.5039° |

精度结论：

- 平移 ATE 从 1.800 m 变为 1.586 m，DALIO 略低约 12%；
- 旋转 ATE 和 RPE 基本相当，差异在约 4% 以内；
- 全程旋转 RMSE 受到启动前几帧约 40.9° 初始化瞬态影响；排除前 2 s 后旋转 RMSE 为 1.44° 和 1.49°；
- 平移 ATE 相对 1783 m 路径长度约为 0.10% 和 0.089%。

由于只测了一条 MCD 序列，每种模式只有一次完整运行，当前结果应视为初步对比，不能据此断言 DALIO 在所有场景下精度更好。

## 6. 结论

1. 串行 DA-LIO 慢于普通路径的原因不是“更新点数没有减少”，而是批选点、迭代重关联、特征值投影和逐行协方差计算的串行开销超过了减少点数带来的收益。
2. 批内候选关联、迭代重关联和逐行信息累加并行化后，批选点耗时从 0.940 ms 降至 0.233 ms，迭代状态估计从 1.181 ms 降至 0.409 ms，UrbanNav 总处理时间由 3.115 ms 降至 1.783 ms。
3. 在当前 MCD NTU 全序列上，并行化后的 DA-LIO 比普通路径快约 2.62 倍，内存几乎不变，平移精度略好，旋转精度基本相当。
4. 阈值和批大小直接影响选点数量和耗时。降低阈值可以减少观测数，但可能削弱退化方向抑制，并可能触发全池回退，所以不能只按速度选择参数。

## 7. 当前限制

- `min_eigenvalue` 是未加权 $H^\top H$ 的绝对阈值，没有按场景、距离或点数归一化，不同传感器配置需要重新标定；
- 每批后的特征值判断、批次循环和 ESKF 迭代仍为串行；当前并行化只针对批内关联和迭代内逐行计算；
- 迭代内信息下降时可能扩展到完整候选池或密集池，造成少数帧的延迟尾部，表现为 DALIO 的 p95 较高；
- 观测只包含点到面约束，地图插入仍使用完整视场入图云；
- 本报告只包含单条 MCD 序列的一次完整运行；UrbanNav 为三次重复；尚未做多序列、多重复和退化场景的系统性统计；
- 精度评估使用离散 `pose_inW.csv` 真值，不是连续 spline 的任意时刻插值；
- 存在 `/lio/observation/points` 或 metrics 订阅者时会额外复制并发布诊断数据，会改变 DALIO 的测量时间。

## 8. 复现实验

### 8.1 UrbanNav

终端 1：

```bash
export WS_DIR=/home/ros/ros_ws/LIO-SLAM-ROS2
source /opt/ros/humble/setup.bash
source /home/ros/ros_ws/livox_ros/install/setup.bash
source "$WS_DIR/install/setup.bash"

ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$WS_DIR/src/Location/SuperLIO/config/common/urbannav_dalio.yaml" \
  use_sim_time:=true rviz:=false log_level:=warn
```

终端 2：

```bash
ros2 bag play /home/ros/dataset/UrbanNav/2020-03-14-16-45-35 \
  --clock --rate 1.0 \
  --topics /velodyne_points /imu/data
```

普通模式将 `urbannav_dalio.yaml` 换成 `urbannav.yaml`。

### 8.2 MCD

```bash
ros2 launch super_lio_slam lio.launch.py \
  sensor_config:="$WS_DIR/src/Location/SuperLIO/config/common/mcd_ouster_dalio.yaml" \
  use_sim_time:=true rviz:=false log_level:=warn
```

```bash
ros2 bag play /home/ros/dataset/MCD/ntu_day_10_os1_128 \
  --clock --rate 1.0 --read-ahead-queue-size 300 \
  --topics /os_cloud_node/points /os_cloud_node/imu
```

收到 `Ctrl+C` 后节点会打印各阶段耗时统计。精度评估需要把 `/lio/odom` 记录为 TUM 轨迹，并按本报告第 3.2 节的变换将 `pose_inW.csv` 转到 Ouster IMU 坐标系，再用 `evo_ape` 对齐。

## 9. 相关文件

- 实现：[super_lio.cpp](../../src/Location/SuperLIO/src/lio/super_lio.cpp)、[super_lio.h](../../src/Location/SuperLIO/include/lio/super_lio.h)
- 计时：[timer.h](../../src/Location/SuperLIO/include/common/timer.h)
- 观测消息：[ObservationCount.msg](../../src/Location/SuperLIO/msg/ObservationCount.msg)
- MCD 配置：[mcd_ouster_dalio.yaml](../../src/Location/SuperLIO/config/common/mcd_ouster_dalio.yaml)
- UrbanNav 配置：[urbannav_dalio.yaml](../../src/Location/SuperLIO/config/common/urbannav_dalio.yaml)
- 在线指标查看器：[online_view_metrics.py](../../tools/online_view_metrics.py)、[metrics.yaml](../../tools/configs/metrics.yaml)
- UrbanNav 结果：[urbannav_parallel_summary.md](../../test_results/superlio_timing/urbannav_parallel_summary.md)
- MCD 结果：[summary.md](../../test_results/mcd_eval/summary.md)、[summary.csv](../../test_results/mcd_eval/summary.csv)

## 10. 自适应采样测量

默认自适应采样下，MCD 白天和夜间两条序列的 DA-LIO 开关对比见
[自适应采样下的 DA-LIO 对比测量](da_lio_adaptive_mcd.md)。
DA-LIO 固定开启时，自适应滤波关闭/开启的对比见
[DA-LIO 开启时自适应滤波关闭/开启对比](da_lio_adaptive_filter_compare.md)。
自适应采样、逐批次与退化抑制全部开启时，RPGO 关闭/开启的对比见
[自适应滤波 + DA-LIO + RPGO 开启/关闭对比](da_lio_rpgo_compare.md)。
默认自适应关闭、RPGO 关闭时，原始 Super-LIO 与 Super-LIO + DA-LIO 的对比见
[原始 Super-LIO 与 DA-LIO 对比](da_lio_fixed_compare.md)。
原始、自适应滤波、DA-LIO 四种组合的统一对比见
[Super-LIO 组合对比](superlio_combination_compare.md)。
