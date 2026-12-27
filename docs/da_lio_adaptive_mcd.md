# 自适应采样下的 DA-LIO 对比测量（MCD NTU）

- 日期：2026-12-27
- 代码位置：`src/Location/SuperLIO`
- 代码版本：`9a8100e`
- 平台：Intel Core i7-10750H（6 核 12 线程）、16 GiB 内存、Ubuntu 22.04、ROS 2 Humble、Release 构建
- 测量对象：`super_lio_node` 前端；不包含 RPGO、回环、重定位和 RViz
- 数据：`/home/ros/dataset/MCD/ntu_day_10_os1_128`（324.68 s，3248 帧点云）和
  `/home/ros/dataset/MCD/ntu_night_04_os1_128`（296.56 s，2966 帧点云）

## 1. 实验设置

两种模式都使用默认的自适应采样：`lio.downsample.mode: adaptive`，初始边长 0.5 m，
范围 0.02–1.0 m，窗口 5，目标点数 1000–4000，估计使用 `d`、入图使用 `d/2`。

| 模式 | 传感器配置 | DA-LIO |
| --- | --- | --- |
| DA-LIO 关闭 | [mcd_ouster_adaptive.yaml](../src/Location/SuperLIO/config/common/mcd_ouster_adaptive.yaml) | `lio.dalio.enable: false`（默认） |
| DA-LIO 开启 | [mcd_ouster_adaptive_dalio.yaml](../src/Location/SuperLIO/config/common/mcd_ouster_adaptive_dalio.yaml) | 阈值 30、批大小 256、密集池上限 8000 |

其他配置相同：主题 `/os_cloud_node/points`、`/os_cloud_node/imu`，日志级别 `warn`，
关闭地图保存，无 RViz，无 `/lio/observation/points` 或 `/lio/observation/metrics` 订阅。
两个序列各按 1.0 倍速完整回放；每个模式每条序列一次运行。回放脚本为
[benchmark_lio.py](../src/Location/SuperLIO/scripts/benchmark_lio.py)，以原始 CDR 字节发布消息，
每 0.25 s 采样一次被测进程的 `/proc` 数据。四次运行的实际回放倍率均为 0.9999–1.0000，
`target_rate_met`、`scan_coverage_met` 和 `valid` 均为 true。

表内计时来自节点自带的 `lio.eva.timer: true`，标签含义见
[Super-LIO README](../src/Location/SuperLIO/README.md#处理时间统计)。
`downsample_avg` 为降采样体素滤波，`undistort` 为 IMU 前向传播与点云去畸变，
`batch_select` 为 DA-LIO 初始分批选点，`state_estimation` 为一次 ESKF 迭代更新
（包含其内部点面关联、矩阵构建和状态更新），`map_update` 为局部体素地图插入。

## 2. ntu_day_10_os1_128

### 2.1 各阶段处理延时

| 阶段 | DA-LIO 关闭 平均 / 中位数 / p95（ms） | DA-LIO 开启 平均 / 中位数 / p95（ms） |
| --- | ---: | ---: |
| 降采样体素滤波 `downsample_avg` | 3.579 / 3.483 / 4.544 | 3.517 / 3.435 / 4.342 |
| 批次选择 `batch_select` | — | 0.304 / 0.292 / 0.441 |
| 前向传播点云去畸变 `undistort` | 0.434 / 0.418 / 0.550 | 0.426 / 0.413 / 0.540 |
| 状态更新 `state_estimation` | 5.573 / 5.324 / 8.666 | 1.232 / 0.695 / 5.856 |
| 地图更新 `map_update` | 2.477 / 2.381 / 3.801 | 2.545 / 2.446 / 3.740 |
| **四阶段总处理 `StateProcess`** | **12.086 / 11.727 / 16.546** | **8.032 / 7.443 / 12.796** |

### 2.2 资源占用

| 模式 | 平均 RSS (MiB) | 峰值 RSS (MiB) | 平均 CPU（单核百分比） | 峰值 CPU（单核百分比） | 等效 CPU 核数 | 最大线程数 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| DA-LIO 关闭 | 272.7 | 434.9 | 86.9% | 168.6% | 0.87 | 23 |
| DA-LIO 开启 | 279.5 | 440.3 | 50.2% | 154.8% | 0.50 | 23 |

### 2.3 轨迹误差

| 指标 | DA-LIO 关闭 | DA-LIO 开启 |
| --- | ---: | ---: |
| ATE 平移 RMSE，全程 (m) | 1.4984 | 1.1004 |
| ATE 平移 RMSE，排除前 2 s (m) | 1.4909 | 1.0969 |
| ATE 旋转 RMSE，全程 (°) | 2.1572 | 2.3700 |
| ATE 旋转 RMSE，排除前 2 s (°) | 1.2725 | 1.3722 |
| RPE 平移 RMSE，1 帧 (m) | 0.0279 | 0.0279 |
| RPE 旋转 RMSE，1 帧 (°) | 0.4023 | 0.4107 |

匹配位姿数：关闭 3062，开启 3109；真值轨迹长度 1783.3 m。

## 3. ntu_night_04_os1_128

### 3.1 各阶段处理延时

| 阶段 | DA-LIO 关闭 平均 / 中位数 / p95（ms） | DA-LIO 开启 平均 / 中位数 / p95（ms） |
| --- | ---: | ---: |
| 降采样体素滤波 `downsample_avg` | 3.461 / 3.375 / 4.338 | 3.484 / 3.389 / 4.328 |
| 批次选择 `batch_select` | — | 0.301 / 0.302 / 0.429 |
| 前向传播点云去畸变 `undistort` | 0.434 / 0.422 / 0.567 | 0.426 / 0.418 / 0.556 |
| 状态更新 `state_estimation` | 5.297 / 4.972 / 8.596 | 1.145 / 0.692 / 5.082 |
| 地图更新 `map_update` | 2.225 / 2.114 / 3.632 | 2.320 / 2.219 / 3.360 |
| **四阶段总处理 `StateProcess`** | **11.439 / 11.040 / 16.494** | **7.684 / 7.229 / 11.665** |

### 3.2 资源占用

| 模式 | 平均 RSS (MiB) | 峰值 RSS (MiB) | 平均 CPU（单核百分比） | 峰值 CPU（单核百分比） | 等效 CPU 核数 | 最大线程数 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| DA-LIO 关闭 | 248.9 | 434.9 | 85.6% | 164.6% | 0.86 | 23 |
| DA-LIO 开启 | 262.6 | 446.4 | 48.3% | 115.3% | 0.48 | 23 |

### 3.3 轨迹误差

| 指标 | DA-LIO 关闭 | DA-LIO 开启 |
| --- | ---: | ---: |
| ATE 平移 RMSE，全程 (m) | 1.3824 | 1.5597 |
| ATE 平移 RMSE，排除前 2 s (m) | 1.3832 | 1.5574 |
| ATE 旋转 RMSE，全程 (°) | 1.4125 | 1.5276 |
| ATE 旋转 RMSE，排除前 2 s (°) | 1.4135 | 1.5268 |
| RPE 平移 RMSE，1 帧 (m) | 0.0297 | 0.0324 |
| RPE 旋转 RMSE，1 帧 (°) | 0.3822 | 0.3910 |

匹配位姿数：关闭 2838，开启 2810；真值轨迹长度 1458.9 m。


## 4. 可视化

### 4.1 各阶段耗时

![自适应采样下各阶段平均与 p95 耗时](images/adaptive_mcd_timing.png)

左图按阶段堆叠平均耗时，柱顶数字为四阶段总平均值（与表中的 `StateProcess` 平均一致）。
右图堆叠各阶段 p95 耗时，柱高是各阶段 p95 之和，不等同于 `StateProcess` 的 p95；
`StateProcess` 的 p95 以第 2、3 节的表格为准。

### 4.2 CPU 与内存占用

![自适应采样下 CPU 和内存占用](images/adaptive_mcd_resources.png)

CPU 以 100% 表示一个逻辑核；峰值可超过 100%，表示并行关联短时使用了多个逻辑核。

### 4.3 轨迹误差

![自适应采样下 ATE 与 RPE](images/adaptive_mcd_accuracy.png)

图中为全程 ATE 和 1 帧步长的 RPE。排除前 2 s 的结果见第 2、3 节的表格。

## 5. 结论

1. 在自适应采样下，DA-LIO 的状态更新阶段显著缩短：白天 5.573 → 1.232 ms（约 77.9%），
   夜间 5.297 → 1.145 ms（约 78.4%）；增加的批次选择阶段约 0.30 ms。
   四阶段总处理 `StateProcess` 白天 12.086 → 8.032 ms（约 33.5%），夜间
   11.439 → 7.684 ms（约 32.8%）。
2. 降采样、去畸变和地图更新不受 DA-LIO 影响，两组测量差异在正常波动范围内。
3. DA-LIO 减少了观测更新工作量，平均 CPU（单核百分比）白天 86.9% → 50.2%、夜间
   85.6% → 48.3%；峰值 CPU 仍可超过 100%，说明并行关联会短时使用多个逻辑核。
   平均 RSS 增加约 6.8 MiB（白天）和 13.7 MiB（夜间），峰值 RSS 增加约 5.4–11.6 MiB。
4. 轨迹误差表现随序列不同：白天 DA-LIO 平移 ATE 优于关闭模式（1.498 → 1.100 m），
   夜间则变差（1.382 → 1.560 m）；两个序列的旋转 ATE 和 RPE 均略高于关闭模式。
   当前每个模式仅一次完整运行，不能据此断言 DA-LIO 在所有场景下精度更好。
5. 状态更新 p95 明显高于中位数（例如白天开启模式中位数 0.695 ms、p95 5.856 ms），
   原因是少数帧触发了迭代内补选、全池回退或密集池切换。

## 6. 复现

原始输出位于 `results/mcd_adaptive/`（包含各运行的 `summary.json`、`trajectory.json`、
`observations.json`、`resources.csv`、`node.log`，以及 `trajectory_metrics.json`、
`trajectory_metrics.csv` 和 `report.md`）。

```bash
cd /home/ros/ros_ws/SuperLIO-SLAM
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR="$PWD/results/_roslog"

python3 src/Location/SuperLIO/scripts/benchmark_lio.py \
  --executable "$PWD/build/super_lio_slam/super_lio_node" \
  --bag /home/ros/dataset/MCD/ntu_night_04_os1_128 \
  --config "$PWD/src/Location/SuperLIO/config/common/mcd_ouster_adaptive_dalio.yaml" \
  --output "$PWD/results/mcd_adaptive/night_on" \
  --rate 1 --node-log-level warn
```

把 `mcd_ouster_adaptive_dalio.yaml` 换成 `mcd_ouster_adaptive.yaml` 即为 DA-LIO 关闭模式；
`ntu_day_10_os1_128` 同理。轨迹评估使用 `results/mcd_adaptive/evaluate.py`：先用
`atv_calib.yaml` 的 `body/os_imu` 外参把 `pose_inW.csv` 从 VN100 body 变换到 Ouster IMU，
再以 0.02 s 时间容差与 `/lio/odom` 关联，使用 evo 的 SE(3) Umeyama 对齐（不修正尺度）
计算 ATE，RPE 采用 1 帧步长。
