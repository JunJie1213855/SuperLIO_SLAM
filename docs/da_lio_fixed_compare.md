# 原始 Super-LIO 与原始 Super-LIO + DA-LIO 对比（固定采样，RPGO 关闭）

- 日期：2026-12-28
- 代码位置：`src/Location/SuperLIO`
- 代码版本：`9a8100e`
- 平台：Intel Core i7-10750H（6 核 12 线程）、16 GiB 内存、Ubuntu 22.04、ROS 2 Humble、Release 构建
- 数据：`ntu_day_10_os1_128`（324.68 s）和 `ntu_night_04_os1_128`（296.56 s）

## 1. 实验设置

两组实验都关闭自适应采样和 RPGO，使用固定体素降采样：

| 模式 | 传感器配置 | 采样 | DA-LIO | RPGO |
| --- | --- | --- | --- | --- |
| 原始 Super-LIO | [mcd_ouster.yaml](../src/Location/SuperLIO/config/common/mcd_ouster.yaml) | `fixed`，0.5 m | 关闭 | 关闭 |
| Super-LIO + DA-LIO | [mcd_ouster_dalio.yaml](../src/Location/SuperLIO/config/common/mcd_ouster_dalio.yaml) | `fixed`，0.5 m | 开启，阈值 30、批大小 256、密集池 8000 | 关闭 |

日志级别为 `warn`，无 RViz、无逐点观测订阅、关闭地图保存。每条序列按 1.0 倍速完整回放一次。
四次运行的实际回放倍率为 0.9999–1.0000，`target_rate_met`、`scan_coverage_met` 和
`valid` 均为 true。计时来自 `lio.eva.timer: true`，资源采样只统计 `super_lio_node` 进程。

## 2. 各阶段处理延时

### 2.1 ntu_day_10_os1_128

| 阶段 | 原始 Super-LIO 平均 / 中位数 / p95（ms） | DA-LIO 开启 平均 / 中位数 / p95（ms） |
| --- | ---: | ---: |
| 降采样体素滤波 `downsample_avg` | 1.248 / 1.199 / 1.612 | 1.098 / 1.089 / 1.321 |
| 批次选择 `batch_select` | — | 0.359 / 0.352 / 0.503 |
| 前向传播点云去畸变 `undistort` | 0.485 / 0.444 / 0.723 | 0.431 / 0.417 / 0.547 |
| 状态更新 `state_estimation` | 10.087 / 9.136 / 17.809 | 1.382 / 0.683 / 8.496 |
| 地图更新 `map_update` | 2.057 / 1.886 / 3.397 | 2.044 / 1.958 / 2.956 |
| **四阶段总处理 `StateProcess`** | **13.926 / 12.787 / 23.279** | **5.320 / 4.577 / 12.149** |

### 2.2 ntu_night_04_os1_128

| 阶段 | 原始 Super-LIO 平均 / 中位数 / p95（ms） | DA-LIO 开启 平均 / 中位数 / p95（ms） |
| --- | ---: | ---: |
| 降采样体素滤波 `downsample_avg` | 1.169 / 1.161 / 1.397 | 1.113 / 1.116 / 1.291 |
| 批次选择 `batch_select` | — | 0.348 / 0.342 / 0.497 |
| 前向传播点云去畸变 `undistort` | 0.445 / 0.432 / 0.592 | 0.425 / 0.419 / 0.553 |
| 状态更新 `state_estimation` | 8.368 / 8.003 / 12.982 | 1.240 / 0.689 / 6.754 |
| 地图更新 `map_update` | 1.700 / 1.583 / 2.745 | 1.960 / 1.862 / 2.845 |
| **四阶段总处理 `StateProcess`** | **11.724 / 11.242 / 17.430** | **5.093 / 4.507 / 10.517** |

## 3. 资源占用

| 数据集 | 模式 | 平均 RSS (MiB) | 峰值 RSS (MiB) | 平均 CPU（单核百分比） | 峰值 CPU（单核百分比） | 等效 CPU 核数 | 最大线程数 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 白天 | 原始 Super-LIO | 269.5 | 430.7 | 123.4% | 261% | 1.23 | 23 |
| 白天 | DA-LIO 开启 | 286.2 | 444.7 | 49.7% | 164% | 0.50 | 23 |
| 夜间 | 原始 Super-LIO | 245.6 | 430.2 | 113.1% | 197% | 1.13 | 23 |
| 夜间 | DA-LIO 开启 | 262.6 | 443.5 | 47.4% | 145% | 0.47 | 23 |

## 4. 轨迹误差

### 4.1 ntu_day_10_os1_128

| 指标 | 原始 Super-LIO | DA-LIO 开启 |
| --- | ---: | ---: |
| 匹配位姿数 | 3084 | 3149 |
| ATE 平移 RMSE，全程 (m) | 1.8421 | 1.5505 |
| ATE 平移 RMSE，排除前 2 s (m) | 1.8336 | 1.5452 |
| ATE 旋转 RMSE，全程 (°) | 2.3279 | 2.4060 |
| ATE 旋转 RMSE，排除前 2 s (°) | 1.4405 | 1.4470 |
| RPE 平移 RMSE，1 帧 (m) | 0.02686 | 0.02618 |
| RPE 旋转 RMSE，1 帧 (°) | 0.4968 | 0.5042 |

### 4.2 ntu_night_04_os1_128

| 指标 | 原始 Super-LIO | DA-LIO 开启 |
| --- | ---: | ---: |
| 匹配位姿数 | 2834 | 2849 |
| ATE 平移 RMSE，全程 (m) | 1.5685 | 1.6244 |
| ATE 平移 RMSE，排除前 2 s (m) | 1.5691 | 1.6236 |
| ATE 旋转 RMSE，全程 (°) | 1.5824 | 1.6150 |
| ATE 旋转 RMSE，排除前 2 s (°) | 1.5838 | 1.6152 |
| RPE 平移 RMSE，1 帧 (m) | 0.02793 | 0.02944 |
| RPE 旋转 RMSE，1 帧 (°) | 0.3804 | 0.3884 |

## 5. 可视化

![固定采样下 DA-LIO 关闭/开启的各阶段耗时](images/fixed_dalio_compare_timing.png)

![固定采样下 DA-LIO 关闭/开启的 CPU 与内存](images/fixed_dalio_compare_resources.png)

![固定采样下 DA-LIO 关闭/开启的轨迹误差](images/fixed_dalio_compare_accuracy.png)

## 6. 结论

1. 固定采样、RPGO 关闭时，DA-LIO 的状态更新阶段从 10.087 ms 降至 1.382 ms（白天，
   约 -86.3%），从 8.368 ms 降至 1.240 ms（夜间，约 -85.2%）；新增批次选择约 0.35 ms。
2. 四阶段总处理 `StateProcess` 从 13.926 → 5.320 ms（白天，约 -61.8%）和
   11.724 → 5.093 ms（夜间，约 -56.6%）。
3. 平均 CPU 占用从 1.23 核降到 0.50 核（白天），从 1.13 核降到 0.47 核（夜间）；
   平均 RSS 增加约 6%–7%，峰值 RSS 增加约 3%。
4. 精度表现依赖序列：白天 DA-LIO 将平移 ATE 从 1.842 m 降到 1.551 m（约 -15.8%），
   旋转 ATE 基本相当略差；夜间平移 ATE 从 1.569 m 升到 1.624 m（约 +3.6%），
   旋转 ATE 也略差。RPE 在两条序列上均相差很小。
5. 因此在固定采样下，DA-LIO 的主要收益是显著降低状态更新耗时和 CPU 占用，
   精度收益并不稳定；以上每种模式每条序列仅一次完整运行，仍有主机负载和单次采样波动。

## 7. 复现

原始 Super-LIO 结果位于 `results/mcd_fixed_dalio/day_off`、`night_off`；
DA-LIO 开启结果复用 `results/mcd_dalio_adaptive/day_fixed`、`night_fixed`。
统一评测结果在 `results/mcd_fixed_dalio/trajectory_metrics.json`，
评测与绘图脚本分别为 `results/mcd_fixed_dalio/evaluate.py`、`plot_results.py`。
