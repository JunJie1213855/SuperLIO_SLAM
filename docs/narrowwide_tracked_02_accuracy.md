# NarrowWide tracked-02 精度评估（Super-LIO）

- 日期：2026-12-29
- 数据：`/home/ros/dataset/NarrowWide/tracked-02`
- 算法：Super-LIO 前端，自适应采样开启，DA-LIO 关闭，RPGO 关闭
- 配置：[narrowwide_tracked.yaml](../src/Location/SuperLIO/config/common/narrowwide_tracked.yaml)
- 估计轨迹：`maps/narrowwide_tracked_02/trajectory_imu.tum`
- 真值：`/home/ros/dataset/NarrowWide/groundtruth/gt_tracked-02.txt`

## 1. 坐标系和真值

NarrowWide 官方 README 说明，真值轨迹是各平台 IMU 的位姿：
tracked robot 使用 VectorNav VN-100，因此 tracked-02 的真值就是 IMU 位姿。
本次估计来自 `/lio/odom`，child frame 为 `imu`，两者可直接比较，不需要额外的
LiDAR-IMU 或 body-IMU 外参。之前 A-02 报告中“真值坐标系未确认”的限制在 tracked-02
上已经由官方数据说明消除。

## 2. 评估方法

- 真值 5783 个采样，估计 5780 个采样。
- 在估计时间戳对真值位置线性插值、姿态 SLERP，不外推，最大真值间隔 0.2 s。
- 有效匹配 5779 个位姿，覆盖 577.8 s。
- 使用全程 SE(3) Umeyama 对齐，不修正尺度；对应对齐后的估计轨迹保存为
  `results/narrowwide_tracked_02_accuracy/estimated_aligned.tum`。
- 同时计算排除前 2 s 的结果；RPE 使用 1 帧和 10 帧步长（约 0.1 s / 1.0 s）。
- 真值路径长度 269.16 m，估计路径长度 272.41 m。

## 3. 结果

### 3.1 ATE

| 指标 | 全程 | 排除前 2 s |
| --- | ---: | ---: |
| ATE 平移 RMSE (m) | 0.2272 | 0.2259 |
| ATE 平移 mean / median (m) | 0.1866 / 0.1572 | 0.1856 / 0.1566 |
| ATE 平移 p95 / max (m) | 0.4926 / 0.6457 | 0.4926 / 0.6457 |
| ATE 旋转 RMSE (°) | 2.4955 | 2.4501 |
| ATE 旋转 mean / median (°) | 2.1612 / 1.7474 | 2.1395 / 1.7451 |
| ATE 旋转 p95 / max (°) | 3.1727 / 10.2021 | 3.1727 / 10.2021 |

### 3.2 RPE

| 指标 | 平移 RMSE | 旋转 RMSE |
| --- | ---: | ---: |
| RPE，1 帧（约 0.1 s） | 0.01014 m | 0.2978° |
| RPE，10 帧（约 1.0 s） | 0.05418 m | 0.5789° |

### 3.3 回环一致性

轨迹首末位置差：

| 轨迹 | 首末位置差 (m) |
| --- | ---: |
| 真值 | 0.193 |
| Super-LIO 估计 | 0.214 |

该序列首尾回到起点；估计的首末差与真值相差约 0.02 m，说明这次短序列没有明显的
闭环累积漂移。估计路径长度比真值多约 1.2%，主要来自局部噪声和位姿抖动。

## 4. 与官方基准的参考对比

NarrowWide 官方 README 给出的 tracked-02 平移 ATE RMSE 为：

| 方法 | ATE 平移 RMSE (m) |
| --- | ---: |
| FASTER-LIO | 0.11 |
| GenZ-LIO | 0.12 |
| 官方 baseline + adaptive voxel | 0.20 |
| FAST-LIO2 | 0.23 |
| 本次 Super-LIO | 0.227 |

官方表格与本次评估都基于同一条真值，但具体关联/对齐实现可能存在细节差异；
这里只作为量级参考。当前 Super-LIO 自适应配置的结果与官方 FAST-LIO2 量级接近，
高于官方 GenZ-LIO 报告值。

## 5. 可视化

![NarrowWide tracked-02 精度评估](images/narrowwide_tracked_02_accuracy.png)

左上为 GT 与 SE(3) 对齐轨迹，右上为平移误差随时间变化，左下为旋转误差，
右下为平移误差 CDF。

## 6. 结论

- 当前 Super-LIO 自适应配置在 tracked-02 上平移 ATE RMSE 为 **0.227 m**，
  相对 269 m 轨迹约 **0.084%**；旋转 ATE RMSE 为 **2.50°**。
- 局部一致性 RPE 为 1 帧 1.0 cm / 0.30°，10 帧 5.4 cm / 0.58°。
- 首末位置差 0.214 m，与真值自身的 0.193 m 接近，未见明显闭环累计漂移。
- 本次只评估了一个前端配置、一次完整运行；没有重复实验统计，也没有纳入 RPGO
  回环优化结果。
- 与旧版 `/home/ros/ros_ws/LIO-SLAM-ROS2` 的 Super-LIO 对比见
  [旧版与当前版精度对比](narrowwide_old_vs_current_accuracy.md)。
- MCD 两条序列上的旧版/当前版对比见
  [MCD 旧版与当前版精度对比](mcd_old_vs_current_accuracy.md)。
