# NarrowWide tracked-02：旧版与当前 Super-LIO 精度对比

- 日期：2026-12-29
- 数据：`/home/ros/dataset/NarrowWide/tracked-02`
- 旧版：`/home/ros/ros_ws/LIO-SLAM-ROS2`，commit `434c431`
- 当前版：`/home/ros/ros_ws/SuperLIO-SLAM`，commit `ef0df4e`
- 配置：两版都使用当前工作区的
  [narrowwide_tracked.yaml](../src/Location/SuperLIO/config/common/narrowwide_tracked.yaml)
- 运行条件：同一 bag、1.0 倍速完整回放，自适应采样开启，DA-LIO 关闭，RPGO 关闭，
  日志级别 `warn`；两版都处理了 5780 个 IMU/扫描帧，`valid=true`。
- 说明：旧版工作区停留在 `434c431`，未包含当前工作区后续的时间戳处理等提交；
  本报告比较的是两个工作区实际构建版本的整体表现，不是只回退某一个算法提交的
  单变量消融。

## 1. 评估方法

NarrowWide 官方 README 已确认 tracked robot 的真值是 VectorNav VN-100 IMU 位姿，
因此旧版和当前版的 `/lio/odom`（child frame 为 `imu`）都与真值处于同一坐标系，
不需要额外外参。

- 在估计时间戳对真值位置线性插值、姿态 SLERP，最大真值间隔 0.2 s，不外推。
- 每个方法分别做全程 SE(3) Umeyama 对齐，不修正尺度。
- 有效匹配 5779 个位姿，覆盖 577.8 s。
- 另外单独评估前 550 s，用于区分“正常段精度”和旧版末端发散的影响。
- RPE 使用 1 帧和 10 帧步长，约 0.1 s 和 1.0 s。

## 2. 全程结果

| 指标 | 旧版 LIO-SLAM-ROS2 | 当前版 SuperLIO-SLAM |
| --- | ---: | ---: |
| 匹配位姿 | 5779 | 5779 |
| ATE 平移 RMSE (m) | 14.8357 | **0.2272** |
| ATE 平移 median / max (m) | 1.5250 / 204.31 | 0.1572 / 0.646 |
| ATE 旋转 RMSE (°) | 8.0584 | **2.4955** |
| ATE 旋转 median / max (°) | 1.7278 / 73.71 | 1.7474 / 10.20 |
| RPE 1 帧平移 RMSE (m) | 0.28915 | **0.01014** |
| RPE 1 帧旋转 RMSE (°) | 0.72956 | **0.29778** |
| RPE 10 帧平移 RMSE (m) | 2.71872 | **0.05418** |
| RPE 10 帧旋转 RMSE (°) | 3.54822 | **0.57889** |
| 估计轨迹长度 (m) | 507.23 | 272.41 |
| 真值轨迹长度 (m) | 269.16 | 269.16 |

旧版全程 ATE 被末端发散主导，不能代表它在正常段的精度；下表给出前 550 s 的同一
评估。

## 3. 前 550 s 结果

| 指标 | 旧版 LIO-SLAM-ROS2 | 当前版 SuperLIO-SLAM |
| --- | ---: | ---: |
| ATE 平移 RMSE (m) | 0.2298 | **0.2100** |
| ATE 旋转 RMSE (°) | 2.3364 | **2.2285** |
| RPE 1 帧平移 RMSE (m) | 0.01070 | **0.01021** |
| RPE 1 帧旋转 RMSE (°) | 0.27915 | **0.25793** |
| RPE 10 帧平移 RMSE (m) | 0.05726 | **0.05411** |
| RPE 10 帧旋转 RMSE (°) | 0.48223 | **0.44682** |

在旧版尚未发散的区间，两版精度非常接近；当前版平移 ATE 约低 8.6%，旋转 ATE 约低
4.6%，局部 RPE 也略低。

## 4. 旧版末端发散

按前 550 s 对齐后观察完整轨迹：

| 时间 | 旧版相对真值的位置误差 |
| --- | ---: |
| 550 s | 约 0.66 m |
| 558.1 s | 首次超过 1 m |
| 565 s | 约 4.8 m |
| 566.6 s | 首次超过 10 m |
| 570.7 s | 首次超过 50 m |
| 575 s | 约 138 m |
| 577.8 s | 约 204 m |

旧版在约 558 s 后明显发散，而当前版全程没有出现同类跳变，最大位置误差为
0.646 m。当前版在保持相同名义精度的同时，显著提高了末端稳定性。

## 5. 可视化

![旧版与当前 Super-LIO 精度对比](images/narrowwide_old_vs_current_accuracy.png)

左上为前 550 s 对齐后的 XY 轨迹；右上和左下分别为位置/旋转误差随时间的对数曲线；
右下为全程与前 550 s 的平移 ATE RMSE 对比。

## 6. 结论

- 旧版 Super-LIO 在前 550 s 的精度与当前版同量级：ATE 平移 0.230 m 对 0.210 m，
  旋转 2.34° 对 2.23°；局部 RPE 也接近。
- 旧版在约 558 s 之后发散，全程 ATE 平移 RMSE 达到 14.84 m，最大误差 204 m，
  轨迹长度也被拉长到 507 m。
- 当前版全程 ATE 平移 RMSE 为 0.227 m、旋转 2.50°，与正常段精度一致，未出现
  末端发散。
- 因此这次对比中，当前 Super-LIO 的主要改进是长序列末端的鲁棒性；正常段的精度
  提升较小。

原始结果：`results/narrowwide_old_superlio/old_adaptive/`（旧版）、
`results/narrowwide_tracked_02_accuracy/`（当前版）和
`results/narrowwide_old_superlio/accuracy_comparison.json`（统一评估结果）。
