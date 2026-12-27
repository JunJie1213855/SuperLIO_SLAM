# 自适应滤波 + DA-LIO + RPGO 开启/关闭对比（MCD NTU）

- 日期：2026-12-27
- 代码位置：`src/Location/SuperLIO`、`src/RPGO`
- 代码版本：`9a8100e`
- 平台：Intel Core i7-10750H（6 核 12 线程）、16 GiB 内存、Ubuntu 22.04、ROS 2 Humble、Release 构建
- 数据：`ntu_day_10_os1_128`（324.68 s）和 `ntu_night_04_os1_128`（296.56 s）

## 1. 实验设置

Super-LIO 前端全部开启：自适应采样、逐批次观测（DA-LIO）和退化方向抑制，
使用 [mcd_ouster_adaptive_dalio.yaml](../src/Location/SuperLIO/config/common/mcd_ouster_adaptive_dalio.yaml)：

```yaml
lio.downsample.mode: adaptive
lio.dalio.enable: true
lio.dalio.min_eigenvalue: 30.0
lio.dalio.batch_size: 256
lio.dalio.dense_max_points: 8000
```

“关闭 RPGO”直接复用上一轮同一前端配置的测量结果（`results/mcd_adaptive/day_on`、
`night_on`）。“开启 RPGO”使用标准 MCD 配置：

| 类别 | 文件 |
| --- | --- |
| backend | [outdoor.yaml](../src/RPGO/config/backend/outdoor.yaml) |
| adapter | [superlio_mcd.yaml](../src/RPGO/config/adapter/superlio_mcd.yaml) |
| descriptor | [mcd.yaml](../src/RPGO/config/descriptor/mcd.yaml) |
| registration | [outdoor.yaml](../src/RPGO/config/registration/outdoor.yaml) |

RPGO 开启 `enable_loop_closing`，使用 SOLiD 描述子、`kimera_pcm` 图求解器，
关闭 Session 录制和地图保存，只打开阶段计时输出（`timing_dir`）。
两次完整回放均 `valid=true`、实际回放倍率约 1.000；白天接受 5 个回环，
生成 1009 个关键帧，夜间接受 2 个回环，生成 817 个关键帧。

## 2. 前端各阶段处理延时

### 2.1 ntu_day_10_os1_128

| 阶段 | RPGO 关闭 平均 / 中位数 / p95（ms） | RPGO 开启 平均 / 中位数 / p95（ms） |
| --- | ---: | ---: |
| 降采样体素滤波 `downsample_avg` | 3.517 / 3.435 / 4.342 | 3.517 / 3.399 / 4.511 |
| 批次选择 `batch_select` | 0.304 / 0.292 / 0.441 | 0.316 / 0.307 / 0.475 |
| 前向传播点云去畸变 `undistort` | 0.426 / 0.413 / 0.540 | 0.444 / 0.426 / 0.579 |
| 状态更新 `state_estimation` | 1.232 / 0.695 / 5.856 | 1.209 / 0.731 / 5.391 |
| 地图更新 `map_update` | 2.545 / 2.446 / 3.740 | 2.586 / 2.473 / 3.834 |
| **四阶段总处理 `StateProcess`** | **8.032 / 7.443 / 12.796** | **8.079 / 7.484 / 12.240** |

输出发布 `Output` 从 0.231 ms 增至 0.288 ms（p95 0.377 → 0.456 ms），
完整回调 `frame_total` 从 8.293 ms 增至 8.395 ms。

### 2.2 ntu_night_04_os1_128

| 阶段 | RPGO 关闭 平均 / 中位数 / p95（ms） | RPGO 开启 平均 / 中位数 / p95（ms） |
| --- | ---: | ---: |
| 降采样体素滤波 `downsample_avg` | 3.484 / 3.389 / 4.328 | 3.512 / 3.419 / 4.441 |
| 批次选择 `batch_select` | 0.301 / 0.302 / 0.429 | 0.310 / 0.306 / 0.449 |
| 前向传播点云去畸变 `undistort` | 0.426 / 0.418 / 0.556 | 0.438 / 0.429 / 0.575 |
| 状态更新 `state_estimation` | 1.145 / 0.692 / 5.082 | 1.236 / 0.730 / 5.441 |
| 地图更新 `map_update` | 2.320 / 2.219 / 3.360 | 2.403 / 2.305 / 3.628 |
| **四阶段总处理 `StateProcess`** | **7.684 / 7.229 / 11.665** | **7.906 / 7.344 / 12.306** |

输出发布 `Output` 从 0.207 ms 增至 0.271 ms（p95 0.333 → 0.424 ms），
完整回调 `frame_total` 从 7.913 ms 增至 8.213 ms。

## 3. 资源占用

RPGO 开启时同时统计 `super_lio_node` 和 `rpgo_backend_node` 两个进程；
RPGO 关闭行是此前的 `super_lio_node` 单进程测量。CPU 以 100% 表示一个逻辑核，
合并峰值取逐采样点两进程之和的最大值。

### 3.1 ntu_day_10_os1_128

| 进程 | 平均 CPU | 峰值 CPU | 等效核数 | 平均 RSS (MiB) | 峰值 RSS (MiB) | 最大线程数 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| RPGO 关闭（仅前端） | 50.2% | 155% | 0.50 | 279.5 | 440.3 | 23 |
| RPGO 开启：前端 | 48.6% | 111% | 0.49 | 284.0 | 441.3 | 23 |
| RPGO 开启：RPGO | 5.9% | 299% | 0.06 | 288.0 | 595.3 | 16 |
| **RPGO 开启：合计** | **54.5%** | **349%** | **0.54** | **572.0** | **997.7** | **39** |

### 3.2 ntu_night_04_os1_128

| 进程 | 平均 CPU | 峰值 CPU | 等效核数 | 平均 RSS (MiB) | 峰值 RSS (MiB) | 最大线程数 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| RPGO 关闭（仅前端） | 48.3% | 115% | 0.48 | 262.6 | 446.4 | 23 |
| RPGO 开启：前端 | 48.2% | 123% | 0.48 | 264.6 | 447.5 | 23 |
| RPGO 开启：RPGO | 2.2% | 112% | 0.02 | 252.7 | 608.1 | 16 |
| **RPGO 开启：合计** | **50.5%** | **171%** | **0.50** | **517.2** | **939.4** | **39** |

RPGO 开启后平均 CPU 仅增加约 4%–8%，但峰值 CPU 因后台配准和图优化短时上升；
平均内存接近翻倍，主要来自 RPGO 保留关键帧点云、描述子和优化图。

## 4. RPGO 自身阶段耗时

| 阶段 | 白天 次数 | 白天 平均 / p95（ms） | 夜间 次数 | 夜间 平均 / p95（ms） |
| --- | ---: | ---: | ---: | ---: |
| 候选检索 `candidate_search` | 915 | 0.066 / 0.370 | 779 | 0.043 / 0.332 |
| 点云滤波 `cloud_filter` | 1009 | 0.317 / 0.492 | 817 | 0.305 / 0.473 |
| 描述子提取 `descriptor_extract` | 1009 | 0.530 / 0.798 | 817 | 0.517 / 0.803 |
| 精配准 `fine_registration` | 27 | 130.047 / 190.386 | 2 | 104.834 / 108.439 |
| 关键帧接入总计 `ingest_total` | 1009 | 1.395 / 1.978 | 817 | 1.263 / 1.856 |
| 里程计图节点更新 `odometry_update` | 1009 | 0.276 / 0.331 | 817 | 0.216 / 0.315 |
| 图优化 `pgo` | 5 | 20.546 / 25.061 | 2 | 4.432 / 6.063 |
| 位姿写回 `pose_update` | 5 | 0.720 / 1.035 | 2 | 0.415 / 0.457 |
| 配准排队等待 `queue_wait` | 12 | 39.658 / 173.204 | 2 | 0.027 / 0.041 |
| 配准任务总计 `registration_task_total` | 12 | 306.021 / 653.120 | 2 | 114.220 / 116.836 |
| 源子图组装 `source_submap` | 11 | 1.873 / 2.575 | 2 | 2.509 / 3.127 |
| 目标子图组装 `target_submap` | 12 | 1.389 / 1.844 | 2 | 1.485 / 1.521 |

RPGO 的主要计算开销在后台配准任务；白天回环候选和精配准次数更多，因此 RPGO
平均 CPU 和 `pgo` 次数都高于夜间。`queue_wait` 是后台异步等待时间，不是前端阻塞。

## 5. 轨迹误差

真值仍用 `atv_calib.yaml` 的 `body/os_imu` 外参从 VN100 body 转到 Ouster IMU，
以 0.02 s 容差关联，使用 evo 的 SE(3) Umeyama 对齐（不修正尺度）计算 ATE。
RPGO 优化轨迹使用 `/lio_slam/path` 中全部关键帧的优化位姿，关键帧位置使用前端
原始位姿。下表中的“前端原始”是同一 RPGO 开启运行中的 `/lio/odom` 全帧轨迹。

### 5.1 ntu_day_10_os1_128

| 指标 | RPGO 关闭（此前测量） | RPGO 开启：前端原始 | RPGO 开启：优化关键帧 |
| --- | ---: | ---: | ---: |
| 匹配位姿数 | 3109 | 3117 | 1009 |
| ATE 平移 RMSE，全程 (m) | 1.1004 | 1.1660 | 0.8343 |
| ATE 平移 RMSE，排除前 2 s (m) | 1.0969 | 1.1584 | 0.8333 |
| ATE 旋转 RMSE，全程 (°) | 2.370 | 2.228 | 1.832 |
| ATE 旋转 RMSE，排除前 2 s (°) | 1.372 | 1.326 | 1.297 |

为隔离评估位姿集合的影响，把此前前端轨迹限制到相同的 RPGO 关键帧时间戳：
平移 ATE 从 1.0505 m 降到 0.8343 m（约 20.6%），旋转 ATE 从 1.896° 降到 1.832°。

### 5.2 ntu_night_04_os1_128

| 指标 | RPGO 关闭（此前测量） | RPGO 开启：前端原始 | RPGO 开启：优化关键帧 |
| --- | ---: | ---: | ---: |
| 匹配位姿数 | 2810 | 2823 | 815 |
| ATE 平移 RMSE，全程 (m) | 1.5597 | 1.4099 | 1.3843 |
| ATE 平移 RMSE，排除前 2 s (m) | 1.5574 | 1.4097 | 1.3842 |
| ATE 旋转 RMSE，全程 (°) | 1.528 | 1.431 | 1.418 |
| ATE 旋转 RMSE，排除前 2 s (°) | 1.527 | 1.432 | 1.418 |

把此前前端轨迹限制到相同的 RPGO 关键帧时间戳：平移 ATE 从 1.4899 m 降到
1.3843 m（约 7.1%），旋转 ATE 从 1.478° 降到 1.418°。

前端逐帧 RPE 基本不变（白天平移 0.0279 → 0.0276 m，夜间 0.0324 → 0.0312 m；
旋转变化小于 0.001°）。RPGO 优化轨迹的关键帧间距约 1.5 m，其逐关键帧 RPE
不能与前端 10 Hz 逐帧 RPE 直接比较。

## 6. 可视化

![Super-LIO 各阶段耗时：RPGO 关闭/开启](images/rpgo_compare_timing.png)

![CPU 与内存：RPGO 关闭/开启](images/rpgo_compare_resources.png)

![RPGO 优化前后轨迹误差](images/rpgo_compare_accuracy.png)

## 7. 结论

1. RPGO 开启后，Super-LIO 前端各阶段耗时基本不变：四阶段总处理白天
   8.032 → 8.079 ms，夜间 7.684 → 7.906 ms；只有输出发布和完整回调略增。
2. RPGO 的资源代价主要来自后端进程：RPGO 自身平均占 0.02–0.06 个逻辑核，
   但后台配准/graph 优化时峰值可达 112%–299%；两进程合计平均 CPU 从 0.48–0.50
   核升到 0.50–0.54 核，峰值可达 171%–349%。
3. 内存增加明显：合计平均 RSS 从 262.6–279.5 MiB 增至 517.2–572.0 MiB，
   峰值约 939–998 MiB。主要来自 RPGO 关键帧点云、描述子和图状态。
4. RPGO 回环优化改善了全局精度：在相同关键帧集合上，平移 ATE 白天下降约 20.6%、
   夜间下降约 7.1%，旋转 ATE 也略有下降；前端本地的逐帧 RPE 基本不变。
5. 当前结果中白天接受 5 个回环、夜间接受 2 个，且每个模式每条序列仅一次完整运行；
   回环数量、配准耗时和精度收益仍需重复实验确认。

## 8. 复现

RPGO 开启的原始结果位于 `results/mcd_rpgo/day_rpgo_on`、`night_rpgo_on`，
包含前端 `node.log`、`summary.json`、`trajectory.json`，RPGO `rpgo.log`、
`rpgo_path.json`、`timing/timing_summary.csv` 和两进程逐采样资源 `resources.csv`。
评测脚本为 `results/mcd_rpgo/evaluate.py`，绘图脚本为
`results/mcd_rpgo/plot_results.py`；RPGO 回放与资源采样脚本为
`results/mcd_rpgo/benchmark_rpgo.py`。
