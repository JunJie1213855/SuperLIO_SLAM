# 前端结构与维护约定

前端沿用 C++20。数值核心独立于 ROS；传感器适配、诊断、地图保存和参考地图定位各自维护状态。

| 入口 | 职责与边界 |
| --- | --- |
| LioConfig | 启动配置及校验；实例拥有字符串和路径 |
| MeasurementSynchronizer | 原始传感器时间上的队列和扫描出队 |
| LioFrontend | 静止初始化、四帧地图播种、传播、去畸变、采样、观测与入图 |
| PlaneObservationModel | 共用点到面计算，分别组织普通和 DALIO 选择策略 |
| ROSWrapper | ROS 参数、传感器解码、输出消息及 TF；通过回调接入高频预测 |
| ObservationPublisher | 标量迭代计数及按需残差诊断编码 |
| SuperLIO | 普通节点编排与运行对象生命周期 |
| SuperLIOReLoc | 组合运行器，管理局部窗口、异步配准、结果验收及坐标接管 |
| MapRecorder | 会话分片、尾部刷新、最终地图及必须检查的 I/O 结果 |

正常帧顺序为同步、传播/去畸变、采样、观测更新、插图、发布和记录。计时开关使用同一条执行路径；frame_total 包含数值处理、诊断、输出和记录调用，StateProcess 包含传播至地图更新。

## 数据与生命周期

- FrameData 与前端放在同一头文件，区分 deskewed、estimation、mapping。
- 固定采样共享估计/入图点云；自适应采样分别使用 d 和 d/2。
- frame() 和观测工作区属于当前帧视图。后台任务深拷贝扫描和地图，单独复制智能指针不等于冻结内容。
- 前端修改、IMU 高频预测和重定位接管在同一个互斥传感器组执行。后台只处理快照，退出时等待工作线程结束。
- 每个运行器拥有配置、滤波器、初始化统计、地图和工作区。LioFrontend::reset() 清理数值会话；ROS 同步缓冲由适配器独立管理。

## C++ 用法

- 常量归所属类或模块，维度常量放在 ESKF，平面门限放在观测模型。
- 结构化绑定用于具名记录遍历。
- std::string_view 用于参数名和当次只读文本；配置、异步任务、错误和持久状态使用拥有存储的类型。
- ScopedTimer 借用阶段名，调用处使用字符串字面量；Timer 的持久名称键拥有字符串。
- DALIO 临时容器使用实例私有 std::pmr::unsynchronized_pool_resource。分配发生在并行循环外；自定义上游资源须长寿于模型。
- [[nodiscard]] 约束更新和保存结果。有效关联数与 DALIO 保留方向数分别解释。

## 行为修正与兼容

保留现有 YAML 键名和输出话题。voxel_fliter_size 的历史拼写保留在参数边界。读取器继续接受历史未生效选项，固定/自适应选择由 lio.downsample.mode 控制。

明确修正包括：缺省迭代次数为 4、发布步长为 1、缺省 LiDAR 外参为单位变换；非法参数和外参数组在索引前拒绝；帧计数仅推进一次；同步包含可用的扫描末端 IMU；非有限观测更新回滚内部状态。

地图路径支持绝对路径，原有相对路径仍相对于包源目录。分片写入 PCD/run_* 独立会话目录，只合并本次分片。保存错误返回 SaveResult；启用保存时零间隔无效，负间隔保留内存累计模式。

## 构建与验证

在仓库根目录构建不含 ROS/RPGO 的数值核心：

```bash
cmake -S src/Location/SuperLIO -B build_core \
  -DSUPERLIO_CORE_ONLY=ON -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build_core -j3
ctest --test-dir build_core --output-on-failure
```

完整节点沿用 README 的 ROS/Livox/RPGO 环境。测试覆盖点到面、DALIO、采样、配置所有权、重置、同步、保存失败和动态重定位；ROS 配置测试遍历现有传感器 YAML。

## 性能测量

scripts/benchmark_lio.py 只读 SQLite 录包，按原始记录时间发送选定传感器的 CDR 字节，采样独立节点 PID。计算时间从节点计时器读取，RSS/CPU 从 /proc 读取。

```bash
python3 src/Location/SuperLIO/scripts/benchmark_lio.py \
  --executable /absolute/build/super_lio_node \
  --bag /absolute/rosbag_directory \
  --config /absolute/sensor.yaml \
  --output /absolute/result_directory \
  --rate 1
```

读取端受磁盘限速时可使用 --preload，在启动被测节点前加载所选消息。预加载和回放进程内存均独立于节点 RSS，脚本检查可用 RAM。actual_replay_rate 应接近目标倍率才适合比较 CPU 均值。

输出包含 summary.json、轨迹、逐轮观测和 resources.csv。CPU 以 100% 代表一个逻辑核，进程总值可超过 100%；CSV 的 system_cpuN_percent 是整套 WSL 系统的各核活动，包含回放器和其他进程。
