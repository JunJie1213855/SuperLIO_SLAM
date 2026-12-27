# 移植代码来源与许可

本目录保存 RPGO 内置 PCM、图求解器和最大团代码的来源与许可说明。原有 RPGO 的根目录 `LICENSE` 保留。

## 来源

- 上游：[MIT-SPARK/Kimera-RPGO](https://github.com/MIT-SPARK/Kimera-RPGO)
- 移植提交：`d28b4df0570d642a2bb00e511344ce1110f87519`
- 许可：[Kimera-RPGO-LICENSE.BSD](Kimera-RPGO-LICENSE.BSD)
- 最大团模块版权：[max_clique_finder-COPYRIGHT](max_clique_finder-COPYRIGHT)。该模块源自 Northwestern University，原始文件中的作者、论文及版权声明保留。

## 文件映射

| 上游位置 | RPGO 内的位置 |
| --- | --- |
| `include/KimeraRPGO/{GenericSolver,RobustSolver,SolverParams}.h` | `include/rpgo/core/` |
| `include/KimeraRPGO/outlier/` 中的头文件 | `include/rpgo/outlier/` |
| `include/KimeraRPGO/utils/` 中的头文件及 `Logger.h` | `include/rpgo/utils/` |
| `include/KimeraRPGO/max_clique_finder/*.h` | `include/rpgo/max_clique_finder/` |
| `src/{GenericSolver,RobustSolver}.cpp` | `src/core/` |
| `src/Logger.cpp`、`src/utils/GraphUtils.cpp` | `src/utils/` |
| `include/KimeraRPGO/max_clique_finder/*.cpp` | `src/max_clique_finder/` |

整合时调整了文件布局、头文件引用和命名空间：`KimeraRPGO` 改为 `rpgo::detail`，`FMC` 改为 `rpgo::detail::FMC`。保留的三维优化、PCM 和团搜索算法逻辑保持一致；后续移除了二维 PCM 接口、二维先验处理和二维 G2O 导出路径，并将 PCM 位姿模板限制为 `gtsam::Pose3`。上游 CMake 工程、示例、测试及 Git 元数据没有复制进 RPGO。

这些实现直接编译进 `librpgo.so`。公开调用仍使用 `rpgo::Backend`；内部的 `rpgo::detail` 类型不作为稳定 API。运行参数 `graph_solver=kimera_pcm` 为兼容已有配置保留该名称，并不表示链接外部 Kimera 库。
