# 工作区第三方依赖

| 目录 | 用途 | 构建方式 |
| --- | --- | --- |
| `small_gicp/` | RPGO 回环和 SuperLIO 重定位的 CPU GICP / VGICP 精配准 | C++ 头文件库，由 RPGO 私有链接 |
| `kiss-matcher-simplify/` | SuperLIO 重定位和 RPGO 粗配准 | 随工作区默认构建，依赖 Eigen3、TBB、OpenMP、ROBIN、FLANN 和 LZ4 |

KISS-Matcher 源码、示例和许可证来自 `JunJie1213855/kiss-matcher-simplify` 的提交 `a76cb13`。

ROS 2 功能包在 `src/` 下发现，`COLCON_IGNORE` 将上游自带的包和示例排除在工作区构建之外。算法选项和运行方式见 [RPGO README](../src/RPGO/README.md) 与 [SuperLIO README](../src/Location/SuperLIO/README.md)。
