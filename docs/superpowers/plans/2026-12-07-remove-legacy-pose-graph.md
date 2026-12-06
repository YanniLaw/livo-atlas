# 统一 PoseGraph 与 Optimizer 的接口

`LivoSystem` 持有 `livo_atlas::pose_graph::PoseGraph`，负责异步调度和位姿提交。独立 GTSAM 求解统一由 `livo_atlas::Optimizer` 提供。移除转发到 `Optimizer` 的旧 `livo_atlas::PoseGraph` 和两个对应源文件。外部 C++ 调用方改用 `livo_atlas/optimization/optimizer.h` 及 `livo_atlas::Optimizer` 后重新编译。

- [x] 扩展安装版 SDK 检查，确认 `optimization/pose_graph.h` 在旧安装中触发失败。记录基线导出的求解器符号。
- [x] 移除旧头文件和实现，并从 `cmake/optimization.cmake` 及公开头清单删除对应条目。沿用 `livo_atlas::optimization` 链接目标。
- [x] 迁移求解器和系统测试，以及 CMake 和 catkin 共用的安装 SDK 示例。求解器测试改名为 `optimizer_test`，保留已有用例和断言。更新 `docs/core-build.md` 与 `docs/pose-graph.md` 中的迁移说明。
- [x] 验证 Noetic 和 Humble 的节点、公开头、求解器及异步位姿图。用空安装前缀编译和运行 SDK 调用方，检查旧求解入口的头文件及符号已移除。复核后本地提交。

## 验证记录

Noetic 的节点、公开头检查和测试目标均构建成功。求解器、位姿图系统及异步集成等 11 组回归通过。`loop_task_test` 的四个计时用例在加载基线安装库时也出现相同失败。这些用例在计时缓冲区刷新前读取 stderr。干净安装的三个 catkin SDK 调用测试通过，符号检查确认 `Optimizer` 接口可用，旧头文件及类符号已移除。

Humble 从校验过的源码构建成功，节点与后端等 12 组回归通过。回环计时组复现同四项基线失败。干净安装的三个 CMake SDK 调用测试通过。头文件、导出符号和已加载库均从本次安装核验。两端日志保存在工作空间的 `validation/remove-legacy-pose-graph`。
