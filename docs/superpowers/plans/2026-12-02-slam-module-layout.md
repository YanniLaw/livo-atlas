# SLAM 模块目录整理实施计划

> 以下验收适用于提交 `322b0ae`。升级到独立位姿图库时，请使用[后续迁移计划](2026-12-02-pose-graph-backend.md)。

基线为 `60872cb`。先单独提交本计划和设计，再实施目录变更。[模块设计](../specs/2026-12-02-slam-module-layout-design.md)

## 1. 归位声明与实现

- [x] 按设计表建立规范公开头，六个旧入口转发到同一份声明。将 `LoopClosure` 的声明与定义归入同名文件，将搜索实现迁到 `loop_search.cc`，更新 `cmake/loop_closure.cmake` 与 `cmake/online_backend.cmake` 的源清单。
- [x] 更新 `src/`、公开头和工具的 include。私有准入头改为 `loop_admission_stages.h`；旧求解接口归入 `optimization`，异步位姿图仍位于 `src/pose_graph`。清理本地空的 `src/backend`。
- [x] 检查所有新头的保护宏，避免同名头、循环包含和依赖传递导致的偶然编译成功。

## 2. 迁移测试与现行文档

- [x] 将 `tests/backend` 中的测试和夹具按回环、求解和调度职责分配到 `tests/loop_closure`、`tests/optimization`、`tests/pose_graph`。同步调整 `cmake/tests.cmake` 和夹具引用，保留已有测试目标名称。
- [x] 在现有安装消费者中验证新旧入口，包括旧 `PoseGraph` 的前置声明、旧任务头能构造 `LoopClosure`、以及仅通过安装前缀包含并链接新的模块接口。
- [x] 更新 `docs/core-build.md` 的源码树和 SDK 迁移表，修正当前回环、位姿图使用文档的链接。历史实施记录继续记录各自版本。

## 3. 验收与交付

- [x] 普通 CMake 使用 `LIVO_ATLAS_ROS_VERSION=0` 在新的构建目录安装到空前缀。运行模块回归，用 `find_package(livo_atlas CONFIG REQUIRED)` 编译、链接并运行外部消费者。
- [x] 在 Noetic 工作区重编 `fastlivo_mapping` 和调整过源路径的测试，运行相应 CTest。Humble 配置并编译共享代码和节点，运行相关原生测试。
- [x] 用 `git grep` 核对旧路径只出现在兼容头、兼容性测试和迁移文档。检查安装产物、公共和私有保护宏以及 `git diff --check`，再本地提交实现。

## 在另一台机器复核 SDK 兼容性

完成普通 CMake 安装后，在包目录运行以下命令。将安装前缀和依赖前缀加入 `CMAKE_PREFIX_PATH`。这个外部工程分别使用新旧头文件编译并运行同一项回环任务。[独立 SDK 构建](../../core-build.md#普通-cmake-工程)

```bash
cmake -S tests/installed_admission_consumer -B build-admission-consumer \
  -Dlivo_atlas_DIR="$PWD/install-core/lib/cmake/livo_atlas"
cmake --build build-admission-consumer
(cd build-admission-consumer && ctest --output-on-failure)
```

## 本机验收结果

| 环境 | 验收结果 |
| --- | --- |
| 无 ROS 的 Release SDK | 全部 83 项 CTest 通过。安装到空前缀后，5 个独立工程的 6 个程序编译、链接并运行通过。六个旧入口和九个规范入口分别作为唯一工程头通过编译。 |
| ROS1 Noetic | `fastlivo_mapping` 构建通过。19 组相关 CTest 共 215 个用例通过，节点 rostest 的 42 个用例通过。3 个使用 catkin 导出库的新旧接口消费者通过。 |
| ROS2 Humble | `fastlivo_mapping` 构建通过。含 `ros2_node_test` 的 16 组相关 CTest 全部通过。 |
| 目录和导出符号 | 159 个工程头文件的保护宏唯一。四个 Noetic 共享库中，35 个相关公开符号的签名与所属库均与迁移前一致。 |

此次验收覆盖模块行为、节点接入和安装兼容性。未回放 bag。构建与测试日志位于工作区的 `validation/module-layout/`。
