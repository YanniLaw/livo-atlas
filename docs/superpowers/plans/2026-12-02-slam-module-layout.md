# SLAM 模块目录整理实施计划

基线为 `60872cb`。先单独提交本计划和设计，再实施目录变更。[模块设计](../specs/2026-12-02-slam-module-layout-design.md)

## 1. 归位声明与实现

- [ ] 按设计表建立规范公开头，六个旧入口转发到同一份声明。将 `LoopClosure` 的声明与定义归入同名文件，将搜索实现迁到 `loop_search.cc`，更新 `cmake/loop_closure.cmake` 与 `cmake/online_backend.cmake` 的源清单。
- [ ] 更新 `src/`、公开头和工具的 include。私有准入头改为 `loop_admission_stages.h`；旧求解接口归入 `optimization`，异步位姿图仍位于 `src/pose_graph`。清理本地空的 `src/backend`。
- [ ] 检查所有新头的保护宏，避免同名头、循环包含和依赖传递导致的偶然编译成功。

## 2. 迁移测试与现行文档

- [ ] 将 `tests/backend` 中的测试和夹具按回环、求解和调度职责分配到 `tests/loop_closure`、`tests/optimization`、`tests/pose_graph`。同步调整 `cmake/tests.cmake` 和夹具引用，保留已有测试目标名称。
- [ ] 在现有安装消费者中验证新旧入口，包括旧 `PoseGraph` 的前置声明、旧任务头能构造 `LoopClosure`、以及仅通过安装前缀包含并链接新的模块接口。
- [ ] 更新 `docs/core-build.md` 的源码树和 SDK 迁移表，修正当前回环、位姿图使用文档的链接。历史实施记录继续记录各自版本。

## 3. 验收与交付

- [ ] 普通 CMake 使用 `LIVO_ATLAS_ROS_VERSION=0` 在新的构建目录安装到空前缀。运行模块回归，用 `find_package(livo_atlas CONFIG REQUIRED)` 编译、链接并运行外部消费者。
- [ ] 在 Noetic 工作区重编 `fastlivo_mapping` 和调整过源路径的测试，运行相应 CTest。Humble 配置并编译共享代码和节点，运行相关原生测试。
- [ ] 用 `git grep` 核对旧路径只出现在兼容头、兼容性测试和迁移文档。检查安装产物、公共和私有保护宏以及 `git diff --check`，再本地提交实现。
