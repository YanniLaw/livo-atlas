# 旧接口收敛实施计划

[设计文档](../specs/2026-12-08-remove-legacy-interfaces-design.md)

- [x] 冻结 `6b36bf7` 源码和当前 Noetic 产物，保存两份完整 bag 的基线。两次回放均确认加载了隔离目录中的 21 个工程库，并留存关键帧校验和及位姿记录。
- [x] 将 `ProcessNext()`、`RunLoopTask()` 的调用迁移到当前入口并删除薄包装。四个基线计时用例在读取日志前刷新缓冲区后通过。Noetic 的五组系统与回环测试通过，动态库已移除两个旧符号。
- [x] 在线读取统一使用 `ReadLoopClosureOptions()`，更新参数迁移说明。对照中旧读取器用独立文件的 9 m 覆盖了内联的 12 m，迁移后为 12 m。配置和离线回环工具两组回归通过。
- [x] 同步器、前端、IMU 单测和安装示例迁移到 `SynchronizedUpdate`，移除旧容器与重载。四组 Noetic 回归通过。Retail 的 LIO/VIO 更新为 1,352/1,351 次，CBD 为 1,184/1,183 次，输入、更新序列、轨迹、关键帧、回环及最终位姿与基线一致。生命周期检查中的 `libtbb.so.2` 泄漏报告在基线复现，针对该库抑制后 LiDAR 和视觉检查通过。
- [x] 将 `LivoSystem`、地图和轨迹 worker、高斯映射及其索引的旧完整事件迁到 `OnlineSubmapDelta`。19 组 Noetic 回归通过，覆盖追加、封存、优化、收尾、高斯渲染、持久化和评估调度。两份完整 bag 原速回放均无输入丢弃，更新顺序、LIO 迭代、轨迹、关键帧载荷、回环归档和所有位姿快照与同步阶段及基线一致。最终发布的关键帧轨迹忽略进程标识后也一致，Retail 为 172 帧、位姿版本 2，CBD 为 97 帧、位姿版本 1。
- [x] 删除三个旧 CMake 目标并规范两个物理库名。Noetic、Humble 和独立 CMake 均从空前缀安装，各通过四项下游检查，覆盖求解器、回环准入、位姿图和完整系统。安装头、CMake 目标、动态符号和运行时库路径均已核对。[SDK 迁移说明](../../core-build.md)

## 最终验证

- Noetic 通过 33 组 CTest。另用真实 ROS1 master 验证 20 个参数用例，并单独通过 3 个收尾超时用例。
- Humble 容器完成全量构建和公开头检查，通过 34 组 CTest，包含节点用例。
- 高斯回归使用模拟 worker 检查渲染、持久化及评估调度。真实 GPU worker 用例按测试配置跳过。
- 本机日志和回放对照保存在工作空间的 `validation/remove-legacy-interfaces`。`baseline-vs-sync.json` 和 `baseline-vs-delta.json` 分别记录两次迁移对照。
