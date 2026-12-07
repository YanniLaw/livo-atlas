# 旧接口收敛实施计划

[设计文档](../specs/2026-12-08-remove-legacy-interfaces-design.md)

- [x] 冻结 `6b36bf7` 源码和当前 Noetic 产物，保存两份完整 bag 的基线。两次回放均确认加载了隔离目录中的 21 个工程库，并留存关键帧校验和及位姿记录。
- [x] 将 `ProcessNext()`、`RunLoopTask()` 的调用迁移到当前入口并删除薄包装。四个基线计时用例在读取日志前刷新缓冲区后通过。Noetic 的五组系统与回环测试通过，动态库已移除两个旧符号。
- [x] 在线读取统一使用 `ReadLoopClosureOptions()`，更新参数迁移说明。对照中旧读取器用独立文件的 9 m 覆盖了内联的 12 m，迁移后为 12 m。配置和离线回环工具两组回归通过。
- [x] 同步器、前端、IMU 单测和安装示例迁移到 `SynchronizedUpdate`，移除旧容器与重载。四组 Noetic 回归通过。Retail 的 LIO/VIO 更新为 1,352/1,351 次，CBD 为 1,184/1,183 次，输入、更新序列、轨迹、关键帧、回环及最终位姿与基线一致。生命周期检查中的 `libtbb.so.2` 泄漏报告在基线复现，针对该库抑制后 LiDAR 和视觉检查通过。
- [ ] 将 `LivoSystem`、地图和轨迹 worker、高斯映射及其索引的旧完整事件迁到 `OnlineSubmapDelta`。更新测试和 SDK 示例，验证回调读取、追加、封存、优化及收尾。保存本阶段构建并回放两份 bag。
- [ ] 删除三个旧 CMake 目标并规范两个物理库名。更新 catkin、安装消费者和迁移说明，从空安装前缀验证 Noetic、Humble、独立 CMake。核对各批结果并提交。
