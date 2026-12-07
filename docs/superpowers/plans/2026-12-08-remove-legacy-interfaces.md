# 旧接口收敛实施计划

[设计文档](../specs/2026-12-08-remove-legacy-interfaces-design.md)

- [ ] 冻结 `6b36bf7` 源码和当前 Noetic 产物，保存两份完整 bag 的基线。每次回放从隔离的构建快照加载库，留存关键帧校验和及位姿记录。
- [x] 将 `ProcessNext()`、`RunLoopTask()` 的调用迁移到当前入口并删除薄包装。四个基线计时失败在采集前刷新缓冲区后通过。Noetic 的五组系统与回环测试通过，动态库已移除两个旧符号。
- [x] 在线读取统一使用 `ReadLoopClosureOptions()`，更新参数迁移说明。对照中旧读取器用独立文件的 9 m 覆盖了内联的 12 m，迁移后为 12 m。配置和离线回环工具两组回归通过。
- [ ] 迁移同步器、前端、IMU 单测及安装示例到 `SynchronizedUpdate`。删除两种旧容器、兼容重载及旧 IMU 去畸变入口。验证状态推进和点云有效期后，保存本阶段构建并回放两份 bag。
- [ ] 将 `LivoSystem`、地图和轨迹 worker、高斯映射及其索引的旧完整事件迁到 `OnlineSubmapDelta`。更新测试和 SDK 示例，验证回调读取、追加、封存、优化及收尾。保存本阶段构建并回放两份 bag。
- [ ] 删除三个旧 CMake 目标并规范两个物理库名。更新 catkin、安装消费者和迁移说明，从空安装前缀验证 Noetic、Humble、独立 CMake。核对各批结果并提交。
