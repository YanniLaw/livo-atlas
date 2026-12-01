# 回环结果自动交付

`LivoSystem` 从 `SystemOptions::loop_closure` 读取本次会话配置。构造 `pose_graph::PoseGraph` 时创建回环归档，并应用 `pose_graph.max_pending_keyframes` 的覆盖值。运行中只有位姿图的线程池和串行队列能接纳回环。

原生查询的完成回调将结果放入串行队列。位姿图复核、归档并提交后唤醒系统处理线程。处理线程按提交顺序应用快照、调用已注册的消费者，并确认交付。该通知也能在最后一帧传感器数据之后唤醒 ROS 处理线程。提交确认和有限队列继续提供背压，并保留首个失败原因。

删除显式回环会话 `LoopBackend`、独立的 `LoopWorker::Submit/Wait/Take`、为轮询保留的单槽结果、授权及放弃分支。同步的 `LoopClosure::Run()` 可继续用于离线计算。系统所有者的 `HandleBackendReady()` 负责响应整个归档的就绪事件，包含关键帧和回环产生的位姿；ROS 处理循环自动调用它。独立 C++ 调用方沿用系统事件循环或正常的 `Update()/Finish()`。外部位姿输入和输出模块仍各自遵循原有的所有权约定。

下游应在构造系统前提供回环选项，有观测需求时订阅子地图更新或读取统计，整套系统通过 `LivoSystem::Finish()` 收尾。删除公开类并改变系统对象布局后，需要重新编译 C++ 使用方。

[实施计划](../plans/2026-12-02-automatic-loop-delivery.md)
