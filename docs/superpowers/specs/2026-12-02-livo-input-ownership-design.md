# LivoNode 与 LivoSystem 输入边界设计

## 目标

以 `f838348` 为基线。让唯一的应用 `app::LivoNode` 直接管理 ROS 订阅、发布、执行器及启停。`LivoSystem` 直接持有纯 C++ 的 `SensorDispatcher`，独立 SDK 和 ROS 可以共用异步入口。

| 改动方案 | 影响 |
| --- | --- |
| 仅合并 ROS 包装 | 消除在线节点的间接访问，分发与同步的推进仍由应用协调。 |
| 合并 ROS 包装并下沉纯 C++ 分发 | 应用负责 ROS 生命周期，系统负责数据入队、分发及同步。独立 SDK 可选择直接接纳或异步入队。 |

采用第二种，分两个可验证阶段执行。`GaussianMapping` 继续在应用层异步消费已提交的地图增量。ROS 渲染、自由视角和 Python/CUDA worker 的生命周期沿用已有方式。

## 所有权和数据流

```text
main → RunLivo → app::LivoNode
                     ├─ 原生 ROS 订阅、LivoPublisher、接入诊断
                     ├─ 处理事件和启停
                     ├─ LivoSystem
                     │   ├─ SensorDispatcher
                     │   ├─ 同步器和前端
                     │   └─ PoseGraph
                     └─ 轨迹、几何、高斯输出 ← 已提交的地图增量
```

同一个 `src/app/livo_node.h` 声明节点，两端各在 `src/ros1/livo_node.cc`、`src/ros2/livo_node.cc` 实现订阅、发布和故障通告。发布器和消息转换沿用现有模块。共用 `Spin()` 和 `Finish()` 维持处理线程和执行器状态。原生 ROS 句柄、订阅、QoS 和传输诊断留在节点内。新的应用入口通过各平台的既有 ROS 目标构建。原安装的低层 `ros1::LivoNode`、`ros2::LivoNode` 构造接口迁移为 ROS 绑定加独立核心输入接口，使用旧 C++ 节点构造的调用方需要调整并重新编译。

## 输入、唤醒和故障

- `LivoSystem::Enqueue(Measurement)` 是多生产者入口，返回是否入队。每条测量仍由 FIFO 按成功入队顺序交付。LiDAR `driver_fix` 锚点、32 条批量上限、容量暂缓与普通接纳复查沿用原策略。
- `AddLidar()`、`AddImu()`、`AddImage()` 的同步接纳契约保持。`ProcessSensors()` 和 `DrainSensors()` 由唯一处理线程或已经接手的调用线程执行。传感器就绪、后端就绪、定时器和停止事件仍由节点的 `ProcessingEvents` 唤醒处理线程。
- `FailInput()` 只触及受锁保护的输入状态，可从 ROS 回调调用。处理线程先检查输入故障，再处理后端事件或分发数据。回调和容量检查在队列锁外执行，保留首个错误。Noetic 和 Humble 保留各自的订阅异常与中间件关闭行为。
- 节点记录接收、ROS 传输丢失和转换拒绝。核心给出队列待处理量、峰值、联合峰值、溢出、关闭拒绝和核心接纳失败的快照。节点汇总时沿用机器解析的现有日志字段。

## 停机与验证

节点先等待 ROS 回调及处理线程停止，再由调用线程关闭入口、排空可同步尾部，然后封口位姿图并完成输出。没有显式排空时，`SealInput()` 关闭入口。使用过异步入口的会话会处理队列及已派发到同步缓存的可同步尾部。同步 SDK 直接调用 `SealInput()` 或 `Finish()` 的结尾语义沿用现有行为。后端已就绪提交仍在处理线程交付，正常关停可在传感器停流后接收最终位姿版本。

验证分发顺序、同步与异步输入等价、入口封闭和首次故障。两端节点测试使用实际应用节点并覆盖订阅、发布、暂停时钟、最后一条转换和退出。两份 Noetic bag 对照局部轨迹、原始关键帧、子地图和入队诊断。构建和配置依然支持独立 SDK、ROS1 Noetic 和 ROS2 Humble。使用 C++17、GLOG 及 Google C++ 编码规范。

[实施计划](../plans/2026-12-02-livo-input-ownership.md)
