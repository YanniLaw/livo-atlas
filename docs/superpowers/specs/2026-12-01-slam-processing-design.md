# ROS1 与 ROS2 共用的 SLAM 处理流程

## 目标

ROS1 Noetic 和 ROS2 Humble 通过多线程执行器接收传感器数据，由同一套处理逻辑串行推进 `LivoSystem`。传感器入队和位姿图提交驱动处理。`main()` 负责初始化、调用应用入口和返回退出状态。异步 `PoseGraph` 归 `LivoSystem` 所有，在线 3DGS 继续通过独立 GPU worker 消费已提交的地图更新。

当前 Noetic 由 `main()` 轮询，Humble 由 1 ms 定时器推进 `ProcessNext()`。两端已经共用消息接纳逻辑。改动沿用现有的同步策略、前端算法、关键帧选择、后端线程池、ROS 话题和参数。回放与 SDK 的验证以这些现有行为为基准。 [当前入口](../../../src/app/livo_main.cc) · [Humble 节点](../../../src/ros2/livo_node.cc) · [共用接纳逻辑](../../../src/ros_common/sensor_input.cc)

## 调度方式

| 做法 | 取舍 |
| --- | --- |
| 将现有循环移到应用函数 | 入口会缩短，Noetic 主动轮询和 Humble 定时器仍各自推进处理。 |
| ROS 回调内直接推进前端 | 调用链短。某条输入使同步就绪时，该回调会承担点云预处理和前端计算，仍需串行保护系统。 |
| 回调入队后唤醒一个处理线程 | 两端可复用现有队列和单线程访问约束。需要为后端提交、输入故障和退出安排唤醒。采用这一方案。 |

Cartographer 的入口负责启动和收尾，传感器输入驱动本地 SLAM，本地结果进入异步位姿图。livo-atlas 用现有队列把 ROS 回调和耗时的本地估计隔开。 [Cartographer 入口](https://github.com/cartographer-project/cartographer_ros/blob/c138034db0c47fe0ea5a2abe516acae02190dbf5/cartographer_ros/cartographer_ros/node_main.cc#L50-L79) · [Cartographer 前端与位姿图交接](https://github.com/cartographer-project/cartographer/blob/877157a0d91788a7700221d87232d412cb3c1ef4/cartographer/mapping/internal/global_trajectory_builder.cc#L56-L87)

```text
ROS LiDAR / IMU / 图像回调
  → ConvertAndEnqueue() → SensorQueue → RunProcessing()
  → LivoSystem::AddLidar() / AddImu() / AddImage()
  → LivoSystem::Update() → 同步 → 前端估计
    ├─ 前端结果 → ROS 发布
    └─ 选中关键帧 → PoseGraph 异步处理
       → 提交并唤醒 RunProcessing()
       → LivoSystem 应用提交 → 轨迹、几何地图、3DGS
```

## 数据交接

`ConvertAndEnqueue()` 复用两端现有的消息转换函数，生成拥有底层数据的 `LidarScan`、`Imu` 或 `TimedImage`。成功接纳后通过 `SensorQueue` 交给处理线程。按实际成功入队顺序转交，保持 LiDAR 锚点和 IMU 驱动时间修正的现有语义。算法时间对齐由 `LivoSystem` 的缓冲和同步器负责。

`SensorQueue` 负责有界 FIFO、接纳失败和诊断。队列提供 `Push()`、取队和关闭操作。处理线程可先查看队首，再决定是否把它交给系统。运行期间由处理线程移除队首，传感器回调在队尾追加。取队时移动观测，队列锁在调用系统之前释放。系统接纳结果和内部缓冲计数由处理线程传给诊断，以维持现有合计峰值与拒绝计数。

`RunProcessing()` 负责把队首按类型转给系统。每轮常规转交上限为 32 条，随后至多尝试一次前端更新。若队首预计会触及核心缓冲限制，先推进同步。若同步返回 `kWaiting`，仍按现有规则对同一个队首执行一次接纳检查。同步器的点云、IMU 和图像缓冲由处理线程访问，ROS 回调通过 `SensorQueue` 交接数据。

## 唤醒和处理顺序

处理线程用一把互斥锁和 `std::condition_variable` 等待。应用内部记录哪些工作已就绪，并可合并同类通知。生产者先在各自的队列或状态里写入数据，释放相应的锁，再设置唤醒状态并调用 `notify_one()`。处理线程在等待锁内取走并清除当前唤醒状态，再到锁外执行工作。处理期间来的通知会留到下一轮。喂入观测、点云预处理、前端估计、后端回调和 ROS 发布都在等待锁外进行。

| 事件 | 处理线程的动作 |
| --- | --- |
| 传感器接纳成功 | 转交一批输入，调用 `Update()`。 |
| 输入超限或首个回调错误 | 唤醒并交付原始错误，启动失败收尾。 |
| `PoseGraph` 写好提交或记录首个终止错误 | 调用 `Update()` 收取提交或错误。即使传感器停流，这条路径也运行。 |
| IMU 传播到期 | 在处理线程上计算和发布传播结果。Noetic 沿用 ROS 时钟，Humble 沿用稳态时钟，两端保持现有 4 ms 间隔。 |
| 已启用的后台输出到期 | 只推进轨迹、几何地图和 3DGS 的 `Poll()`。首版沿用 Humble 现有 1 ms 墙钟节拍做输出检查，仅在启用这些输出时安排。输出检查也可随传感器或后端工作推进。 |
| 退出 | 结束在线处理循环，交接到应用的收尾流程。 |

处理线程每轮检查停止，并给到期的传播和输出一次运行机会。`kReady`、`kImageDropped` 和 `kInvalidCloud` 都表示同步器取得了进展，可以继续。接入队列仍有待转交数据，或这一轮在同步返回 `kWaiting` 后又转交了队首，也要立即再尝试一轮。接入队列为空、同步器在等待后续观测且无其他就绪工作时，线程进入等待。

`LivoSystem::Update()` 保持先检查后端、再尝试前端同步的顺序。因此在一个处理轮次中交付的全局修正，可以被同一轮的前端发布使用。`SyncStatus` 仍报告前端同步进度。位姿图提交即使与 `kWaiting` 同轮发生，也要交付并执行 `AcknowledgeCommit()`，让后端继续处理下一项。

后端就绪通知通过 `LivoSystem` 的构造重载接收，与 `SystemOptions` 配置分开。已有构造函数转发到同一实现。回调由内部 `PoseGraph` 保存，适用于所有启用关键帧归档的模式。位姿图写好提交或记录首个终止错误后，在释放图内部锁后调用它。通知只设置应用的唤醒状态，按无异常回调约定执行。应用的等待状态活到 `LivoSystem` 及其位姿图销毁之后。 [位姿图提交与确认](../../../src/pose_graph/pose_graph.cc#L216) · [系统提交交付](../../../src/core/livo_system.cc#L640)

## 命名与接口

| 现有名称 | 设计名称 | 使用约定 |
| --- | --- | --- |
| `SensorInput` | `SensorQueue` | 位于 `ros_common`，两个 ROS 版本共用。 |
| `ReceiveInput()` | `ConvertAndEnqueue()` | 转换并尝试入队，记录转换结果。 |
| `SensorInput::ProcessNext()`、`LivoNode::ProcessNext()` | `RunProcessing()` | 两处在线调度合到应用层共用处理循环。 |
| `LivoSystem::ProcessNext()` | `LivoSystem::Update()` | 最多做一次前端更新尝试。旧 SDK 方法按原签名转发到 `Update()`，仓库内调用改用新名。 |
| `LivoSystem::ProcessMeasurement()` | 合入 `Update()` | 同步、估计、关键帧入队可连续阅读。 |
| `PumpArchive()` | `PollBackend()` | 检查并接收当前可交付的后端提交或错误。 |
| `DeliverArchiveCommit()` | `ApplyBackendCommit()` | 更新系统状态、通知消费者、确认交付。 |
| `ReportInputs()` | `LogSensorStats()` | 记录接入与核心缓冲统计，沿用现有 GLOG 字段供回归工具读取。 |
| `GaussianMapping::FinishPublication()` | `StopPreview()` | 停止在线预览及自由相机接入。高斯建图由 `Finish()` 收尾。 |

`AddLidar()`、`AddImu()`、`AddImage()`、`TrySynchronize()`、`ProcessAvailable()`、`SealInput()` 和 `Finish()` 沿用现有名称。SDK 仍由调用方串行推进，可逐步调用 `Update()`，也可用 `ProcessAvailable()` 处理当前可用测量并等待相应关键帧写入。保留 `LivoSystem` 原构造函数与 `ProcessNext()` 的原签名和外部符号。公开头文件、SDK 说明和安装消费测试随新接口更新。 [SDK 当前约定](../../core-build.md#数值与接口约定)

迁移入口针对独立 C++ 核心 SDK。使用 ROS 接入类的下游调用方按新版在线入口迁移，并与核心 SDK 调用方一起遵循现有的重编译约定。 [安装与调用说明](../../core-build.md)

## 启动、异常和退出

共用入口组装 ROS 节点、`LivoSystem`、发布器和可选地图输出，启动执行器及处理线程。`LivoNode` 保留各 ROS 版本的订阅、消息转换和发布。`ros.executor_threads` 继续配置 ROS 回调线程数，处理线程在执行器之外独立创建。`RunProcessing()`、工作就绪通知和生命周期编排为共用应用代码。订阅与发布器准备妥当后，处理线程先检查一次已配置的输出，再进入循环。

正常退出按以下顺序进行。

1. 标记在线处理停止并唤醒处理线程。处理线程完成正在执行的一轮后退出。Noetic 在应用线程停止 `AsyncSpinner`，Humble 取消执行器并等待 `spin()` 返回。正常退出期间 ROS 上下文仍可用。
2. 等 ROS 回调和处理线程都结束后，应用线程接手 `LivoSystem`，检查并交付已记录的错误。
3. 停止在线高斯预览，关闭接入队列，按既有规则转交已接纳数据并处理可同步的尾部。尾处理沿用现有统计，前端 ROS 发布在这一步停用。
4. 调用 `LivoSystem::Finish()`，封存最后一个子地图、排空后端并交付最后的位姿更新。随后完成启用的高斯建图、轨迹和几何地图输出，最后关闭 ROS。

保留 Noetic 等待 ROS master 时的可中断启动。信号处理器沿用原子停止标志，正常线程读取标志并通知等待者。Noetic 在应用线程按墙钟复查停止状态，Humble 沿用执行器的墙钟停止定时器。这两处检查只负责生命周期，暂停 `/clock` 或中间件从外部关闭时也能唤醒处理线程并退出。停止触发与当前轮次、后端和输出收尾的实际耗时分别评估，受控进程退出测试继续使用既有的时限。 [现有退出路径](../../../src/app/livo_main.cc#L100) · [退出测试](../../../tests/ros_common/shutdown_process.py#L111)

运行期间的终止错误进入现有失败收尾。输入队列与位姿图各自保存首次错误，`LivoSystem::RecordFailure()` 仍按现有规则确定系统错误。Humble 在故障路径关闭该节点所属的 ROS 上下文。应用线程等待回调和处理线程退出，记录系统错误和输入诊断，按故障路径析构输出与后端，保留持久化的提交前缀并返回非零退出码。正常收尾显式执行预览结束通知、尾部处理和会话封口。失败时沿用预览发布器的析构收尾，终态消息是否送达由 ROS 上下文决定。进入 `Finish()` 后才发生的故障沿用现有的提交恢复和异常传播。 [运行期失败路径](../../../src/app/livo_main.cc#L124) · [系统 `Finish()` 故障路径](../../../src/core/livo_system.cc#L517) · [Humble 上下文测试](../../../tests/ros2/node_test.cc#L76)

## 实施顺序与验收

1. 按命名表收敛接口，核验旧 SDK 入口仍可调用。接入队列的边界与后端的提交逻辑保持可独立测试。
2. 将两端在线调度接到共用处理循环，移除 Noetic 的前端轮询和 Humble 的 1 ms 前端处理定时器。用可控数据验证等待前后入队、超过一批的输入、最后一次队首接纳、失效数据后继续处理，以及没有新帧时的后端提交和确认。
3. 在 Noetic 和 Humble 验证绑定后的真实节点、停止和失败路径。节点测试通过共用处理逻辑推进，真实消息测试运行实际线程入口。覆盖空闲 `Ctrl+C`、暂停 `/clock`、接入超限或处理异常、后端尚有提交的退出，以及高斯预览和历史输出的回调仍能推进。关闭可选输出与传播时，空闲节点的前端调度在条件变量上等待。
4. 用现有 `Retail_Street.bag` 和 `CBD_Building_01.bag` 做 Noetic 改动前后的完整回放对照。同一测量序列的受控测试逐项比较估计数值和事件顺序。bag 对照核对传感器接纳和队列峰值、局部轨迹、原始关键帧、回环结果、位姿版本和封口状态，记录空闲负载与运行期处理时延。若异步调度改变回环查询的派发，记录实际派发和合并的查询，用确定性的提案验收测试解释全局结果差异。记录档案只保留复查结果所需的内容。 [既有回放验收方法](2026-11-24-slam-engineering-optimization-design.md#验收顺序)
