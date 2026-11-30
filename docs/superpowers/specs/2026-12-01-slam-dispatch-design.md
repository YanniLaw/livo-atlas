# SLAM 传感器分发与后端提交回调

## 目标

把在线 SLAM 的两个入口明确下来。`SensorDispatcher` 通过带测量数据的回调把输入交给
`LivoSystem`。`PoseGraph` 提交结果后独立唤醒同一个处理线程，由它接收和应用提交。
ROS1 Noetic 和 ROS2 Humble 共用入口和在线处理循环。前端实时性以保持现有接纳和同步语义，
并验证整包下的队列等待和结果延迟为目标。比较基线为 `75e3267`。
[现有处理循环](../../../src/ros_common/processing.cc) · [基线验证](../../slam-processing-validation.md)

## 方案选择

取 Cartographer 的数据交付方式，由分发器调用注册的回调并传入测量。livo-atlas 的回调在
独立处理线程上执行，ROS 执行器只转换和提交数据。Cartographer 的 `OrderedMultiQueue`
同时负责跨传感器时间排序，会等待缺少队首的输入流。在线第一版按成功入队顺序交付，由
FAST-LIVO2 同步器根据当前估计模式和数据覆盖区间决定何时更新。
[Cartographer 回调注册](https://github.com/cartographer-project/cartographer/blob/877157a0d91788a7700221d87232d412cb3c1ef4/cartographer/mapping/internal/collated_trajectory_builder.cc#L51-L80) · [Cartographer 队列派发](https://github.com/cartographer-project/cartographer/blob/877157a0d91788a7700221d87232d412cb3c1ef4/cartographer/sensor/internal/ordered_multi_queue.cc#L84-L119)

严格时间排序适合作为离线对照。在线是否增加有限重排窗口，取决于实际乱序、可用延迟预算
和统一时间基准。现有 `driver_fix` 依赖最近接纳的 LiDAR 时间来修正 IMU，原始时间戳排序
可能改变这个锚点。本轮验收记录实际到达情况，作为后续决策依据。
[LiDAR 锚定与 IMU 时间修正](../../../src/core/livo_system.cc#L289) · [同步规则](../../../src/sensor/synchronizer.cc)

## 线程与数据流

```text
ROS1 / ROS2 订阅回调
  → 转换测量 → SensorDispatcher::Add() → 唤醒处理线程

处理线程
  → SensorDispatcher::DispatchOne() → 测量回调 → LivoSystem::AddLidar / AddImu / AddImage
  → LivoSystem::Update() → 同步 → Frontend::Process() → 向 PoseGraph 提交关键帧

PoseGraph 后台线程池
  → 写入正式提交 → 就绪回调 → 唤醒处理线程

处理线程
  → LivoSystem::HandleBackendReady() → 应用提交 → 交付消费者 → AcknowledgeCommit()
```

`main()` 初始化 GLOG 并调用 `RunLivo()` 装配应用。Noetic 的 `AsyncSpinner` 和 Humble 的 `MultiThreadedExecutor`
继续按 `ros.executor_threads` 执行回调。同一个处理线程串行操作 `LivoSystem`，开始关停后由
应用线程接手。`PoseGraph` 继续由 `LivoSystem` 持有。回环和优化使用已有线程池，GPU 训练
由独立进程执行。事件等待沿用就绪位和条件变量，传感器入队与后端发布各设置自己的就绪位。

## 传感器分发

将 `SensorQueue` 演进为 `SensorDispatcher`，放在双 ROS 共用接入层。其输入和回调使用
普通 C++ 类型 `LidarScan`、`Imu`、`TimedImage`，因此可脱离 ROS 在核心测试中直接验证。
分发器持有私有 FIFO、容量计数和构造时注册的测量回调。节点调用 `Add()`，分发器只在处理
线程上调用测量回调，关停排空时由已取得所有权的应用线程调用。

- **队列职责** 每类传感器沿用已有容量、日志口径和首次故障规则。成功入队或首次故障后，
  在锁外发就绪通知。分发时先检查队首，同步缓冲是否即将满由 `LivoSystem` 判断。检查和
  数据回调都在队列锁外执行，实际取队及计数在锁内完成。回调接收移动后的测量，以布尔值
  报告系统是否接纳，用于原有诊断。取出一条被拒绝的测量也算一次分发。
  唯一消费者持有队首视图时，生产者只追加，关闭或故障保留存量。重新取得队列锁后复查错误再取队。
- **单轮推进** 每轮常规派发至多 32 条，然后尝试一次 `Update()`。队首触及系统缓冲限制时，
  先让 `Update()` 尝试释放容量。若仍返回 `kWaiting`，对同一队首按原接纳规则尝试一次，
  继续保持 FIFO。只要同步有进展、刚派发了受限队首或队列还有数据，处理线程继续下一轮。
  `kInvalidCloud` 和 `kImageDropped` 都会消耗已有输入，属于有进展的状态。
- **同步职责** `LivoSystem` 负责接纳和时间修正，`SensorSynchronizer` 负责扫描时间区间、
  相机曝光和 IMU 覆盖。LIO、LIVO 继续通过同步后的测量更新，启动缓冲、时间回退以及各模式
  的输入选择沿用现有规则。[核心接纳](../../../src/core/livo_system.cc#L198) · [同步器](../../../src/sensor/synchronizer.cc)

## 后端交付与 ROS 发布

`PoseGraph` 在锁内保存 `ArchiveCommit` 或首次终止错误，释放锁后调用现有的无参数就绪回调。
回调只发通知且必须无异常返回。提交由后台线程发布，取消也可能由处理线程发起。
处理线程收到 `kBackend` 后直接调用 `LivoSystem::HandleBackendReady()`，该入口沿用当前
`PollBackend()` 的处理逻辑。结果来自 `TakeProgress()`，按现有顺序保存错误、应用已持久提交、
再交付错误。只有后端事件时，处理线程直接接收提交，传感器派发与同步留给传感器事件。
[现有提交与确认](../../../src/pose_graph/pose_graph.cc#L218) · [现有接收逻辑](../../../src/core/livo_system.cc#L649)

同轮有两类就绪时先检查已记录的输入错误，再处理本轮后端事件，然后做有界的传感器处理。
传感器就绪由其事件位或上一轮的 `more_work` 决定。
这让已就绪的全局修正在下一次估计发布前生效。`Update()` 继续在同步前检查后端，以覆盖
期间才提交的结果以及独立 SDK 的调用路径。一次 `TakeProgress()` 取走提交，后续残留就绪位
属于正常情况。SDK 的 `Update()`、`ProcessNext()`、`ProcessAvailable()` 和 `Finish()` 继续可用。

处理线程更新已提交的关键帧视图、位姿快照和 `T_map_odom`。随后交付子地图增量给已经注册的
轨迹、几何地图和 3DGS 模块。回调返回后再确认，确认的是系统已应用并交付本次提交。消费者的
后台工作由各模块推进。启用全局输出时，ROS 发布器用 `T_map_body = T_map_odom × T_odom_body`
计算下一次符合发布条件的 `/global_pose`，并按配置发送全局 TF。前端和局部里程计在局部坐标系
中工作。[应用与确认顺序](../../../src/core/livo_system.cc#L663) · [发布路径](../../../src/ros1/livo_publisher.cc#L189)

## 停机与故障

正常停止时先发停止事件，停止并等待 ROS 执行器和处理线程退出。应用线程接手后检查输入和系统
错误，随后停止 Gaussian 预览，关闭分发器并通过同一个测量回调排空已接纳输入。尾部同步沿用
先尝试现有缓冲，再派发一条队首的规则，使用仅记录诊断的结果回调。`Finish()` 完成剩余后端
提交和封口，应用等待启用的输出完成，最后关闭 ROS。保留 Noetic 传播的 ROS 时钟和 Humble
的稳态时钟，传播周期为 4 ms。1 ms 墙钟到期只处理启用的输出，5 ms 墙钟检查负责停止执行器。
终止错误沿现有失败路径记录并结束会话。
等待状态先于系统构造，分发器在系统之后构造。逆序销毁使回调目标覆盖各自的通知与派发生命周期。
[当前关停路径](../../../src/app/livo_app.cc#L225) · [系统封口](../../../src/core/livo_system.cc#L518)

## 验收

- 受控测试核对 FIFO、队首预检与拒绝、批量边界及通知时序。检查仅后端就绪时，有待派发的
  队首和核心内已可同步的扫描都留给传感器事件。测试末帧后提交、确认和终止错误。
- 构建独立 SDK、Noetic、Humble。复用双 ROS 的实际订阅、暂停 `/clock`、停止与 Gaussian
  受控 worker 用例，检查已接纳的尾部和现有发布语义。
- 同机以 1 倍速对照两份 Noetic 整包，开启位姿图和回环。核对输入计数、排队峰值、LIO/VIO
  次数、局部轨迹、原始关键帧、回环和封口。记录队列驻留、前端更新和从参与同步的图像入队到
  对应 LIO/VIO 结果的 P95/P99。另记录成功入队顺序下可见的时间回退，用于判断重排的价值。
  复现命令、指标定义和需要复跑的条件在实施计划中。[实施计划](../plans/2026-12-01-slam-dispatch.md)
