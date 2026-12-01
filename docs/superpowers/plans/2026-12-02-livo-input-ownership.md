# LivoNode 与 LivoSystem 输入边界实施计划

> 逐项执行与验证。并行修改独立文件，集成后核对共用接口和平台行为。

**目标** 合并 ROS 节点装配，将传感器队列与派发归入 `LivoSystem`。

**设计** [输入边界](../specs/2026-12-02-livo-input-ownership-design.md)

## 接口与约束

- 基线 `f838348`。只修改 `livo-atlas`。使用 C++17、GLOG、Google C++ 命名和路径式头文件保护宏，函数定义之间留空行。六个约定算法类型保持原名。
- 核心新增 `LivoSystem(SystemOptions, BackendReadyCallback, SensorDispatcher::ReadyCallback)`、`bool Enqueue(SensorDispatcher::Measurement)`、`void FailInput(std::exception_ptr)`、`void RethrowInputFailure() const`、`bool HasPendingInput() const`、`SensorStep ProcessSensors(const ResultCallback&)`、`void DrainSensors(const ResultCallback& = {})` 和 `SensorDispatcher::QueueStats GetSensorQueueStats() const`。`SensorStep` 的成员为 `sync_status`、`needs_sensor_step`。原有构造和同步 SDK 接口继续支持。
- ROS 共用 `InputDiagnostics` 记录传输与转换。`ConvertAndEnqueue()` 接收 `LivoSystem&` 和 `InputDiagnostics&`，成功后调用 `Enqueue()`。共享 `RunProcessing()` 只依赖系统、事件、回调及 IMU 时钟选择。

## 任务 1　合并 ROS 绑定

- [x] 在 `src/app/livo_node.h` 持有实际订阅句柄、`LivoPublisher` 和接入诊断。两端 `src/ros1/livo_node.cc`、`src/ros2/livo_node.cc` 实现同一个节点的 `SubscribeSensors()`、`PublishResult()`、`PublishImu()`、`Fail()`。订阅在可选输出初始化后启动配置，成员析构时优先释放订阅。
- [x] 现有 ROS 节点库编译 `src/app/livo_node.cc`、Gaussian 接入及信号源码，应用与测试复用同一链接目标。迁移两个旧节点头的调用方，文档列明 ROS C++ 构造入口的变化。
- [x] 将双 ROS 节点测试迁到实际 `app::LivoNode`，通过一个私有测试友元复用现有单步、受控时钟和异常入口。保留 Livox 与 PointCloud2、IMU、图像、传输诊断、TF、QoS 和退出断言。

## 任务 2　核心持有队列

- [x] 将 `SensorDispatcher` 移至 `include/livo_atlas/sensor/sensor_dispatcher.h` 和 `src/sensor/sensor_dispatcher.cc`，在核心目标中编译。队列统计通过 `GetStats()` 返回三路 `QueueStats`。联合峰值采样接收 LiDAR、IMU（含传播缓冲）、图像三个数量。
- [x] 在 `LivoSystem` 接入队列和任务 1 所用接口。移入批量分发和尾部排空，关闭入口后维持同一接纳路径。生产者只触及队列状态。同步 SDK 的 `Add*()` 和 `Update()` 继续独立工作。
- [x] 保留原等待、时钟和后端优先分支。迁移通用调度测试，覆盖 FIFO、`driver_fix`、容量暂缓、首错、暂停时钟、无传感器时的后端交付及相同测量的同步与异步结果。验证 `SealInput()` 的排空与关闭。

## 任务 3　验收

- [x] 独立 SDK 运行 `tools/run_regression.py --sdk-build <构建目录> --jobs 1 --output <新目录>`，校验外部安装消费者。Noetic/Humble 在各自环境运行同一工具的 `--ros-build`，核对实际执行的节点、退出和高斯 smoke。Noetic 额外运行三个原生 `rostest`。
- [x] 复用已知基线和 [Noetic 配对回放命令](2026-12-02-livo-node-ownership.md#任务-3noetic-配对回放与记录)。两份 bag 各跑定长冒烟，条件允许时跑整包。对照轨迹时间、原始关键帧、统计、子地图及退出状态。
- [x] 更新 ROS 接入与核心调用文档，记录实际测试范围和复现路径。运行 `git diff --check` 并提交实现及验证。

[实际验证记录](../../livo-input-ownership-validation.md)
