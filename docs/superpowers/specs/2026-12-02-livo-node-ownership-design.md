# LivoNode 所有权与启停设计

## 背景与目标

当前 `main()` 已共用，`RunLivo()` 仍分别创建系统、分发器、处理事件、ROS 接入对象和各类输出，并负责连接回调、启动执行器、排空队列和退出。两端已安装的 `LivoNode` 接入类借用分发器，负责各自的订阅、发布和故障通知。[当前应用入口](../../../src/app/livo_app.cc)

让在线应用的入口通过一个 `LivoNode` 管理运行。节点拥有分发器、系统以及可选的轨迹、几何和高斯建图组件。入口负责 GLOG、ROS 初始化、参数读取、信号和退出码。算法继续通过独立 C++ SDK 运行。

## 入口边界

| 所有权安排 | 对入口和调用方的影响 |
| --- | --- |
| 两端接入类各自持有分发器 | 订阅与队列直接相邻。共享入口仍协调处理线程、系统和输出。 |
| 共用在线节点持有分发器及在线组件 | 一套启停流程覆盖两端，现有平台接入类的安装接口继续可用。 |

采用第二种。在私有应用源码 `src/app/livo_node.h` 和 `src/app/livo_node.cc` 定义唯一完整的在线节点 `livo_atlas::app::LivoNode`。组合现有 `livo_atlas::ros1::LivoNode` 或 `livo_atlas::ros2::LivoNode` 作为 `ros_adapter_`，保留这两个类的公开头、构造方式和语义。两端各自处理 ROS 消息、QoS 或连接诊断、话题和 TF。共享节点实现一份启动、事件和收尾逻辑，编译当前 ROS 版本的执行器和定时器分支。独立 SDK 继续直接构造 `LivoSystem`。

```text
main → RunLivo → app::LivoNode
                    ├─ ROS 接入对象 ⇄ 订阅、发布、TF
                    ├─ SensorDispatcher
                    ├─ LivoSystem → 串行前端、异步 PoseGraph
                    ├─ 轨迹及几何输出
                    └─ GaussianMapping → 建图 worker、ROS 预览和自由视角
```

应用节点对入口提供构造、`Spin(const ShutdownSignal&)` 和 `Finish()`。每个实例对应一次在线运行。入口使用本版本的 `ReadNodeOptions()`，把有效的原生 ROS 节点和读出的配置交给应用节点。它调用一次 `Spin()`，成功返回后调用一次 `Finish()`。`Finish()` 返回高斯收尾成功状态，其他已有异常经入口日志和退出码传播。私有成员通过现有组件直接组合。

## 运行与事件

| 发起方 | 操作 |
| --- | --- |
| ROS 多线程执行器 | 转换输入并调用 `SensorDispatcher::Add()`。入队后发就绪通知。 |
| 共用处理线程 | 唤醒后调用 `DispatchOne()`，测量回调在该线程调用 `LivoSystem::AddLidar()`、`AddImu()` 或 `AddImage()`。随后 `Update()` 推进同步和前端。 |
| 位姿图线程池 | 持久化正式提交后发后端就绪通知。处理线程收到事件后调用 `HandleBackendReady()`。 |
| 轨迹、几何和高斯消费者 | 接收已提交的 `OnlineSubmapDelta`。消费者完成同步交付后，系统确认位姿图提交。后台线程各自推进耗时工作。 |

以 `a838945` 为行为基线。本轮范围为在线对象所有权、装配和启停。保留既有入队顺序、`driver_fix` 的 LiDAR 锚点、每批 32 条上限、输入限制、后端与传感器同轮就绪时的后端优先。处理事件的复用与测试入口继续放在 `ros_common/processing.{h,cc}`。[处理流程和同步语义](2026-12-01-slam-dispatch-design.md)

Noetic 使用 `AsyncSpinner` 和 4 ms ROS 定时器。Humble 使用 `MultiThreadedExecutor` 和 4 ms 稳态时钟传播。执行器线程数继续由 `ros.executor_threads` 配置。已有 1 ms 输出检查仍限于启用的输出，5 ms 停止检查继续使用墙钟。启动、空闲和关停都由共用流程处理。[当前应用时钟与执行器](../../../src/app/livo_app.cc#L49)

## 启动、收尾与异常

1. **启动。** 保持 Noetic 先初始化 ROS 并构造原生节点，再安装 `ShutdownSignal`，以保留等待 master 时的可中断性。Humble 先安装信号处理，再用 `SignalHandlerOptions::None` 初始化 ROS。节点在构造系统和创建归档前完成高斯配置校验，完成已启用输出的回调注册后才启动回调执行器。
2. **生命周期。** 原生 ROS 节点和配置先构造。处理事件先于 `LivoSystem`，以接住异步位姿图通知。分发器晚于系统，测量回调借用系统。发布器先于使用它的输出 worker，ROS 订阅对象晚于分发器。成员逆序析构，处理事件活到系统及其位姿图完全停止。
3. **正常退出。** `Spin()` 发出停止事件，等待执行器与处理线程退出。调用线程接管系统并检查已有故障。随后 `Finish()` 停止实时预览，关闭分发器并排空已接纳、仍可同步的尾部，记录输入诊断。再由 `LivoSystem::Finish()` 封口和交付最后的后端提交，随后完成 Gaussian 收尾、轨迹与几何输出。节点销毁后由入口关闭 ROS。
4. **失败路径。** 运行期回调或执行器失败时，保留首个错误及现有 GLOG 诊断，让运行中的线程全部退出，返回非零退出码。Humble 的故障通知作用于当前节点所属上下文。正常收尾开始后的核心异常沿用系统错误传播。高斯收尾报告失败时，后续轨迹和几何输出仍执行，程序返回非零。保留已有的重复信号和 ROS 上下文提前关闭处理。

## 3DGS 的职责

`GaussianMapping` 是应用节点的可选消费组件。它保留 ROS 预览、自由视角和 `OnlineGaussianMapper` 的现有封装。高斯功能根据现有 `gaussian.enabled` 和相关配置启用。应用节点转发已提交的 `OnlineSubmapDelta`，同步回调仅更新状态、记录所需数据或交付任务。通信和重建准备由已有 worker 处理，GPU 训练在独立 Python/CUDA 进程执行。[`GaussianMapping`](../../../src/app/gaussian_mapping.cc) · [高斯建图所有者线程契约](../../../include/livo_atlas/gaussian/online_gaussian_mapper.h#L75)

收尾前关闭 ROS 预览渠道，高斯消费者仍接收系统的最后提交。`LivoSystem` 完成后仍须活到高斯收尾返回，以便读取最终位姿版本和关键帧视图。无 ROS 的 C++ 使用方可组合 `LivoSystem` 和 `OnlineGaussianMapper`。后续高斯跟踪或高斯回环约束可作为有独立算法需求时的扩展，沿用这次明确的输入和输出边界。

## 兼容性与验收

- 使用 C++17、GLOG、Google C++ 命名和排版，函数定义之间留空行。沿用现有依赖、参数、话题、消息、TF、输出路径与归档格式。保持 Noetic、Humble 的同一个 `main()`，以及独立 SDK 构建和已安装的 ROS 接入 API。`VIOManager`、`Frame`、`Feature`、`Pose6D`、`SubSparseMap`、`VOXEL_LOCATION` 沿用现有拼写。
- 复用事件等待、分发、位姿提交、时钟和停机用例。测试首帧前停止、已开始转换的输入在停止时交接、后端独立就绪、异常退出和高斯收尾超时。
- 跑完整 SDK 测试与安装后的外部消费者，运行 Noetic 和 Humble 节点及进程退出测试。用受控 worker 验证真实节点的高斯启停，用有关键帧的 SDK 高斯测试核对最后的后端位姿版本。
- 在 Noetic 上做两份完整 bag 的基线与候选对照。核对末帧覆盖、输入诊断、局部轨迹、原始关键帧和子地图归档，记录队列驻留和前端延迟。异步回环事件有分歧时结合归档一致性、实际约束和提交顺序核对。

[实施计划](../plans/2026-12-02-livo-node-ownership.md)
