# ROS1 与 ROS2 共用 SLAM 处理流程实施计划

> 实施时使用 `superpowers:subagent-driven-development` 或 `superpowers:executing-plans`，逐项执行并勾选验证结果。

**目标** 由传感器入队和后端提交推进在线 SLAM，统一 Noetic 和 Humble 的处理循环，并收敛相关命名。

**架构** ROS 执行器接收消息，`SensorQueue` 交接输入，一个共用处理线程串行调用 `LivoSystem::Update()`。`PoseGraph` 用现有线程池异步处理关键帧，提交后通知处理线程。应用入口管理启动和收尾。

**技术栈** C++17、Google C++ 编码规范、GLOG、CMake、GoogleTest、ROS1 Noetic、ROS2 Humble。

**设计** [共用 SLAM 处理流程](../specs/2026-12-01-slam-processing-design.md)

## 全局约束

- `LivoSystem` 的访问由同一所有者串行执行。`PoseGraph` 通知发生在提交或错误可见且图锁释放之后，正式状态和回调由系统所有者交付。
- 每轮常规转交上限为 `32` 条，随后至多尝试一次前端更新。按成功入队顺序转交，沿用现有接纳及缓冲策略、GLOG 日志字段和 ROS 参数。
- IMU 传播间隔为 `4 ms`。Noetic 使用 ROS 时钟，Humble 使用稳态时钟。启用轨迹、几何地图或 3DGS 输出时，`1 ms` 墙钟节拍只检查输出。
- 核心 SDK 保留旧构造函数和 `ProcessNext()` 的外部符号。ROS 接入类的调用方按新入口迁移，升级按现有约定重编译下游。
- 任务按顺序落地，每项先完成本项验证再提交。重点测试新增的并发或接口契约，其余复用现有测试。保持函数之间的空行、路径式头文件保护宏和现有依赖。

## 重点复查

| 场景 | 验证所在任务 |
| --- | --- |
| 通知恰好发生在等待前或前端计算期间，队列超过一批 | 任务 3、4 |
| 前端等待但仍有队首转交、过期图像或无效点云消耗了数据 | 任务 3 |
| 没有新传感器数据时，位姿图仍需交付和确认最后一项提交或失败 | 任务 2、4 |
| 只到期了输出，或 `/clock` 暂停，前端与传播各按自己的触发条件运行 | 任务 4、5 |
| 外部关闭、终止错误或信号遇到正在执行的回调和后端任务 | 任务 5 |

## 文件边界

| 文件 | 职责 |
| --- | --- |
| `include/livo_atlas/core/livo_system.h`、`src/core/livo_system.cc` | 单步更新 API、兼容入口和正式提交的应用。 |
| `src/pose_graph/pose_graph.h`、`src/pose_graph/pose_graph.cc`、`src/pose_graph/loop_backend.cc` | 发布就绪通知，维护现有提交确认和内部调用。 |
| `include/livo_atlas/ros_common/sensor_queue.h`、`src/ros_common/sensor_queue.cc` | 从 `sensor_input` 更名，保留 FIFO、容量和诊断。 |
| `src/ros_common/input_diagnostics.h`、新增 `src/ros_common/processing.h` 和 `processing.cc` | 转换及入队、批量转交、唤醒等待和共用处理循环。 |
| `include/livo_atlas/ros{1,2}/livo_node.h`、`src/ros{1,2}/livo_node.cc` | 订阅、消息转换和发布。 |
| `src/app/livo_main.cc`、新增 `src/app/livo_app.h` 和 `livo_app.cc`、`src/app/gaussian_mapping.{h,cc}` | 薄入口、两端执行器及关闭顺序、3DGS 预览收尾。 |
| `cmake/{ros1,ros2,node,tests}.cmake` | 两端编译同一份处理代码，注册独立测试与真实节点测试。 |

## 构建和回归环境

从包根目录执行。`CORE_BUILD` 指向独立 CMake 构建目录，`NOETIC_WS` 与 `HUMBLE_WS` 指向包含当前包的 catkin 和 colcon 工作区。用独立终端分别 source 对应 ROS 环境。Humble 同时 source 已构建的 `livox_ros_driver2` underlay。自定义依赖通过 Bash 数组 `dep_args` 传递，系统依赖可用时设为 `dep_args=()`。 [构建依赖和安装说明](../../core-build.md) · [回归工具](../../regression-tools.md)

```bash
# 在包根目录，先配置 mode 0。依赖位于非标准前缀时设置 dep_args。
cmake -S . -B "$CORE_BUILD" -DLIVO_ATLAS_ROS_VERSION=0 \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON "${dep_args[@]}"

# Noetic 终端，执行后可从 devel/setup.bash 加载节点和消息。
source /opt/ros/noetic/setup.bash
(cd "$NOETIC_WS" && catkin_make -j1 -DLIVO_ATLAS_ROS_VERSION=1 \
  -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON "${dep_args[@]}")

# Humble 终端，HUMBLE_UNDERLAY 指向 Livox 工作区安装目录。
source /opt/ros/humble/setup.bash
source "$HUMBLE_UNDERLAY/setup.bash"
(cd "$HUMBLE_WS" && CMAKE_BUILD_PARALLEL_LEVEL=1 colcon build \
  --packages-select livo_atlas --parallel-workers 1 --cmake-args \
  -DLIVO_ATLAS_ROS_VERSION=2 -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON "${dep_args[@]}")
```

本机 Noetic 的非标准依赖可用工作空间下 `validation/cartographer-thread-pool-20261122/glog-install/lib/cmake/glog`、`validation/P6-02b-20261111/gtsam-install-noetic/lib/cmake/GTSAM`，以及 `/home/yanni/3rd-party/Sophus/build`。分别作为 `glog_DIR`、`GTSAM_DIR`、`Sophus_DIR`。换机时使用该机的实际路径。

### 任务 1：核心更新入口与 SDK 迁移

**文件** `include/livo_atlas/core/livo_system.h`、`src/core/livo_system.cc`、`src/pose_graph/loop_backend.cc`、`tests/core/livo_system_test.cc`、`tests/installed_consumer/system_scenario.h`、`docs/core-build.md`、`docs/online-loop-backend.md`、`docs/online-submap-dataset.md`、`docs/pose-graph.md`。

**接口** `SyncStatus LivoSystem::Update(const ResultCallback& callback)`。`ProcessNext(const ResultCallback&)` 按原签名在 `.cc` 中转发，`ProcessAvailable(const ResultCallback&)` 处理当前可用数据并等待相应关键帧写入。

- [ ] 在 `livo_system_test.cc` 添加 `UpdateMatchesLegacyProcessNext`。用两个 LiDAR-only 系统输入同一 `test::Scan(100)`，验证 `EXPECT_EQ(new_status, old_status)`、`EXPECT_EQ(new_status, SyncStatus::kReady)`、同一回调时间戳和状态向量相等。继续调用验证两端均返回 `kWaiting`。安装消费测试在首帧前调用 `Update({})` 和旧 `ProcessNext({})`，均应返回 `kWaiting`，随后使用已有 `ProcessAvailable()` 验证完整数值流程。
- [ ] 构建 `cmake --build "$CORE_BUILD" --target livo_system_test --parallel 1`，确认测试先因缺少 `Update()` 编译失败。
- [ ] 合并私有 `ProcessMeasurement()` 到 `Update()`，保留 `PollBackend()` 在同步和前端运行前。`PumpArchive()` 改为 `PollBackend()`，`DeliverArchiveCommit()` 改为 `ApplyBackendCommit()`。改用新方法的调用方用 `rg -n 'ProcessNext|PumpArchive|DeliverArchiveCommit' src include tests` 复核，区分尚待任务 3–5 迁移的 ROS 包装调用与核心 SDK 兼容测试。同步更新 SDK 示例。
- [ ] 构建 `livo_system_test input_seal_test online_submap_commit_test pose_graph_system_test loop_backend_test`。在 `CORE_BUILD` 执行 `OMP_THREAD_LIMIT=1 ctest --output-on-failure -R '^(livo_system_test|input_seal_test|online_submap_commit_test|pose_graph_system_test|loop_backend_test)$'`，确认 5 个测试程序通过。提交 `refactor: name the SLAM update entry point`。

### 任务 2：位姿图就绪通知

**文件** `include/livo_atlas/core/livo_system.h`、`src/core/livo_system.cc`、`src/pose_graph/pose_graph.{h,cc}`、`tests/core/loop_backend_test.cc`。

**接口** `using BackendReadyCallback = std::function<void()>`，增加 `LivoSystem(SystemOptions options, BackendReadyCallback on_backend_ready)`。回调通过内部 `PoseGraph` 构造参数保存。旧构造函数委托构造。

- [ ] 给 `loop_backend_test.cc` 添加 `BackendNotifiesUntilEachCommitIsAcknowledged` 和 `BackendFailureNotifiesWithoutSensorInput`。用 `LoopBackendTestPeer::Enqueue` 连续提交两个现有稠密关键帧，每次在条件变量上等待通知后断言 `EXPECT_EQ(system.Update({}), SyncStatus::kWaiting)`，并检查读视图计数依次是 `1u`、`2u`。错误用例在构造后用普通文件占用 `keyframes/frames/.pending-0`，要求通知后 `Update({})` 抛写入错误，读视图计数仍为 `0u`。用有上限的等待同步测试。
- [ ] 先构建 `loop_backend_test`，确认缺少构造重载的失败可复现。实现 `PoseGraph::Publish()` 和首次终止 `Cancel()` 的锁外通知，保留其内部 `condition_.notify_all()`、确认门控和失败优先级。通知按无异常约定运行，SDK 可传空回调。
- [ ] 构建 `loop_backend_test`、`online_submap_commit_test`、`pose_graph_system_test`，在 `CORE_BUILD` 用 `ctest --output-on-failure -R '^(loop_backend_test|online_submap_commit_test|pose_graph_system_test)$'` 确认通过。提交 `refactor: notify the SLAM owner of backend progress`。

### 任务 3：`SensorQueue` 与共用单轮处理

**文件** 更名 `include/livo_atlas/ros_common/sensor_input.h`、`src/ros_common/sensor_input.cc`、`tests/common/sensor_input_test.cc`，创建 `src/ros_common/processing.{h,cc}`。修改 `src/ros_common/input_diagnostics.h`、两端 `livo_node.{h,cc}` 和 `cmake/{ros1,ros2,tests}.cmake`。

**接口** `SensorQueue(const SensorBufferOptions&, bool stage_timing, std::function<void()> on_ready = {})`，`bool Push(Measurement)`、`const Measurement* Front() const`、`std::optional<Measurement> TryPop()`、`void Close()`。`ProcessingStep { SyncStatus status; bool more_work; }`。共用 `ProcessingStep ProcessSensors(SensorQueue&, LivoSystem&, const LivoSystem::ResultCallback&)` 和 `void DrainSensors(SensorQueue&, LivoSystem&)` 定义于私有 `processing.h`。

- [ ] 把现有队列测试迁入 `tests/common/sensor_queue_test.cc`，改用 `ProcessSensors` 与 `DrainSensors`。新增 `WaitingContinuesAfterFullBatch`，开启首帧缓冲并预放 `33` 条 IMU，断言首轮 `kWaiting` 及 `more_work == true`、第二轮 `more_work == false`。`OverflowNotifiesOnce` 用容量 `1`，检查首次成功与首次溢出各通知一次，后续关闭拒绝保留通知计数与原始 `std::overflow_error`。
- [ ] 新增 `WaitingContinuesAfterTransferringBlockedHead`。LIO 模式启用传播，IMU 容量为 `3`。以 `100 s` 雷达和 `100.0625/100.125 s` IMU 初始化，再以 `101 s` 雷达和 `100.75/101.0625/101.125 s` IMU 前进一步，传播缓冲保留到下一次接纳。给系统加入 `101.25 s` 的雷达，只向交接队列放 `101.375 s` 的 IMU。断言这轮 `kWaiting` 后取走了最后一个队首，队列已空且 `more_work == true`，下轮 `kReady`。沿用 `tests/frontend/synchronizer_test.cc` 的过期图像和无效点云覆盖，确认共用处理对 `status != kWaiting` 一律续跑。
- [ ] 构建 `sensor_queue_test`，确认新增队列或函数尚未提供导致失败。实现队列基本操作，把类型分派、接纳规则、`32` 条限制和尾部处理移到 `processing.cc`。`more_work` 由同步是否有进展、是否还有待转交输入及同步后是否转交了队首共同决定。取得队首的视图只供唯一消费者使用，取出前保持有效。转换函数改为 `ConvertAndEnqueue()`。输入队列解锁后通知首次错误或成功入队。
- [ ] 由所有者调用 `RecordSystemAdmission(Sensor, bool accepted)` 和 `SampleCombinedPeaks(const SensorBufferCounts&)`。`LogSensorStats(const SensorBufferCounts&, const StartupBufferStats&) const` 沿用 `livo_atlas sensor_input` 日志字段。两端现有轮询暂时调用共用单轮函数，`DrainSensors()` 在关闭队列后依现有顺序处理可同步尾部及错误。
- [ ] 构建 `sensor_queue_test livo_system_test synchronizer_test`，在 `CORE_BUILD` 执行 `ctest --output-on-failure -R '^(sensor_queue_test|livo_system_test|synchronizer_test)$'`，两端各构建 `fastlivo_mapping`。共用源加入现有 ROS 节点库及非 ROS 的队列测试目标。确认队列、数值和入口验证通过，提交 `refactor: separate the sensor queue from processing`。

### 任务 4：共用等待循环和到期工作

**文件** `src/ros_common/processing.{h,cc}`、新增 `tests/common/processing_test.cc`、`cmake/tests.cmake`。

**接口** 在私有头中定义 `enum class ProcessingEvent { kSensor, kBackend, kImu }`，`ProcessingEvents` 提供 `void Notify(ProcessingEvent)` 和 `void Stop()`。`ProcessingCallbacks` 包含 `LivoSystem::ResultCallback result`、`std::function<void(const PropagationResult&)> publish_imu`、`std::function<void()> poll_outputs`。共用入口 `void RunProcessing(SensorQueue&, LivoSystem&, ProcessingEvents&, const ProcessingCallbacks&, bool steady_imu_timer)`，Noetic 的传播到期由 `kImu` 驱动，Humble 通过 `steady_imu_timer` 使用稳态时限。

- [ ] 添加 `KeepsWorkPostedBeforeWaitAndDuringUpdate`、`ProcessesAllQueuedBatchesWithoutAnotherNotification`、`DeliversBackendCommitAfterTheLastScan` 和 `OutputDeadlineLeavesReadySensorsUntouched`。用条件变量和回调门控测试等待前与更新中两次通知、仅一次唤醒处理 `40` 条已接纳帧、最后一帧的归档前沿推进，以及仅输出到期时 `EXPECT_EQ(frontend_updates, 0u)`。增加 `StopReleasesIdleOwner`，唤醒后限时等待线程完成。
- [ ] 构建 `processing_test`，确认 `RunProcessing` 未实现时测试失败。实现等待互斥锁、条件变量及待处理标志。等待时同时检查停止、累计就绪和 `more_work`，在锁内取走待处理标志。后台通知与输入唤醒均可推进 `Update()`。每轮在锁外执行估计及到期工作，并优先检查停止。启用了输出时先检查一次并安排 `1 ms` 稳态期限。Humble 的传播按 `now + 4 ms` 设置下一期限，Noetic 收到 `kImu` 只执行一次传播。仅到期事件缺少传感器和后端工作时直接处理相应输出。
- [ ] 构建 `processing_test sensor_queue_test loop_backend_test`，在 `CORE_BUILD` 执行 `OMP_THREAD_LIMIT=1 ctest --output-on-failure -R '^(processing_test|sensor_queue_test|loop_backend_test)$'`。确认无补充输入也可处理至等待，停止通知结束空闲线程。提交 `feat: drive shared SLAM processing from ready work`。

### 任务 5：接入双 ROS 节点与退出路径

**文件** `src/app/livo_main.cc`、新增 `src/app/livo_app.{h,cc}`、`src/app/gaussian_mapping.{h,cc}`、两端 `livo_node.{h,cc}`、`cmake/{node,tests}.cmake`。迁移 `tests/ros1/{node_test,global_output_clock_test}.cc`、`tests/ros2/{node_test,node_options_test,global_output_clock_test,image_history_test}.cc`，复用 `tests/ros_common/{shutdown_process,shutdown_startup}.py`。

**接口** `int livo_atlas::app::RunLivo(int argc, char** argv)` 装配运行，`main()` 初始化 GLOG 并返回该函数的结果。两端 `LivoNode` 构造参数为本版本 ROS 节点引用、`const NodeOptions&` 和 `ros_detail::SensorQueue&`。`void PublishResult(const FrontendResult&, const ColoredCloud::ConstPtr&, double elapsed, const std::optional<MapCorrection>&)` 和 `void PublishImu(const PropagationResult&)` 供处理线程调用。`void Fail(std::exception_ptr error)` 将处理线程的终止错误交给队列和 ROS 停止路径，Humble 在此关闭节点所属上下文。

- [ ] 迁移手动节点用例到 `ProcessSensors()`，真实 DDS 和 ROS1 订阅用例启动 `RunProcessing()`。迁移 `BackgroundOutputFailureShutsDownItsContext`，让处理线程的异常通过同一 `Fail()` 路径，断言 `EXPECT_FALSE(context->is_valid())`、`EXPECT_TRUE(rclcpp::ok())`、`EXPECT_THROW(system.Finish(), std::runtime_error)`。测试中的 `Finish()` 由故障后重新取得所有权的调用方执行。
- [ ] 节点测试用门控释放停止前已开始转换的回调，断言其已入队输入在关闭队列后进入尾部统计。在 `shutdown_process.py` 增加 `--idle`，关闭传播和可选输出、暂停 `/clock`，等待节点初始化后发送 `SIGINT`，断言退出码 `0` 且受控场景用时 `< 5 s`。注册 `shutdown_process_idle`，测试条件为 Linux 上存在节点目标。先构建测试，确认新节点接口尚未接通时失败。
- [ ] 接通节点引用、发布回调和 Noetic 的 `ros::Timer`。ROS1 用 `AsyncSpinner`，ROS2 用 `MultiThreadedExecutor`。处理线程独立创建。删除节点的单步包装和 Humble 的前端处理定时器，用 `RunProcessing()` 推进。发布局部估计前保持现有按更新类型读取 `GetMapCorrection()` 的规则。
- [ ] 从 `livo_main.cc` 迁出 `RunLivo()` 的装配和日志。等待状态先于队列、系统及发布器构造，晚于它们销毁。线程启动后的异常路径也按关闭顺序回收。保留 Noetic 创建首个 `NodeHandle` 时的可中断性。两端墙钟停止检查只负责退出。Humble 执行器绑定节点所属 `rclcpp::Context`，保留 `5 ms` 墙钟停止检查，启动前已停止时跳过 `spin()`，启动间隙的停止状态由 `spin()` 后的首轮检查读取。外部关闭或执行器异常返回时，唤醒并回收等待中的处理线程。
- [ ] 正常停止标记处理退出并唤醒，停止并加入 ROS 回调及处理线程，然后检查记录的错误。`GaussianMapping::StopPreview()` 后用 `DrainSensors()` 处理已接纳数据的可同步尾部，关闭普通前端发布。调用系统 `Finish()` 后等待已启用的输出，最后关闭 ROS。处理线程异常由应用捕获并交付退出路径，尾部或 `Finish()` 同时交付这段时间的后端错误。运行期故障按既有失败路径记录并返回非零，Humble 关闭所属上下文，故障后可复查已持久化的归档前缀。`ShutdownSignal` 的作用域覆盖最终 ROS 关闭。
- [ ] 两端重建后执行下列用例。确认节点、关闭及计时用例均通过，再提交 `refactor: run the same SLAM processing loop on both ROS versions`。更新 `docs/core-build.md`、`docs/engineering-roadmap.md` 中此时已生效的入口说明。

```bash
# 已 source Noetic。先显式构建 rostest 所用的三个可执行文件。
(cd "$NOETIC_WS" && catkin_make -j1 lidar_callback_test \
  global_output_clock_test keyframe_trajectory_shutdown_test)
source "$NOETIC_WS/devel/setup.bash"
rostest livo_atlas lidar_callbacks.test
rostest livo_atlas global_output_clock.test
rostest livo_atlas keyframe_trajectory_shutdown.test
(cd "$NOETIC_WS/build" && OMP_THREAD_LIMIT=1 ctest --output-on-failure \
  -R 'shutdown_process_|^shutdown_startup$')
catkin_test_results "$NOETIC_WS/build/test_results"

# 已 source Humble 及 Livox underlay。
source "$HUMBLE_WS/install/setup.bash"
(cd "$HUMBLE_WS/build/livo_atlas" && ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=74 \
  OMP_THREAD_LIMIT=1 ctest --output-on-failure \
  -R '^(ros2_node_test|ros2_session_test|ros2_measurement_conversions_test|gaussian_render_publisher_test)$|shutdown_process_')
```

### 任务 6：SDK 安装与两份 bag 配对验证

**文件** 使用 `tools/run_regression.py`、`tools/run_baseline.py`、`tools/compare_trajectories.py` 与 `livo_atlas_check_loops`。在工作区验证目录存放本轮报告，并在 `docs/engineering-roadmap.md` 链接最终验证记录。

- [ ] 固定基线 `7c4dff3`，记录候选提交。用现有独立源码快照方式为两侧构建 Noetic；两侧固定 Release、标定、CPU 亲和性、OpenMP、回放速率和参数。每侧先做 `10 s` 冒烟，再跑完整序列。放两份 bag 的目录由 `BAG_DIR` 指定。`Retail_Street.bag` 用 `136 s`，`CBD_Building_01.bag` 用 `119 s`。核对摘要中的实际末帧覆盖。
- [ ] 从包根运行 `python3 tools/run_regression.py --sdk-build "$CORE_BUILD" --jobs 1 --output "$RESULT_ROOT/sdk"`。确认 CTest、安装后的独立消费者、`Update()` 与旧 `ProcessNext()` 调用均通过。两端各运行 `run_regression.py --ros-build <对应构建目录> --jobs 1 --output <新目录>`，加计任务 5 的 Noetic `rostest` 结果。
- [ ] 对基线与候选的两份 bag 分别运行下方命令。`SNAPSHOT` 为对应独立工作区，`LOOP_CHECKER` 为该快照构建的 `livo_atlas_check_loops`，`CASE` 指向尚不存在的输出目录。在线 3DGS 的运行与停机使用实际节点和受控 worker 验证。若执行 GPU 回放，另记数据集、配置和覆盖范围。
- [ ] 在 `replay/summary.json` 核对输入接纳与队列峰值、LIO/VIO 次数，用轨迹工具核对局部轨迹，用 `replay-files.json` 中 `keyframes/dataset.yml` 和 `keyframes/frames/` 条目核对原始关键帧。轨迹工具要求相同传感器时戳序列。若序列不同，记录首个差异和相应输入诊断，并用同序列受控测试核对前端状态。回环检查报告应为 `consistent`，正常会话为 `complete: 1`。若调度改变异步查询选取，保存 `loop_closure` 的合并、派发和接纳记录，与 `loop_admission_test` 和 `loop_commit_test` 对照。
- [ ] 关闭传播和可选输出后，在固定墙钟窗口采集空闲节点 CPU。用 `replay-timing.json` 记录入队等待和前端更新 P95。成功后的回放用 compact 策略保留可复查摘要、日志、轨迹与 SHA256 清单。提交 `docs: record shared SLAM processing verification`。

```bash
# Noetic 终端，在包根目录为每侧设置新 SNAPSHOT 和对应 REV。
mkdir -p "$SNAPSHOT/src/livo-atlas"
git archive "$REV" | tar -x -C "$SNAPSHOT/src/livo-atlas"
ln -s /opt/ros/noetic/share/catkin/cmake/toplevel.cmake "$SNAPSHOT/src/CMakeLists.txt"
cmake -S "$SNAPSHOT/src" -B "$SNAPSHOT/build" \
  -DCATKIN_DEVEL_PREFIX="$SNAPSHOT/devel" -DLIVO_ATLAS_ROS_VERSION=1 \
  -DCMAKE_BUILD_TYPE=Release "${dep_args[@]}"
cmake --build "$SNAPSHOT/build" --parallel 1 --target fastlivo_mapping livo_atlas_check_loops
LOOP_CHECKER="$SNAPSHOT/build/livo-atlas/livo_atlas_check_loops"
if [ ! -x "$LOOP_CHECKER" ]; then
  LOOP_CHECKER="$SNAPSHOT/devel/lib/livo_atlas/livo_atlas_check_loops"
fi
test -x "$LOOP_CHECKER"

# 为每次回放设置新 CASE、BAG_NAME、DURATION、REPLAY_PORT 和 REPLAY_CPU。
OMP_THREAD_LIMIT=1 python3 tools/run_regression.py --replay ros1 \
  --loop-checker "$LOOP_CHECKER" --retain compact --output "$CASE" \
  --replay-args --workspace "$SNAPSHOT" --bag "$BAG_DIR/$BAG_NAME" \
  --duration "$DURATION" --rate 1 --port "$REPLAY_PORT" \
  --cpu-affinity "$REPLAY_CPU" --loop-closure --semantic-output --stage-timing

python3 tools/compare_trajectories.py \
  --reference "$BEFORE/replay/trajectory.tum" \
  --candidate "$AFTER/replay/trajectory.tum" --output "$PAIR_JSON"
```
