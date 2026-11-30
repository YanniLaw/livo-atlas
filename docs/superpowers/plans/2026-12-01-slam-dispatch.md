# SLAM 传感器分发与后端提交回调实施计划

> 实施时按 `superpowers:subagent-driven-development` 或 `superpowers:executing-plans` 逐项执行。每项先写用例并确认改造前会失败，再实现、验证和提交。

**目标** 实现带数据的传感器分发回调和独立的后端提交入口，验证双 ROS 实时处理与停机。

**架构** ROS 回调把转换后的数据交给有界 `SensorDispatcher`。同一个处理线程调用分发器
交付测量，接收 `PoseGraph` 的正式提交，并推进 FAST-LIVO2 同步与前端更新。

**技术栈** C++17、Google C++ 编码规范、GLOG、CMake、GoogleTest、ROS1 Noetic、ROS2 Humble。

**设计** [传感器分发与后端提交](../specs/2026-12-01-slam-dispatch-design.md)

## 全局约束

- 比较基线为 `75e3267`。两端共用 `main()`，`ros.executor_threads` 继续配置 ROS 执行器。使用现有处理线程、后端线程池和等待机制。
- 在线按成功入队顺序派发。每轮常规派发至多 32 条，然后尝试一次 `Update()`。沿用容量、接纳规则、ROS 参数、话题和 GLOG 诊断字段。
- `LivoSystem` 由单个所有者串行调用。队列锁外执行容量检查和测量回调。后端通知在锁外发出，应用提交、通知消费者、确认提交的顺序固定。
- IMU 传播周期为 4 ms，Noetic 使用 ROS 时钟，Humble 使用稳态时钟。1 ms 墙钟到期只用于已有输出检查。5 ms 墙钟检查负责停止执行器。
- SDK 保留 `Update()`、`ProcessNext()`、`ProcessAvailable()`、`Finish()` 和旧构造函数。ROS 接入类按 `SensorDispatcher` 更新并重编译下游。路径式头文件保护宏采用 `LIVO_ATLAS_ROS_COMMON_SENSOR_DISPATCHER_H_`，函数定义之间留空行。

## 文件边界与重点复查

| 范围 | 主要文件 | 回归场景 |
| --- | --- | --- |
| 核心提交与就绪分支 | `include/livo_atlas/core/livo_system.h`、`src/core/livo_system.cc`、`src/ros_common/processing.cc` | 待派发队首与核心可同步扫描同时存在时，仅后端事件只推进提交。 |
| 输入队列与回调 | `include/livo_atlas/ros_common/sensor_dispatcher.h`、`src/ros_common/sensor_dispatcher.cc`、`src/ros_common/processing.{h,cc}` | 容量预检和测量回调期间生产者可入队。队首暂缓、拒绝与并发故障均保持诊断和顺序。 |
| 双 ROS 装配 | `src/app/livo_app.cc`、两端 `livo_node.{h,cc}`、`src/ros_common/input_diagnostics.h`、`cmake/{ros1,ros2,tests}.cmake` | 最后一次开始转换的回调被加入，固定尾部走同一交付回调。暂停时钟与异常退出仍可结束。 |
| 回放证据 | 现有 `tools/run_regression.py`、`tools/compare_trajectories.py`、`tools/timing_analysis.py` | 图像入队时间与实际 LIVO 同步锚点一一关联。校验末帧覆盖、输入顺序和尾延迟。 |

## 任务 1　独立后端提交入口

**接口** `void LivoSystem::HandleBackendReady()`。沿用当前 `PollBackend()` 的实现，供
在线处理线程和现有核心调用点使用。现有构造回调 `BackendReadyCallback` 继续负责就绪通知。

- [ ] 扩展 `tests/common/processing_test.cc` 中的 `DeliversBackendCommitAfterTheLastScan`。用现有 fixture 提交一帧到后端，再向核心缓冲和输入队列各放一条可供 LiDAR 模式处理的扫描。关闭队列传感器通知，只让后端发事件。用条件变量等待首帧提交，停止并加入线程后断言归档帧数为 `1`、前端结果回调为 `0`、核心扫描和队列扫描均仍在，下一轮显式传感器处理能消费这两条。
- [ ] 在 `tests/core/loop_backend_test.cc` 中用 `HandleBackendReady()` 接收两次串行提交，断言各应用一次且确认后才能推进下一次。沿用 `.pending-0` 阻塞写入用例验证独立入口重抛首次错误。保留现有 SDK `Update()`、提交后故障和 `Finish()` 回归用例。
- [ ] 在 `tests/installed_consumer/system_scenario.h` 已有的 `Update()` 与 `ProcessNext()` 检查旁增加一次 `HandleBackendReady()` 调用，覆盖含位姿图且尚未有提交的安装消费场景。
- [ ] 构建 `processing_test` 与 `loop_backend_test`。确认旧路径会消费可用输入，新增的核心入口尚未提供。
- [ ] 把现有 `PollBackend()` 改为 `HandleBackendReady()`，迁移核心内部调用。保持 `TakeProgress()` 的错误与提交顺序、SDK 的 `Update()` 检查、等待控制回执的两次检查和 `Finish()` 的排空语义。`kBackend` 分支先检查已记录的输入错误，再直接调用该入口。随后只有 `kSensor` 或上一轮 `more_work` 才会执行 `ProcessSensors()`。同轮两类都就绪时按此顺序执行，保留已经在 `Update()` 中的就绪检查，以涵盖处理期间才产生的提交。
- [ ] 构建 `processing_test loop_backend_test loop_commit_test pose_graph_system_test`，在核心构建目录运行 `OMP_THREAD_LIMIT=1 ctest --output-on-failure -R '^(processing_test|loop_backend_test|loop_commit_test|pose_graph_system_test)$'`。通过后提交 `refactor: handle backend commits independently of sensor work`。

## 任务 2　测量回调与双 ROS 接入

**文件** 更名 `include/livo_atlas/ros_common/sensor_queue.h`、`src/ros_common/sensor_queue.cc`、
`tests/common/sensor_queue_test.cc` 的 `sensor_queue` 为 `sensor_dispatcher`。迁移 `processing.{h,cc}`、
`input_diagnostics.h`、`src/app/livo_app.cc`、两端 `livo_node.{h,cc}`、`cmake/{ros1,ros2,tests}.cmake`。
迁移 `tests/common/processing_test.cc`、`tests/ros_common/processing_test_support.h`、
`tests/ros1/{node_test,global_output_clock_test}.cc`、
`tests/ros2/{node_test,global_output_clock_test,image_history_test,node_options_test}.cc`。

**分发器接口** 保留 `Sensor` 枚举和测量类型的对应次序。`would_exceed` 返回 `true` 表示
队首预计超过核心缓冲限制。测量回调返回 `true` 表示系统接纳该条数据。

```cpp
class SensorDispatcher {
 public:
  using Measurement = std::variant<LidarScan, Imu, TimedImage>;
  using MeasurementCallback = std::function<bool(Measurement)>;
  using CapacityCheck = std::function<bool(const Measurement&)>;
  enum class DispatchStatus { kEmpty, kDeferred, kDispatched };

  SensorDispatcher(const SensorBufferOptions& limits, bool stage_timing,
                   MeasurementCallback on_measurement,
                   std::function<void()> on_ready = {});
  bool Add(Measurement measurement);
  DispatchStatus DispatchOne(const CapacityCheck& would_exceed = {});
  bool HasPending() const;
};
```

`HasPending()` 在锁内先检查并重抛已记录的故障，再检查队列。`Close()`、`Fail()`、
`RethrowFailure()` 和现有计数查询维持其契约。`src/ros_common/processing.h` 提供
`SensorDispatcher::MeasurementCallback MakeMeasurementCallback(LivoSystem&)` 供应用和节点测试装配。
`ProcessSensors()`、`DrainSensors()` 和 `RunProcessing()` 的分发器参数使用 `SensorDispatcher&`。

- [ ] 在 `sensor_dispatcher_test` 中增加 `DispatchesMeasurementsInEnqueueOrder`，用不同类型和时间戳直接检查回调收到的数据顺序，覆盖时间戳与入队顺序相反以及 `driver_fix` 原有锚点用例。增加 `DeferredHeadCanBeDispatchedOnce`，预检暂缓时断言队首仍在且回调次数为 `0`，跳过预检后断言回调为 `1`、状态为 `kDispatched`。该回调返回 `false`，仍计一次派发和一次系统拒绝。
- [ ] 增加 `ProducerCanEnqueueDuringCapacityCheckAndDelivery`，分别用条件变量阻塞容量检查和测量回调，验证另一线程的 `Add()` 在释放门控前完成。测试所有退出路径都释放门控并加入线程。增加预检期间记录失败的用例，断言回调未执行并抛出原错误。先构建目标，确认接口尚不存在。
- [ ] 在 `processing_test.cc` 加入 `AppliesBackendCommitBeforeDispatchWhenBothReady`。用首帧提交通知和成功入队将两位都置为就绪，再启动处理线程。装配测量回调，断言它接纳队首前看到的已提交帧数为 `1`，首帧增量仅交付一次。
- [ ] 实现分发器。构造时要求有效测量回调。单消费者在队列锁下取得私有队首视图，解锁后执行可选预检，重新取锁并检查首次失败。队首暂缓时保留原项，允许时取出数据、递减队列计数。解锁后执行测量回调并根据返回值更新拒绝诊断。回调抛出时沿原有会话终止路径处理。队列的关闭和失败操作保留存量，生产者只在队尾追加。预检和回调均由唯一所有者执行，禁止重入派发。
- [ ] `MakeMeasurementCallback()` 复用现有类型转发，只把 `AddImu()` 的 `invalid_argument` 按原逻辑记为普通拒绝。`ProcessSensors()` 每轮调用 `DispatchOne(would_exceed)` 至多 32 次后调用一次 `Update()`。`kDeferred` 遇到 `kWaiting` 时用 `DispatchOne()` 处置同一队首。`more_work` 由同步进展、这次是否派发、`HasPending()` 三者决定。尾部由 `DrainSensors()` 关闭分发器后先推进 `Update()`，等到 `kWaiting` 后再无预检地派发一条。保留旧的联合峰值统计位置。
- [ ] 应用按 `ProcessingEvents`、`LivoSystem`、`SensorDispatcher` 的顺序创建，构造时绑定测量回调。节点持有分发器引用，`ConvertAndEnqueue()` 转换成功后调用 `Add()`。两端和测试使用同一套装配与派发入口。保留等待前后的故障检查、上下文关闭、Gaussian 预览终止、尾部排空和 `Finish()` 的顺序。
- [ ] 构建 `sensor_dispatcher_test processing_test livo_system_test synchronizer_test`，在核心构建目录运行 `OMP_THREAD_LIMIT=1 ctest --output-on-failure -R '^(sensor_dispatcher_test|processing_test|livo_system_test|synchronizer_test)$'`。确认跨批续跑、最后一个暂缓队首和过期图像用例通过。按任务 3 的目标构建双 ROS 并验证接入用例，提交 `refactor: deliver sensor measurements through a dispatcher callback`。

## 任务 3　验证 SDK、双 ROS 与退出

- [ ] 按[独立核心](../../core-build.md)和[双 ROS 构建](../../ros-builds.md)配置，在相应环境执行 `tools/run_regression.py`。以下 `CORE_BUILD`、`NOETIC_BUILD`、`HUMBLE_BUILD` 为各自已配置的构建目录，`RESULT_ROOT` 位于工作区验证目录。独立消费者覆盖安装后的新入口和已有的 `ProcessNext()`。

```bash
OMP_THREAD_LIMIT=1 python3 tools/run_regression.py --sdk-build "$CORE_BUILD" \
  --jobs 1 --output "$RESULT_ROOT/sdk"
# 在已 source Noetic 的终端执行
OMP_THREAD_LIMIT=1 python3 tools/run_regression.py --ros-build "$NOETIC_BUILD" \
  --jobs 1 --output "$RESULT_ROOT/noetic"
# 在已 source Humble 与 Livox underlay 的终端执行
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=74 OMP_THREAD_LIMIT=1 \
  python3 tools/run_regression.py --ros-build "$HUMBLE_BUILD" \
  --jobs 1 --output "$RESULT_ROOT/humble"
```

- [ ] 在 Noetic 环境构建 `lidar_callback_test global_output_clock_test keyframe_trajectory_shutdown_test`，source 对应 devel 空间，依次执行 `rostest livo_atlas lidar_callbacks.test`、`rostest livo_atlas global_output_clock.test`、`rostest livo_atlas keyframe_trajectory_shutdown.test`。Humble 核对 `ros2_node_test`、`ros2_session_test`、`ros2_measurement_conversions_test`、`gaussian_render_publisher_test`。两端核对 `shutdown_process_` 用例，Noetic 另核对 `shutdown_startup`。
- [ ] 核对实际 ROS 订阅、暂停 `/clock`、退出前已开始转换的一条数据，以及故障后该节点的上下文关闭。确认只有后端就绪时提交可交付，停机尾部使用同一测量回调且保留原有 ROS 发布语义。轨迹、地图与 Gaussian 的退出用例沿用受控 worker。

## 任务 4　Noetic 配对回放与实时性记录

- [ ] 在工作区 `validation/` 下用独立源码快照分别构建 `75e3267` 与候选版本。两端均用 Release、相同依赖、相同参数和传感器标定。构建 `fastlivo_mapping livo_atlas_check_loops`。按[已验证的快照方式](2026-12-01-slam-processing.md#任务-6sdk-安装与两份-bag-配对验证)准备目录与环境。复用生成的参数文件核对两侧配置，只更换各自的输出路径。计时回放前结束本轮构建及额外验证进程，保持 CPU 亲和性、OpenMP 上限和回放速率一致。
- [ ] 先做每侧 `Retail_Street` 10 秒冒烟，再做 `Retail_Street.bag` 136 秒和 `CBD_Building_01.bag` 119 秒整包。基线和候选使用不同的输出目录与 ROS master 端口。核对 `replay/summary.json` 的末帧覆盖、输入计数、拒绝和队列峰值、LIO/VIO、正常退出。用 `compare_trajectories.py` 对比相同测量时间的局部轨迹，用 `replay-files.json` 核对原始关键帧哈希，检查回环归档 `consistent` 且封口 `complete: 1`。

```bash
# 在包根目录执行。SNAPSHOT 为已构建的 Noetic 快照，CASE 为新目录。
OMP_THREAD_LIMIT=1 python3 tools/run_regression.py --replay ros1 \
  --loop-checker "$LOOP_CHECKER" --retain compact --output "$CASE" \
  --replay-args --workspace "$SNAPSHOT" --bag "$BAG_DIR/$BAG_NAME" \
  --duration "$DURATION" --rate 1 --port "$REPLAY_PORT" \
  --cpu-affinity "$REPLAY_CPU" --loop-closure --semantic-output --stage-timing

python3 tools/compare_trajectories.py \
  --reference "$BEFORE/replay/trajectory.tum" \
  --candidate "$AFTER/replay/trajectory.tum" --output "$PAIR_JSON"
```

- [ ] 从 `replay-timing.json` 取各传感器的 `*_queue_residence`、`frontend_process` 和 `archive_publication_wait` 样本数、P95/P99。队列驻留只到分发出队，图像到估计的延迟按下一步的配对样本计算。
- [ ] 用两侧等价的验证快照插桩记录 LIVO 端到端延迟。成功入队时在锁内捕获单调时钟和递增序号，锁外记录日志。使用实际入队图像的时间戳加 `time_offset.exposure_time_init` 作为匹配键。每次 LIVO 同步就绪时记录本次窗口的图像曝光时刻，LIO 取同步组的 `lidar_update_time`，VIO 取 `visual_update_time`。时间戳保留 17 位有效数字。在 `Frontend::Process()` 返回且 `result.updated` 时记录结束单调时间。用同一个图像入队记录分别关联该图像的 LIO/VIO 结果，并按两类报告样本数、P95/P99。配对要求唯一的入队候选，单独统计重复时间、未配对和退出尾部。用一条等待、一条过期图像及两条正常更新做采样校验。两个单调时钟采样只在同一进程内相减。插桩补丁和分析命令保留在验证目录。
- [ ] 用同一批成功入队记录按序号恢复实际顺序，按传感器对报告时间戳回退次数、可比样本数和回退幅度 P95/P99，区分同路回退和跨路回退。记录各路时标和已应用的转换偏移，首个 LiDAR 锚点与时钟重置分别说明。对时标还不可比的输入单独报告，后续重排设计需要对实际修正后的时间另做分析。
- [ ] 对照出现轨迹时间序列差异时记录首处分歧，用同序列单线程用例核对接纳和同步。异步回环顺序有差异时保存派发、合并、接纳与版本记录，并用 `loop_admission_test` 和 `loop_commit_test` 验证约束与交付语义。若驻留或端到端 P95/P99 上升，按反序同条件复跑，并检查输入累积、后端负载和停机尾部，记录可复现的回退。更新工程路线与验证记录，保留 compact 摘要、日志、轨迹及哈希清单，提交验证文档。
