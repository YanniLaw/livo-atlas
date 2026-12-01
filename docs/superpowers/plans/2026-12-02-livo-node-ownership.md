# LivoNode 所有权与启停实施计划

> 实施时使用 `superpowers:subagent-driven-development` 或 `superpowers:executing-plans` 逐项完成。复用现有行为测试，新增用例覆盖本次迁移独有的回归风险。

**目标** 将在线 SLAM 的装配、运行和收尾集中到一个共享的 `app::LivoNode`。

**架构** `RunLivo()` 读取参数并创建一个应用节点。应用节点组合现有 ROS 接入类、分发器、`LivoSystem` 和可选输出，两端共用线程启停流程。核心通过既有的版本化增量接口交付地图提交。

**技术栈** C++17、GLOG、Google C++ 编码规范、CMake、GoogleTest、ROS1 Noetic、ROS2 Humble。

**设计** [LivoNode 所有权与启停](../specs/2026-12-02-livo-node-ownership-design.md)

## 全局约束

- 用 `a838945` 作为行为基线。只在 `livo-atlas` 包内调整应用所有权和启停，直接使用普通 C++ 成员。函数定义之间留空行，头文件保护宏遵循工程路径。保留设计列出的六个算法名称。
- 保留独立 SDK 构建、两个已安装的 ROS 接入类、主要 CMake 目标、可执行文件和运行参数，ROS 架构选择沿用现有 CMake 入口。
- 沿用传感器 FIFO、`driver_fix` 锚点、32 条批量上限、现有输入限制和后端优先顺序。继续使用 `ros.executor_threads`、4 ms IMU 传播、1 ms 有条件输出检查、5 ms 墙钟停止检查。
- 保留已有话题、QoS、TF、GLOG 诊断字段、归档格式、配置内容和退出状态。可选输出由现有参数配置。

## 文件与接口

| 文件 | 任务及责任 |
| --- | --- |
| `src/app/livo_node.h` | 新增内部 `livo_atlas::app::LivoNode`，声明成员依赖顺序和节点入口。保护宏为 `LIVO_ATLAS_APP_LIVO_NODE_H_`。 |
| `src/app/livo_node.cc` | 新增构造、共用执行器流程、事件回调、退出和输出收尾。 |
| `src/app/livo_app.cc` | 保留 `RunLivo(int, char**)`，集中进程初始化、信号、读取参数、运行节点和中间件关闭。 |
| `cmake/node.cmake` | 把共享节点源加入现有 `fastlivo_mapping`，沿用平台宏、链接关系和安装路径。 |
| `tests/gaussian/ros_entry_smoke.py` | 用现有真实节点与 socket 夹具覆盖高斯配置校验早于系统构造。 |
| `docs/core-build.md`、`docs/ros-builds.md`、`docs/engineering-roadmap.md` | 实施后更新入口和运行说明，保留 SDK 和已安装 ROS 接入方式。 |

共用节点使用现有 `app::RosNode` 与本版本的 `NodeOptions`，后者在应用内部用 `RosNodeOptions` 指代。公开操作如下，作用域限于可执行文件的私有源码。

```cpp
LivoNode(std::shared_ptr<RosNode> ros_node, RosNodeOptions options);
void Spin(const ShutdownSignal& shutdown_signal);
bool Finish();
```

一个节点实例服务一次运行。`Spin()` 返回时，执行器与处理线程均已结束，正常调用方随后执行 `Finish()`。应用节点的核心、分发器和输出通过私有成员访问。现有已安装接入类的 `LivoNode(native_node, options, dispatcher)` 继续适用于自定义调度的下游。

## 重点验证

| 输入或失败条件 | 预期结果 | 用例 |
| --- | --- | --- |
| 已存在的 Gaussian 输出目录 | 节点以 1 退出，保留已有目录，系统输出目录尚未创建。 | 任务 1 的 `--expect-invalid-gaussian-path`。 |
| Noetic 等待 master 或空闲，Humble 尚无输入且时钟暂停 | 信号或上下文变化能退出，处理线程被唤醒并回收。 | 任务 2 的 `shutdown_startup`、`shutdown_process_idle`、`shutdown_process_late`。 |
| 退出前已有输入开始转换，或仅后端事件就绪 | 前者进入既有尾部排空，后者独立交付后端结果。 | 任务 2 的节点测试、`ProcessingTest.DeliversBackendCommitAfterTheLastScan`。 |
| worker 收尾慢、超时、报告写入失败或重复信号 | 既有状态、退出码与输出诊断继续可观测，收尾执行一次。 | 任务 2 的进程退出用例和 `--fail-report`。 |
| 最终位姿版本在尾部改变 | 首先完成系统，随后高斯收尾读取末次提交。 | 任务 2 的 `GaussianFinalizationTest.FinalPoseIncludesBackendTail` 和应用调用顺序复查。 |

## 任务 1　集中在线装配与所有权

- [x] 复用 `tests/gaussian/ros_entry_smoke.py`，增加 `--expect-invalid-gaussian-path`。在启动节点前建好夹具的 `previews` 目录并放入固定内容的标记文件。向节点提供这一路径作为 Gaussian 输出，断言退出码为 `1`，日志含 `Gaussian output directory must not already exist`，`node-output` 不存在，标记文件内容未改变。使用任务 2 的第一条 smoke 命令先测基线，再测候选。
- [x] 在 `src/app/livo_node.h` 声明前述接口。成员按 `ros_node_`、已校验的 `options_`、`events_`、`system_`、`dispatcher_`、各输出、`ros_adapter_` 的依赖顺序声明。轨迹和几何发布器各自先于其 worker。处理线程的存活范围限于 `Spin()`，应用类的成员满足逆序析构。
- [x] 在 `src/app/livo_node.cc` 实现构造。由文件内的 `RosNodeOptions ValidateNodeOptions(RosNodeOptions options)` 调用 `GaussianMapping::ValidateConfig(options.livo)` 后返回配置，在初始化 `system_` 之前使用。绑定系统的 `kBackendReady`、分发器的测量回调与 `kSensorReady`。把现有输出装配迁入构造，在需要时注册单个 `SetOnlineSubmapDeltaCallback()`。以 `void ObserveSubmapDelta(const OnlineSubmapDelta& update)` 复用现有三个消费者的交付顺序，以 `void PollOutputs()` 复用轮询顺序。只在存在可选输出时装配轮询。
- [x] 将 `RunMappingNode()` 改为共享 `LivoNode::Spin()`。复用 `RunProcessing(dispatcher_, system_, events_, callbacks, use_steady_imu_clock)` 和现有全局修正选择。保留 Noetic 的 ROS 传播定时器与启动前停止检查、Humble 的节点上下文和停止墙钟定时器。核对运行期错误、外部关闭和执行器抛异常三个分支，确保等待中的处理线程被唤醒，退出路径回收回调与线程。
- [x] 在 `Spin()` 的处理线程回收后检查已记录的入口和核心错误。运行期失败沿原有 `ros_adapter_.Fail()`、`system_.RecordFailure()` 和首个错误传播路径。实现 `bool LivoNode::Finish()`，迁移 `StopPreview()`、`DrainSensors()`、输入统计、系统收尾和可选输出收尾。保留现有 GLOG 行与键。`StopPreview()` 或 `DrainSensors()` 异常继续由系统记录并输出输入统计。Gaussian 返回失败时，继续完成轨迹和几何输出并返回 `false`。
- [x] 缩小 `RunLivo()` 到进程边界，保留两端 init 和信号对象的现有相对顺序。读取配置后构造 `app::LivoNode`，执行 `Spin()`，将 `Finish()` 的布尔结果映射为退出码。节点在 ROS 关闭前析构，信号对象活到关闭结束。让 `cmake/node.cmake` 编入 `src/app/livo_node.cc`。`src/app/livo_main.cc` 继续初始化 GLOG 并返回 `RunLivo()`。
- [x] 重建 `fastlivo_mapping`，运行本任务的配置校验路径及任务 2 的 `shutdown_process_idle`。核对 `src/app/livo_app.cc` 仅装配一次完整节点，保留 SDK 和 ROS 接入头的原接口。提交 `refactor: let LivoNode own the online SLAM application`。

## 任务 2　验证 SDK、双 ROS 与高斯收尾

- [x] 按[独立核心依赖](../../core-build.md#普通-cmake-工程)和[双 ROS 构建说明](../../ros-builds.md)准备三个构建目录。非标准依赖通过实际 `CMAKE_PREFIX_PATH` 或配置包路径提供。Noetic 配置开启 `CATKIN_ENABLE_TESTING`，Humble 和 SDK 开启 `BUILD_TESTING`。在包根执行回归工具，每条 ROS 命令在各自已 source 的独立终端执行。所有输出子目录应为新目录。

```bash
cmake -S . -B "$CORE_BUILD" -DLIVO_ATLAS_ROS_VERSION=0 \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
OMP_THREAD_LIMIT=1 python3 tools/run_regression.py --sdk-build "$CORE_BUILD" \
  --jobs 1 --output "$RESULT_ROOT/sdk"

# Noetic 环境及对应工作区。
OMP_THREAD_LIMIT=1 python3 tools/run_regression.py --ros-build "$NOETIC_WS/build" \
  --jobs 1 --output "$RESULT_ROOT/noetic"
(cd "$NOETIC_WS" && OMP_THREAD_LIMIT=1 catkin_make run_tests_livo_atlas -j1)
catkin_test_results "$NOETIC_WS/build/test_results"

# Humble 环境及 Livox underlay，使用本机空闲的 DDS 域。
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=74 OMP_THREAD_LIMIT=1 \
  python3 tools/run_regression.py --ros-build "$HUMBLE_WS/build/livo_atlas" \
  --jobs 1 --output "$RESULT_ROOT/humble"
```

- [x] 检查独立 SDK 全量与安装消费者通过。Noetic 核对 `lidar_callbacks.test`、`global_output_clock.test`、`keyframe_trajectory_shutdown.test` 和 `shutdown_startup`。如需单跑，先构建 `lidar_callback_test global_output_clock_test keyframe_trajectory_shutdown_test`，source 该工作区 `devel/setup.bash` 再执行 `rostest livo_atlas <上述文件名>`。Humble 核对 `ros2_node_test`、`ros2_session_test`、`ros2_measurement_conversions_test` 和 `gaussian_render_publisher_test`。两端都核对 `shutdown_process_*`，包括 `idle`、`int`、`term`、`slow`、`timeout`、`evaluation_refusal`，Humble 另含 `late` 和 `late_timeout`。记录实际执行和跳过的用例。
- [x] 在两端实际可执行文件上分别运行以下受控 worker 检查。使用选定 ROS 工作区的运行环境，`ROS_MODE` 分别取 `1` 和 `2`。`NODE` 指向本次构建的 `fastlivo_mapping`。在 socket 路径长度受限的环境中，`SMOKE_ROOT` 使用名称较短的绝对路径。

```bash
python3 tests/gaussian/ros_entry_smoke.py --system "$ROS_MODE" --node "$NODE" \
  --output "$SMOKE_ROOT/ros${ROS_MODE}-bad-path" --expect-invalid-gaussian-path
python3 tests/gaussian/ros_entry_smoke.py --system "$ROS_MODE" --node "$NODE" \
  --output "$SMOKE_ROOT/ros${ROS_MODE}-gaussian" \
  --persistent --finalize --joint-render --publish-preview
python3 tests/gaussian/ros_entry_smoke.py --system "$ROS_MODE" --node "$NODE" \
  --output "$SMOKE_ROOT/ros${ROS_MODE}-gaussian-report" \
  --persistent --finalize --fail-report
```

- [x] 确认空会话 smoke 能在暂停时钟时保持输出轮询、收尾只执行一次，报告写入失败时仍产生轨迹和几何收尾诊断。用 Linux SDK 中的非空夹具核对最终版本与后端尾部，再复查共享节点调用顺序和回调作用域。

```bash
OMP_THREAD_LIMIT=1 "$CORE_BUILD/gaussian_finalization_test" \
  --gtest_filter='GaussianFinalizationTest.FinalPoseIncludesBackendTail:GaussianFinalizationTest.IncrementalObservationsPreserveFinalization'
```

## 任务 3　Noetic 配对回放与记录

- [x] 使用独立 Noetic 快照构建 `a838945` 和任务 1 的候选提交，分别构建 `fastlivo_mapping` 和 `livo_atlas_check_loops`。复用已验证的[快照构建与环路检查命令](2026-12-01-slam-processing.md#任务-6sdk-安装与两份-bag-配对验证)。两侧使用同一环境、依赖、Release、标定和生效参数。构建结束再回放，固定 CPU 亲和性、OpenMP 和回放速率。
- [x] 两侧先各做一次 Retail 10 秒冒烟。再按下方命令各跑 `Retail_Street.bag`（`136` 秒）和 `CBD_Building_01.bag`（`119` 秒），核对实际覆盖至 EOF。每次指明对应快照 `SNAPSHOT`、其检查工具 `LOOP_CHECKER`、空闲端口 `REPLAY_PORT` 及新的 `CASE`。默认这一对照用已有的 SLAM 与语义输出配置，真实高斯回放另存结果。

```bash
OMP_THREAD_LIMIT=1 python3 tools/run_regression.py --replay ros1 \
  --loop-checker "$LOOP_CHECKER" --retain compact --output "$CASE" \
  --replay-args --workspace "$SNAPSHOT" --bag "$BAG_DIR/$BAG_NAME" \
  --duration "$DURATION" --rate 1 --port "$REPLAY_PORT" \
  --cpu-affinity "$REPLAY_CPU" --loop-closure --semantic-output --stage-timing

python3 tools/compare_trajectories.py \
  --reference "$BEFORE/replay/trajectory.tum" \
  --candidate "$AFTER/replay/trajectory.tum" --output "$PAIR_JSON"
```

- [x] 核对 `clean_shutdown`、回放和节点退出码、末条估计时间、LiDAR/IMU/图像接收及拒绝计数、LIO/VIO 更新数。检查 `PAIR_JSON` 中 `exported_values_identical: true`。从 `replay-files.json` 比较 `keyframes/dataset.yml` 和 `keyframes/frames/` 下原始条目的 SHA256。检查 `replay-inspection/report.yml` 中 `status: consistent`，在线子地图元数据为 `complete: 1`。以 `replay-timing.json` 对照输入驻留、前端和提交延迟。遇到局部轨迹差异或可复现的延迟上升，反序复跑并记录第一处分歧。异步后端查询不同的场景记录合并、接纳和提交顺序，结合回环归档和定向测试检查。
- [x] 如果有可用的 Python/CUDA worker，单独补做一条真实非空 3DGS 回放。启动使用新的私有 socket 和输出目录，按跨机器说明配置。把 `--gaussian-socket "$SOCKET"`、`--gaussian-output "$CASE/replay/gaussian"`、`--gaussian-persist-submaps` 和 `--gaussian-finalize-on-shutdown` 放在上方回放命令的 `--replay-args` 后。比较 `finalization.json`、`map.json` 的最终位姿版本与 SLAM 归档的 `committed_version`。记录实际覆盖，区分真实训练、空会话协议和非空 SDK 夹具。[独立 worker 的跨机器启动步骤](../../gpu-slam-validation.md#跨机器复现)
- [x] 在验证目录保存构建报告、基线与候选提交、配对摘要和哈希清单。更新 `docs/core-build.md`、`docs/ros-builds.md`、`docs/engineering-roadmap.md` 的实际入口，记录仅安装包消费与自定义接入时对应的构造方式。运行 `git diff --check`，提交验证文档。

[实际验证记录](../../livo-node-ownership-validation.md)
