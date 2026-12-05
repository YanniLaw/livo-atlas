# LIO 雅可比与排队等待实施计划

> **For agentic workers:** Use `superpowers:executing-plans` to implement this plan task by task. The user has authorized inline implementation and local commits.

**Goal:** 测量雅可比构建的重复计算及 CBD 排队长等待，按实测结果完成局部优化。

**Architecture:** 在基线快照中进行采样与跨线程时序诊断，正式对照使用未插桩库。生产候选集中在现有估计循环和就绪通知顺序，逐项验证后决定保留范围。

**Tech Stack:** C++17、Eigen、PCL、glog、GoogleTest、ROS1 Noetic、ROS2 Humble。

**Spec:** [设计与验收约束](../specs/2026-12-05-lio-jacobian-design.md)。基准为 `3d3fc80`。

## Global Constraints

- 只修改 `livo-atlas`，沿用当前开发分支；诊断构建在隔离快照中完成。
- Google C++ 风格，函数定义之间留空行；框架打印使用 glog。
- 数值计算的状态来源、匹配顺序、滤波表达式与对外行为作为严格对照依据。
- 正式回放固定 CPU `0,2,4,6`、前端两线程、后端四线程、1 倍速。
- 依照已有授权运行验证、本地提交；临时构建在完成后清理，保留原始 bag。

## Review Focus

- 非单位外参与传播状态不同于迭代状态时，使用原有协方差和雅可比状态来源。
- 原始 z 为零时，准备阶段的替代值不会被错误复用到雅可比的原始点计算。
- 空匹配与达到最大迭代次数时，残差、滤波和终止语义与基线一致。
- 就绪回调在队列锁外执行，计时开启、溢出或关闭时保持通知与计数语义。
- 排队诊断允许消费者因其他输入而先运行，跨线程时间字段无数据竞争。

## Task 1: 基线采样与时序归因

**Files:** 本轮 `validation/lio-jacobian/` 中的快照、诊断补丁、回放与比较脚本；不修改生产算法。

**Interfaces:** 消费 `VoxelMapManager::EstimateState()`、`SensorDispatcher::Add()` / `DispatchOne()`、`ProcessingEvents::Notify()` 和 `RunProcessing()`；产出阶段累计、匹配与观测位摘要、单次输入时序及数值核验。

- [x] 保存 `3d3fc80` 源码与当前二进制摘要，运行相关基线测试。
- [x] 添加每 64 个命中点轮换采样及有序观测位摘要；添加单调时钟时序诊断。
- [x] 回放 Retail 前 40 秒与 CBD 前 119 秒，对照已有同段结果，输出采样比例、长等待分段和时序完整性检查。
- [x] 根据采样决定候选，记录决定及限制。

## Task 2: 雅可比局部优化

**Files:** `src/mapping/voxel_map.cc`；`tests/frontend/frontend_test.cc`。

**Interfaces:** 保持 `EstimateState(FilterState&, LioEstimationTiming*)` 及残差接口；消费任务 1 的逐轮匹配与观测摘要。

- [x] 先添加非单位外参、传播与迭代状态不同、零 z、空匹配的回归。数值约束在基线先通过；用隔离的跨迭代缓存错误版本，验证状态别名回归失败。
- [x] 仅实施采样支持的一项局部复用，保持求值顺序。正确缓存范围下，状态别名与其他数值回归通过。
- [x] 两份数据各前 40 秒比较每轮匹配、观测位摘要、滤波、轨迹与关键帧；不一致则调查并撤回不等价候选。CBD 扩展到前 119 秒。

## Task 3: 就绪通知与排队等待

**Files:** `src/sensor/sensor_dispatcher.cc`；`tests/common/sensor_dispatcher_test.cc`。若仅测到运行时调度等待，则只记录证据。

**Interfaces:** 保持 `SensorDispatcher` 对外接口和就绪回调；消费任务 1 的入队、日志、通知、事件交付及取出时刻。

- [x] 若日志延迟通知被实测证实，添加日志 sink 回归，在计时日志交付时检查就绪回调已经执行；观察基线失败。
- [x] 将通知放在入队锁释放后、计时日志之前。验证日志顺序回归、锁外回调、溢出、关闭及输入顺序测试。
- [x] 重跑 CBD 时序诊断并核对计算结果，确认实际消除的等待区间；其余等待按证据记录。

## Task 4: 原速对照与收尾

**Files:** 本计划、`docs/engineering-roadmap.md` 与本轮验证记录。

- [x] 运行 Noetic 和 Humble 的前端、分发器、处理循环、同步器、IMU、系统及工具相关回归，核对预期测试组数。
- [x] 基线与最终未插桩候选分别运行完整 Retail、CBD 前 119 秒，核对输入、迭代、滤波、轨迹、关键帧、回环、最终位姿，以及丢弃计数和队列排空。
- [x] 比较阶段、整步和排队 P95/P99、RSS；需要时追加反序对照。按实际收益决定保留的改动。
- [x] 完成最终只读审查与源码、二进制身份核验，归档报告，清理本轮临时构建并本地提交。

## 基线采样与候选依据

Retail 前 40 秒和 CBD 前 119 秒的诊断与同段基线在输入、迭代、滤波、轨迹、关键帧、回环及最终位姿上全部一致。Retail 的 1,926 轮匹配有序摘要全部核对通过，CBD 的前 40 秒 1,706 轮也与已有有序摘要一致。两份数据都记录完整的逐轮观测摘要，供候选比较。

| 数据 | 外参及叉乘 | 世界点及平面雅可比 | 点协方差投影 | 权重 | 观测填写 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Retail 前 40 秒 | 14.89% | 12.87% | 27.69% | 28.23% | 16.32% |
| CBD 前 119 秒 | 15.18% | 12.41% | 27.50% | 28.25% | 16.66% |

这些比例来自每 64 个命中点轮换采样的计时分段，包含显著的时钟与插桩开销，不能直接当作原版雅可比阶段的精确占比。候选优先复用协方差投影中的传播后 LiDAR 旋转，即 `state_propagat.rot_end * extR_`。用显式 `Matrix3d` 保存，每轮重新计算，并保持后续协方差赋值和乘法顺序。

传播状态引用可能与内部 `state_` 是同一个对象。新增参考回归覆盖非单位外参、不同传播与迭代状态、原始 z 为零，以及状态别名。基线先通过；隔离的整帧缓存错误版本只在状态别名分支失败，位置、旋转和协方差差异达到约 `3e-6`。正确缓存范围的候选通过 Noetic 8 组、Humble 9 组相关 CTest。原计划的结构性求值计数改为这个能捕获实际错误的反例检查。

## 排队时序依据

诊断以单调时钟关联同一 LiDAR 的入队、日志开始及结束、通知开始及结束、条件等待返回、事件交付和取出，事件先存入内存，在停止后写出。Retail 400 个输入、CBD 1,187 个输入的时序完整。Retail 有 16 次、CBD 有 72 次在自身通知前就被其他输入唤醒的消费者取出，这是允许的并发行为。

Retail 两次超过 1 ms 的排队分别为 7.74 ms、9.11 ms，其中 7.62 ms、8.50 ms 处于入队计时日志调用区间。期间处理线程有多次为输出轮询返回等待，但传感器就绪标记尚未发送。CBD 一次 1.15 ms 的排队含约 1.02 ms 的同类区间。上述时长还可能包含调用线程在该区间内的调度等待，不能进一步确定为 glog 内部锁或磁盘写入。

因此将就绪回调移到队列锁释放后、计时输出之前。新增日志 sink 回归在三路输入计时日志交付时检查通知计数，基线得到 `{0,1,2}`，期望 `{1,2,3}`，按预期失败；修改后分发器 22 个测试全部通过。候选另记录分发给系统的测量回调时刻，核查提前通知是否只把等待移到出队后的日志调用。

## 候选诊断

候选回放 Retail 前 40 秒和 CBD 前 119 秒，分别核对 1,926 和 5,269 轮，合计 7,195 轮。每轮匹配和观测摘要全部一致；观测摘要按输入顺序包含雅可比、加权雅可比、逆方差与测量向量。滤波、轨迹、迭代、关键帧、回环与最终位姿也全部匹配同段基线。

点协方差投影的每个采样点平均计时，Retail 从约 33.16 ns 变为 20.23 ns，CBD 从约 34.70 ns 变为 20.98 ns。该区间包含计时及插桩开销，正式收益以未插桩原速对照为准。

下表为时序诊断的 P99，单位为毫秒。通知指入队至 `notify_one()` 返回，交付指入队至调用 `LivoSystem::AdmitMeasurement()` 前，尚不包含预处理和同步等待。等待返回包含重新取得事件互斥量和运行时调度。

| 数据 | 构建 | 入队至通知 | 入队至取出 | 入队至实际交付 |
| --- | --- | ---: | ---: | ---: |
| Retail 前 40 秒 | 基线 | 0.106 | 0.454 | 未单独采集 |
| Retail 前 40 秒 | 候选 | 0.0064 | 0.291 | 0.474 |
| CBD 前 119 秒 | 基线 | 0.101 | 0.176 | 未单独采集 |
| CBD 前 119 秒 | 候选 | 0.0044 | 0.137 | 0.148 |

提前通知消除了该 LiDAR 自身计时输出对就绪通知的直接依赖。候选仍有超过 1 ms 的取出和交付样本，Retail 一次取出后的计时调用约为 7.30 ms。诊断证实计时输出仍可能延迟消费者实际交付，不能将通知提前等同于完整输入流水线消除长等待。当前改动集中于就绪交付与计算复用，现有计时使用同步 glog 输出的影响据实记录。

独立只读审查未发现 Critical 或 Important 问题，核对了缓存范围、求值分组、状态来源、队列锁外通知、溢出与关闭语义，以及测试确定性。

## 未插桩原速对照

Retail 按基线、候选的顺序回放完整数据，两次均完成 1,352 次 LIO、1,351 次 VIO。CBD 以前 119 秒按候选、基线的顺序回放，两次均完成 1,184 次 LIO、1,183 次 VIO。四次正式回放全部收齐输入，消息丢弃计数为零。两份数据的输入、更新顺序、逐帧迭代、滤波、轨迹、关键帧摘要、回环约束和最终优化位姿全部一致。

下表耗时为 P95 / P99，单位为毫秒，RSS 为进程峰值采样，单位为 MiB。

| 数据 | 构建 | 雅可比构建 | LIO 整步 | LiDAR 排队 | 峰值 RSS |
| --- | --- | ---: | ---: | ---: | ---: |
| Retail | 基线 | 2.983 / 3.200 | 14.601 / 16.055 | 0.114 / 0.347 | 871.68 |
| Retail | 候选 | 2.530 / 2.656 | 13.880 / 15.285 | 0.090 / 0.154 | 862.25 |
| CBD | 基线 | 4.258 / 4.622 | 19.711 / 21.302 | 0.096 / 0.154 | 811.55 |
| CBD | 候选 | 3.660 / 4.003 | 19.173 / 20.776 | 0.086 / 0.133 | 822.21 |

Retail、CBD 的雅可比 P99 分别下降约 17.0% 和 13.4%，LIO 整步 P99 分别下降约 4.8% 和 2.5%，因此保留每轮旋转乘积复用及就绪通知顺序调整。CBD 候选的采样 RSS 峰值高约 10.7 MiB，本轮收益集中在计算与通知路径。

四次正式回放的 LiDAR 与图像接入队列峰值均为 1 帧，停止时三路接入队列与 LiDAR 同步缓冲排空。正式日志已确认未包含诊断插桩的逐轮摘要与采样输出。以上为本机、这两份数据和当前配置下的配对结果。

## 复现与证据

Noetic 在已配置的工作区执行以下命令，CTest 从构建目录启动，以兼容本机版本。

```bash
source /opt/ros/noetic/setup.bash
cmake --build build --target fastlivo_mapping frontend_test \
  sensor_dispatcher_test processing_test -j4
(
  cd build
  ctest --output-on-failure \
    -R '^(regression_tools_test|shutdown_process_idle|_ctest_livo_atlas_gtest_(frontend|sensor_dispatcher|synchronizer|imu_measurement|livo_system|processing)_test)$'
)
```

Humble 使用同一源码，以 Release、`LIVO_ATLAS_ROS_VERSION=2` 配置，构建前端、分发器、同步器、IMU、处理循环、系统及 ROS2 节点测试和消息类型支持库。CTest 选择 `regression_tools_test`、`shutdown_process_idle`、`frontend_test`、`sensor_dispatcher_test`、`synchronizer_test`、`imu_measurement_test`、`processing_test`、`ros2_node_test`、`livo_system_test`，预期 9 组全部通过。

`validation/lio-jacobian/` 中的 `build-probe.py` 保存诊断构建方法，`probe_trace.h` 定义时序事件，`summarize-probe.py` 核对数值、观测位摘要与时序，`run-replay.sh` 保存原速命令，`summarize-formal.py` 核对正式回放。每次原速回放启用 `--stage-timing --loop-closure --keyframe-trajectory`；环境和亲和性遵循全局约束，Retail 时长 136 秒，CBD 时长 119 秒。

`baseline-profile-comparison.json`、`candidate-profile-comparison.json` 保存诊断，`notify-red-test.log`、`cache-lifetime-red-test.log` 保存两个反例失败的证据，`candidate-noetic-tests.log`、`humble-tests.log` 保存相关回归。时序 CSV 使用单调时钟，避免将日志头的生成时间误作实际入队时刻。

`formal-comparison.json` 保存正式对照，`final-validation-audit.json` 汇总测试、数值、队列和身份核验。最终本机源码与二进制摘要均与正式回放快照一致。独立只读审查通过后，清理本轮本机与容器内约 401 MiB 临时构建及对象文件，保留约 208 MiB 日志、滤波、轨迹、关键帧摘要、时序、源码补丁和汇总。原始 bag 保留，Humble 容器恢复为停止状态。
