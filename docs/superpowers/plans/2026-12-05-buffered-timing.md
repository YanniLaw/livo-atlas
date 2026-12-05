# 有界阶段计时实施计划

> **For agentic workers:** Use `superpowers:executing-plans` with independent implementation tasks for the recorder, integration and Python parsing. The user authorized implementation and local commits.

**Goal:** 将阶段计时 IO 移出接入与处理路径，保留有界原始记录和可校验的回放统计。

**Architecture:** 简单进程级记录器沿用现有 glog 语义；系统初始化预留容量，公共入口在所有生产者停止后导出，SDK 显式调用导出。新元数据用于重建更新和判定采集完整性。

**Tech Stack:** C++17、标准互斥量与向量、glog、GoogleTest、Python、ROS1 Noetic / ROS2 Humble。

**Spec:** [有界阶段计时设计](../specs/2026-12-05-buffered-timing-design.md)，基准 `7b52c7e`。

## Global Constraints

- 只修改 `livo-atlas`，Google C++ 风格，不采用 Pimpl，函数定义之间留空行。
- 保留 `diagnostics.stage_timing` 开关，默认关闭不分配样本缓存。
- 缓存 262,144 条、阶段名最多 63 字符；损失只影响诊断，必须计数报告。
- 普通日志、算法和输入语义保持；最终导出通过 glog。
- 原速回放固定前端两线程、后端四线程、CPU `0,2,4,6`；本地提交，原始 bag 保留。

## Review Focus

- 多个系统或线程的样本不会因单个系统 Finish 提前导出。
- Flush 不访问已销毁阶段名，不重复样本，关闭模式不触发预留。
- 入队结束时刻与记录时刻区分，更新作用域在异常或嵌套后正确恢复。
- 不完整导出不会被两个回放器当作完整分位数；旧日志兼容。
- 正常与异常入口均在所有生产者结束后导出，SDK 明确显式导出。

## Task 1: 记录器与元数据

**Files:** `include/livo_atlas/common/timing.h`、`src/common/timing.cc`、`tests/common/timing_test.cc`、相关 CMake。

**Interfaces:** `TimingRecorder(capacity)`、`InitializeStageTimings()`、`FlushStageTimings()`、`LogLioIterations(int)`、`TimingUpdateScope(bool enabled, bool lidar_update)`；原有阶段接口保留，duration 重载允许传入采样时刻。

- [x] 保存基线源码和库摘要，核对 `7b52c7e` 已通过的双 ROS 回归与本轮旧行为反例。
- [x] 先添加延后输出、溢出、字符串所有权、并发生产、重复导出、空导出和作用域恢复回归，观察基线失败。
- [x] 实现固定容量记录、初始化预留和停止后导出，验证回归与默认关闭路径。

## Task 2: 生命周期与现有调用集成

**Files:** `src/core/livo_system.cc`、`src/sensor/sensor_dispatcher.cc`、`src/app/livo_main.cc`、相关现有 C++ 测试。

**Interfaces:** 使用任务 1 的预留、作用域、迭代计数和导出函数；不在单个 System::Finish 隐式导出全局缓存。

- [x] 初始化启用计时的系统时预留；成功前端更新创建作用域；缓存原有迭代计数，入队样本传入真实结束时刻。
- [x] 公共入口在节点完全析构后导出，覆盖成功和失败；SDK 测试在生产者停止后显式导出。
- [x] 验证延后日志的通知语义、系统隔离、错误路径、重复结束和相关现有 C++ 回归。

## Task 3: Python 完整性与更新重建

**Files:** `tools/mapping_log.py`、`tools/timing_analysis.py`、两套 baseline runner 及对应 Python 测试。

**Interfaces:** 识别附加的 `time_ns sequence update_id kind` 与每批 `timing_buffer` 尾标记；保留现有正常 stage 汇总接口，增加明确的 capture 状态与按编号重建接口。

- [x] 先添加延后顺序、旧格式、后台记录、损坏字段、丢失、缺尾和序号重复/倒序回归，观察失败。
- [x] 实现新旧解析，拒绝不完整正常统计；两个 runner 保存采集状态并在不完整时判失败。
- [x] 验证 Python 回归，并让本轮验证脚本使用新更新关联接口。

## Task 4: 双 ROS 与真实数据验收

**Files:** 本计划、`docs/engineering-roadmap.md`、本轮 `validation/buffered-timing/`。

- [x] 构建并运行 Noetic、Humble 的计时、分发器、处理循环、同步器、IMU、系统、工具及入口相关测试。
- [x] 原速回放完整 Retail 与 CBD 前 119 秒，对照旧启用计时基线和新版本开关两种模式；核对输入、更新、滤波、轨迹、关键帧与回环，启用时不得丢计时样本。
- [x] 使用采样时刻和更新编号分析排队与交付，比较阶段、进度和 RSS，如实记录观测限制。
- [x] 完成独立审查、身份核验、临时构建清理与本地提交。

## 实施结果

`TimingRecorder` 用固定上限的向量保存自有阶段名、耗时、单调采样时刻、记录序号和更新关联。初始化时预留，接入与处理路径只做记录，不逐条调用 glog。默认关闭时不预留存储。普通的更新日志仍保持原有时机和语义。

入口在节点和全部生产者析构后导出，异常路径也遵守这个边界。SDK 在停止自己的接入线程和系统后显式调用 `FlushStageTimings()`；单个系统结束不会提前导出其他实例的样本。两个独立 SDK 消费者分别暴露出 catkin 库清单及安装头清单的遗漏，补齐 `livo_atlas_timing` 与 `common/timing.h` 后均通过编译、链接和运行。

解析器根据更新编号恢复 LIO/VIO 阶段，验证每批尾标记、计数、从 1 开始的连续序号、更新类型和丢失计数。两套 runner 保存 `stage_timing_capture`；不完整数据不生成正常阶段统计，并使验证失败。旧日志标为 `legacy_unknown`，继续可读，但不能证明采集完整。请求开启计时且已有成功更新、却完全没有采集记录的情况也会判失败。

记录器回归先验证旧实现会在生产者上直接输出，再验证延后输出、阶段名所有权、采样时刻、溢出、并发生产、重复导出和嵌套异常作用域。独立审查发现的序号缺口和更新类型冲突均补充了先失败后通过的解析回归。

## 原速回放

对照 `7b52c7e` 的计时开启模式，以及新版计时开启和关闭两种模式。Retail 完整回放使用 `--duration 136`，实际覆盖约 135 秒；CBD 使用前 119 秒。六轮均以原速、固定 CPU 和线程预算运行，正式测量没有与编译重叠。Retail 顺序为旧开、新开、新关；CBD 顺序为新关、新开、旧开。

Retail 每轮收齐 1,355 条 LiDAR、27,447 条 IMU、1,355 幅图像，完成 1,352 次 LIO 和 1,351 次 VIO。CBD 每轮收齐 1,187 条 LiDAR、23,988 条 IMU、1,187 幅图像，完成 1,184 次 LIO 和 1,183 次 VIO。两份数据的输入、实时更新顺序、滤波状态文件、轨迹、关键帧内容摘要、回环约束与最终位姿逐项一致。计时开启的逐帧迭代序列也一致；关闭模式不记录迭代序列，因此不声称在该模式观测到了迭代一致性。

新版开启模式分别完整导出 125,905 和 109,352 条记录，`dropped=0`；关闭模式没有阶段样本。六轮消息丢弃计数为零，停止时三路接入队列和 LiDAR 同步缓冲均排空。同步器保留末尾未能组成下一次更新的 IMU 和图像：Retail 为 24 / 2，CBD 为 21 / 2，三个模式相同。

下表为首组六轮的 LIO 整步 P95 / P99，单位毫秒；统计排除首次建图更新，不混入 VIO。RSS 为进程峰值采样，单位 MiB；退出耗时包含正常收尾及计时导出，单位秒。

| 数据 | 模式 | LIO 整步 | LiDAR 排队 P99 | 峰值 RSS | 退出耗时 |
| --- | --- | ---: | ---: | ---: | ---: |
| Retail | 旧版开启 | 15.038 / 16.696 | 0.296 | 886.46 | 0.502 |
| Retail | 新版开启 | 15.170 / 16.390 | 0.135 | 870.41 | 0.961 |
| Retail | 新版关闭 | 未采集 | 未采集 | 872.72 | 0.552 |
| CBD | 旧版开启 | 19.494 / 20.511 | 0.123 | 820.68 | 0.583 |
| CBD | 新版开启 | 21.076 / 22.778 | 0.122 | 833.04 | 0.953 |
| CBD | 新版关闭 | 未采集 | 未采集 | 815.13 | 0.703 |

这组结果不能证明整步稳定提速；CBD 的整步 P99 升高约 11%，因此追加旧开、新开的反序对照核实差异。复测的输入、更新顺序、迭代、滤波、轨迹、关键帧、回环和位姿既与各自初次运行一致，也在新旧之间一致。新版仍完整导出 109,352 条记录，零丢失。

| CBD 反序复测 | LIO 整步 P50 / P95 / P99 (ms) | 峰值 RSS (MiB) | 退出耗时 (s) |
| --- | ---: | ---: | ---: |
| 旧版开启 | 15.058 / 19.091 / 20.651 | 827.89 | 0.617 |
| 新版开启 | 15.236 / 19.269 / 21.368 | 840.42 | 0.903 |

复测的新版整步 P99 仍高约 3.5%，未显示 CBD 性能收益；单次差异不能进一步归因为记录器、系统调度或 CPU 状态。保留本次改动的依据是生产者路径移除了逐条计时 IO，且获得可验证的原始时序和完整性，不将其描述为确定的整步优化。诊断默认关闭。关闭模式只报告外部输入、发布进度和资源，不生成内部阶段分位数。

## 跨线程采样的用途与限制

新版按同一传感器的 FIFO 顺序配对入队结束和取出记录，使用真实单调采样时刻重建排队区间。Retail 三路配对共 30,157 条，CBD 共 26,362 条；入队时刻重建误差均为 0 ns。两轮新版开启模式均无超过 1 ms 的 LiDAR 排队。

Retail 超过 1 ms 的图像排队有 990 次，IMU 有 13,230 次；按当前整步计时区间计算，这些排队多数时间均与前端处理重叠。CBD 对应为图像 980 次全部多数重叠，IMU 412 次中 384 次多数重叠。这能帮助区分消费者正在处理与空闲等待，但不是完整的调度归因。

`time_ns` 是阶段采样时刻，日志头时间是停止后输出时刻。整步区间以原有采样端点重建，不能将其当作线程实际占用 CPU 的区间。本轮没有采集 `AdmitMeasurement()` 完成时刻，排队范围止于调用测量回调之前，不能推导完整测量接入完成延迟。旧日志没有单调采样时刻，不能作同样的跨线程重建。

缓存有固定上限，长回放会耗尽容量；耗尽后保留已记录样本并累计丢失，不阻塞传感器。验证会明确拒绝这种不完整统计。停止后集中导出增加了退出耗时；强制杀进程或断电不会保留未导出的内存样本。这些取舍适用于显式开启的诊断，默认运行仍关闭。

## 验证与复现

Noetic 通过 10 组相关 CTest，Humble 通过 11 组（多一组 `ros2_node_test`），均包含工具、空闲退出、前端、计时、同步器、IMU、系统、分发器、处理循环与位姿图集成回归。两端公共头检查通过。Python 共 191 项，1 项跳过，其余通过；本轮验证辅助脚本的 4 项回归通过。独立 catkin 消费者与 ROS0 安装消费者均验证了新计时 API；安装消费者也运行了 LO/LIO/VIO、子地图、几何与 COLMAP 导出场景。

```bash
source /opt/ros/noetic/setup.bash
cmake --build build --target fastlivo_mapping timing_test \
  frontend_test sensor_dispatcher_test livo_system_test \
  pose_graph_integration_test -j4
(
  cd build
  ctest --output-on-failure \
    -R '^(regression_tools_test|shutdown_process_idle|_ctest_livo_atlas_gtest_(timing|frontend|sensor_dispatcher|synchronizer|imu_measurement|livo_system|processing|pose_graph_integration)_test)$'
)
```

Humble 用同一源码以 Release、`LIVO_ATLAS_ROS_VERSION=2` 配置，构建对应目标、ROS2 节点测试与消息类型支持库。CTest 使用同名测试而无 catkin 前缀，再加 `ros2_node_test`。

`validation/buffered-timing/run-replay.sh` 固定回放环境并核验正常退出，将关键帧内容保存为 SHA256 后移除本轮帧负载；`compare-replays.py` 使用正式解析接口核验更新关联、输出一致性和跨线程采样，`summarize-formal.py` 汇总两份数据。原速命令示例：

```bash
validation/buffered-timing/run-replay.sh \
  /path/to/built-workspace retail-new-on Retail_Street 136 on
python3 validation/buffered-timing/summarize-formal.py \
  --output validation/buffered-timing/formal-comparison.json
```

`formal-comparison.json` 保存六轮正式对照，`cbd-repeat-comparison.json` 保存反序复测与初次结果的交叉核验。`final-noetic-tests.log`、`final-humble-tests.log`、`final-python-tests.log`、`sdk-evidence/` 保存双 ROS、工具与 SDK 证据。原始计时在各轮 `mapping.log` 中，采样元数据保留到纳秒整数字段；关闭模式没有内部采样。源码补丁、基线与候选库摘要以及最终审计单随验证资料保留。

最终独立只读审查未发现遗留实质问题。当前与回放候选的 622 个代码文件一致，基线的 620 个代码文件对应 `7b52c7e`；mapper 和 21 个 livo 库均匹配候选摘要。Humble 构建源码的 622 个文件也与当前一致。`final-identity-audit.json`、`humble-source-audit.json` 与 `final-validation-audit.json` 保存核验依据。

验收后清理本轮本机源码/二进制快照、独立 SDK 构建、临时归档和容器试验构建；保留原始 bag、主工作区 build/devel、回放原始日志、滤波/轨迹文件、关键帧摘要和 SDK 证据。Humble 容器恢复为原先的停止状态。`cleanup.json` 记录准确清理路径，不对未完整记录的总释放字节数作精确声明。改动在当前开发分支本地提交。
