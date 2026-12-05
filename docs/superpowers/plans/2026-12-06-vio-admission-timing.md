# VIO 与测量接入计时实施计划

> **For agentic workers:** Use `superpowers:subagent-driven-development` for independent VIO and dispatcher implementations, with parent integration and final independent review. The user authorized implementation, automatic validation and local commits.

**Goal:** 用现有计时机制分解视觉慢帧和测量接入开销，并用两份数据验证结果与诊断成本。

**Architecture:** 普通 `VioTiming` 由算法填写、系统记录；分发器在测量回调外采样完成区间。保留旧接口、默认关闭与现有调度，复用记录器和正式解析器。

**Tech Stack:** C++17、TicToc、glog、GoogleTest、Python、Noetic / Humble。

**Spec:** [设计与边界](../specs/2026-12-06-vio-admission-timing-design.md)。基准 `6d5b4ed`。

## Global Constraints

- 只修改 livo-atlas，Google C++ 风格、函数间空行，不使用 Pimpl、不增加线程或配置项。
- 保持 VIOManager/Frame/Feature/Pose6D/SubSparseMap/VOXEL_LOCATION 名称，旧调用入口可编译链接。
- 保留算法运算、地图与可视化调用顺序；map_update 两段累加。
- 诊断由 diagnostics.stage_timing 控制，关闭无新增计时和记录，成功 VIO 才关联更新。
- 接入回调正常返回才记录，false 保持拒绝计数，异常原样传播；单调采样端点与日志输出时间区分。
- 正式回放原速，CPU 0,2,4,6，OpenMP 2、后端 4、BLAS 1；本轮临时内容限 validation/vio-admission-timing，保留 bag。

## Review Focus

- 视觉地图初次创建、后续跟踪、零匹配和跳过更新不能被计时改变。
- 两个计时指针同时传入及结构重用时，只填写对应成功更新，其他结构清零。
- map_update 与 visualization 的非连续边界不能重排调用，也不能将重叠子阶段重复求和。
- 接入拒绝、抛异常、空队列和背压与原有通知、队列计数和错误传播一致。
- 新阶段关联、采集容量与 FIFO 时间配对完整，关闭模式缺少内部采样的限制明确。

## Task 1: 原有行为与失败回归

**Files:** tests/core/livo_system_test.cc、tests/common/sensor_dispatcher_test.cc；本轮 validation 目录。

**Interfaces:** 使用现有 SystemOptions::stage_timing、FlushStageTimings 和旧处理接口，不依赖尚未声明的新结构。

- [x] 保存旧源码/配置与 mapper、livo 库快照摘要，核对基线工作区；准备本轮进度记录。
- [x] 添加成功 VIO 的六阶段与三传感器接入阶段回归，观察旧实现缺少记录而失败。

## Task 2: 视觉计时与前端接口

**Files:** include/livo_atlas/frontend/{diagnostics.h,frontend.h,vision/vio.h}、src/frontend/{frontend.cc,vision/vio.cc}、tests/vio_timing_test.cc、cmake/tests.cmake。

**Interfaces:** VioTiming 六字段见设计；Frontend::Process(const SynchronizedUpdate&, LioTiming*, VioTiming*)；VIOManager::ProcessFrame 原四参数加 VioTiming* 重载。

- [x] 添加结构和兼容声明，实现旧入口转发及计时清零；按视觉类型采样 IMU，成功后填写 imu_seconds。
- [x] VIOManager 用可关闭的粗粒度 TicToc 填写五个阶段；两段 map_update 累加，维持原顺序。
- [x] 添加真实跟踪、两种组合模式、空地图/零匹配、结构重用与旧入口数值/图像/地图等价测试；验证相关前端与新 VIO 回归。

## Task 3: 系统关联与接入完成

**Files:** src/core/livo_system.cc、src/sensor/sensor_dispatcher.cc、相关 System/Dispatcher 测试。

**Interfaces:** 任务 2 的三参数 Frontend::Process；六个 vio_* 阶段；三个 *_admission 阶段使用 LogStageTiming(duration, sampled_at)。

- [x] 系统选择正确计时结构，成功视觉更新后在现有更新作用域记录阶段；验证 kind=vio、同一非零编号及默认关闭。
- [x] 分发器只计正常返回的测量回调，记录真实结束时刻；覆盖三传感器、false、异常、空队列和背压，保留旧计数语义。
- [x] 运行前端、VIO、计时、同步器、IMU、系统、分发器、处理循环与工具回归。

## Task 4: 双 ROS、回放与热点分析

**Files:** 本轮回放/分析脚本、docs/engineering-roadmap.md、本计划。

**Interfaces:** 复用 tools.mapping_log 的原始样本/更新接口，复用严格输出比较；新增 admission FIFO 配对和按成功 VIO 更新分析，不按日志输出时刻推导。

- [x] Noetic 与 Humble 构建相关目标和公共头，SDK 验证旧接口兼容。
- [x] 新版开启/关闭分别回放完整 Retail 与 CBD 前 119 秒，核对旧输出与新开关输出、迭代可观测范围、输入和归档；计时完整零丢失。
- [x] 验证六阶段各对应成功 VIO，三传感器接入逐条匹配；保存接入端点和分布，分析最慢约 1% VIO 更新的阶段占比。
- [x] 使用普通前端日志与资源 CSV 比较新增诊断的影响，记录有限配对及计时范围限制，给出下一处优化建议。
- [x] 独立审查，完成源码/库身份核验、临时构建和负载清理、结果归档与本地提交。

## 实现与回归

六字段 `VioTiming` 由算法填写，系统仅对成功 VIO 记录并关联现有更新编号。新增重载保留旧 `Frontend`、`VIOManager` 调用入口；符号检查确认旧四个公开处理符号仍在，新增两个计时重载。地图更新的两段耗时相加，可视化和原有运算顺序保持一致。

接入完成阶段位于分发器队列锁外，开始于测量回调之前、结束于正常返回之后。false 返回仍有完成样本并保留拒绝计数；异常、未分发及默认关闭路径遵循设计。三个完成端点由采样时刻保存，分析不依赖延后生成的日志时间或跨线程记录顺序。

成功 VIO 阶段回归在旧实现的 4 次视觉更新中找到零条所需记录，按预期失败；三传感器接入及拒绝回归也因缺少完成样本失败。实施后均通过。四个专门 VIO 测试覆盖两种组合模式的真实匹配/协方差更新、精确状态/图像/视觉地图比较、绘图、空输入和零匹配。测试的调试文件名与图像数量假设经原代码核对后修正：绘图会产生逐点图像和三个汇总图，不只三个。

Noetic 13 组、Humble 14 组相关 CTest 全部通过，后者额外包含 ROS2 节点测试；两端公共头独立编译通过。独立 catkin SDK 消费者用导出库运行 LO/LIO/VIO，旧入口编译链接通过。首次消费者配置遗漏本机 glog 目录，补齐与主工程一致的 glog/Sophus/GTSAM 路径后成功；失败与成功日志均保留。

分析辅助脚本 7 项合成回归通过，包括更新归属、按实际端点 FIFO 配对、缺失/错误时序，以及 20 ns 阶段求和和 2 ns 配对误差边界。正式 Python 工具共 191 项，1 项跳过，其余通过。VIO 阶段的时间字段代表处理后记录时刻，只有显式传入的接入端点用于完成时间重建。

## 验证发现的既有测试问题

Humble 首次回归中，既有 `PostPublicationFailureIsCommittedAndTerminal` 故障注入未稳定生效。原测试固定创建 `.pending-1.yml`，但实际接受的异步查询编号可能更大；20 次复测为 18 次通过、2 次缺少预期错误。改为对真实待确认报告的任务编号注入后，原先 `completed==1` 的另一固定值假设暴露，20 次中 4 次因实际完成数为 2 失败。

只修改测试：在发布确认屏障期间，通过测试 peer 对实际已接受查询的临时写入路径制造相同文件系统错误，并在发布回调记录完成数，断言终止错误之后该计数保持。仍要求接受数与提交版本为 1、归档不完整及重复操作保持同一终止错误。位姿图生产逻辑未变。独立并发审查通过；最终该测试在两端各重复 20 次全部通过，再运行两端 13 / 14 组回归均通过。

## 正式回放与 VIO 热点

原速运行四轮，顺序为 Retail 开启、关闭，CBD 关闭、开启。Retail 使用完整约 135 秒数据（请求 136 秒），CBD 使用前 119 秒；CPU 与线程预算遵循全局约束。回放期间没有编译或其他测试。旧参考使用此前已核验的 `fa1aa56` 生产程序结果，其源码与旧库快照身份一致。

Retail 各轮收齐 LiDAR / IMU / 图像 1,355 / 27,447 / 1,355 条，完成 LIO / VIO 1,352 / 1,351 次；CBD 对应输入 1,187 / 23,988 / 1,187 条，更新 1,184 / 1,183 次。新旧版本与新开关模式的输入、更新顺序、滤波状态、轨迹、关键帧内容摘要、回环约束和最终位姿逐项一致。开启模式逐帧迭代序列与旧参考一致；关闭模式没有迭代记录，不作该项可观测性声明。

新版开启分别完整保存 164,168 / 142,812 条记录，零丢失，均小于 262,144 上限。六个 VIO 阶段各自的数量严格等于成功 VIO 更新数，并关联到正确的非零编号。关闭模式没有阶段记录。三路接入记录逐条匹配输入，共完成 30,157 / 26,362 个 FIFO 区间重建，入队时刻重建误差均为 0 ns。

VIO 整体按 `Frontend::Process` 排序，取最慢的向上取整 1%，Retail 为 14 帧、CBD 为 12 帧。下表占比由同一批慢帧的各阶段累计时间除以前端累计时间计算，不对各阶段的 P99 作比例。

| 数据 | VIO 前端 P95 / P99 (ms) | 状态估计 | 地图检索 | 地图更新 | 图像准备 | 可视化 | IMU | 未覆盖 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Retail | 7.228 / 7.946 | 44.97% | 33.91% | 10.66% | 9.52% | 0.84% | 0.026% | 0.068% |
| CBD | 8.396 / 8.912 | 48.27% | 35.35% | 9.31% | 6.13% | 0.86% | 0.025% | 0.061% |

两份数据的视觉慢帧都以 `ComputeJacobianAndUpdateEkf` 为最大阶段，其次是视觉地图检索，二者合计约 79% / 84%。下一步优先在状态估计内部区分残差/雅可比构建和求解，再选择一项有依据的局部优化。当前粗粒度结果尚不足以认定某个具体循环或矩阵表达式应改写。

## 接入区间

下表均为开启模式 P99，单位毫秒。入队至完成直接取匹配端点，不由各阶段 P99 相加。记录/分发间隔包含队列排队样本写入和回调前的准备；回调包含既有 LiDAR 预处理，不能再重复累加该子阶段。

| 数据 | 传感器 | 队列排队 | 记录/分发间隔 | 接入回调 | 入队至完成 |
| --- | --- | ---: | ---: | ---: | ---: |
| Retail | LiDAR | 0.119 | 0.00493 | 0.450 | 0.532 |
| Retail | IMU | 13.560 | 0.00318 | 0.00272 | 13.560 |
| Retail | 图像 | 13.989 | 0.00320 | 0.00414 | 13.991 |
| CBD | LiDAR | 0.111 | 0.00454 | 0.466 | 0.518 |
| CBD | IMU | 7.992 | 0.00329 | 0.00294 | 7.993 |
| CBD | 图像 | 18.374 | 0.00283 | 0.00357 | 18.377 |

本轮 IMU 和图像的接入回调与记录/分发间隔远小于其排队 P99，观测到的交付尾延迟主要表现为回调之前的队列等待。该结论限于当前回放和墙钟区间，不把等待解释为 CPU 消耗，也不覆盖入队前的 ROS 转换、异常回调完成或后续同步就绪时间。

## 诊断影响与边界

普通前端日志在开关模式都存在，以下 LIO / VIO 为其 P99，均包含首次成功更新。CPU 为资源 CSV 的回放采样窗口内累计时间差，RSS 为进程峰值采样，退出为收尾墙钟时间。

| 数据 | 模式 | LIO 前端 (ms) | VIO 前端 (ms) | 回放 CPU (s) | RSS (MiB) | 退出 (s) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Retail | 开启 | 16.899 | 7.946 | 70.32 | 887.73 | 0.885 |
| Retail | 关闭 | 16.994 | 8.622 | 70.63 | 864.40 | 0.567 |
| CBD | 关闭 | 22.205 | 8.916 | 70.30 | 819.83 | 0.634 |
| CBD | 开启 | 21.270 | 8.912 | 70.38 | 834.13 | 1.003 |

Retail 资源窗口均约 136.91 秒，CBD 约 120.05–120.06 秒。单次配对没有显示统一的前端或 CPU 增量，不能推导新增计时使算法提速或没有成本。开启模式的采样 RSS 分别高约 23.34 / 14.30 MiB，退出高约 0.318 / 0.370 秒。缓存与集中导出的代价继续保留，长诊断仍可能耗尽有界容量。

## 复现与证据

`validation/vio-admission-timing/run-matrix.sh` 使用独立源码/库快照，固定 CPU、线程与回放顺序。`run-replay.sh` 检查正常退出、采集完整性及回环归档，保存关键帧内容摘要后清理帧负载。已有输出不会覆盖。`summarize-formal.py` 复用正式解析器及严格行为比较，`analyze-replays.py` 按更新编号与真实接入端点分析。

```bash
bash validation/vio-admission-timing/run-matrix.sh
PYTHONDONTWRITEBYTECODE=1 python3 validation/vio-admission-timing/test_analyze_replays.py
PYTHONDONTWRITEBYTECODE=1 python3 validation/vio-admission-timing/summarize-formal.py
```

复现需先准备选定版本的独立运行源码与构建，保存本机程序和库的摘要。当前目录中的脚本、快照清单和证据属于本机验证资料；换电脑重建时重新记录摘要，不能沿用本机二进制 SHA256。

`formal-comparison.json` 保存四轮结果与旧参考的对照、阶段分布和慢帧编号；每轮 `mapping.log` 保留原始采样，接入端点可重新逐条配对。`noetic-final-tests.log`、`humble-final-tests.log`、`final-helper-tests.log`、`final-python-tests.log` 保存回归，SDK、公开符号、两端源代码/库身份和故障注入的失败/通过证据一并归档。

最终独立审查从原始日志重算阶段、FIFO 与慢帧占比，核对状态/轨迹文件、内容摘要、回环归档和最终位姿，未发现遗留实质问题。身份审计确认旧/新各 302 项生产源码清单与 22 个程序/库匹配，Humble 的 651 个代码/测试文件与 16 个二进制匹配。四个旧公开处理入口保留，新增两个重载。`final-identity-audit.json` 保存核验范围与结果，`sdk-evidence/` 保存 27 份小型证据。

收尾清理仅覆盖本轮本机运行快照、SDK 临时构建、源代码传输归档和容器试验目录；帧负载已在各次检查后移除。原始 bag、主工作区 build/devel、回放日志、滤波/轨迹、关键帧摘要、回环和位姿证据保留。Humble 恢复为本轮开始前的停止状态。`cleanup.json` 和 `final-validation-audit.json` 记录实际路径和最终验收，生产实现、测试与文档在当前开发分支本地提交。
