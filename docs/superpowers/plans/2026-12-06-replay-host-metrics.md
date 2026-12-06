# 原速回放基准与主机状态实施计划

> For agentic workers. Use superpowers:executing-plans. The user approved inline implementation and a local commit.

**Goal** 冻结同版原速回放基准，将阶段耗时与可用主机状态对齐。

**Architecture** Noetic 回放器的可选旁路采样、现有离线 timing 分析入口和成对报告。

**Tech Stack** Python 3、Linux procfs/sysfs、ROS1 Noetic、既有 GLOG 阶段计时。

**Spec** [设计](../specs/2026-12-06-replay-host-metrics-design.md)。

## 全局约束

- 只修改 livo-atlas 的回放和报告工具、针对性的测试与文档。
- 冻结 `84c5ea9` 的 22 个项目产物。使用原速、CPU `0,2,4,6`、前端 OpenMP 2、后端 4、BLAS 1、默认传感器配置。Retail 136 秒请求窗口，CBD 119 秒。
- 回放期间不进行构建或测试。主机采样每秒至多一次。保留 bag、原生构建与历史证据。

## 审查重点

- 实际亲和性集合、CPU 占用差分和频率单位。
- sysfs 缺失或读取失败不影响数据处理。计数器回退不会形成无效百分比。
- 时间窗边界、前后未覆盖记录、完整阶段计时与历史日志。
- 相同产物与算法输出、采样覆盖率和低频采样绝对开销。

## 任务 1 主机采样和时间对齐

**Files** `tools/host_metrics.py`、`tools/run_baseline.py`、`tools/timing_analysis.py`、`tools/analyze_timing.py` 和针对性 Python 测试。

- [x] 先添加单元回归。用临时 procfs/sysfs 测试两个逻辑 CPU、缺失传感器、占用差分和 1 秒间隔；用带单调时钟的日志测试窗边界及未覆盖事件，验证默认入口。
- [x] 用 `HostMetricsSampler` 接入 Noetic 的 `--host-metrics`，验证现有 `resources.csv` 不变以及可选的 `host-metrics.json` 输出。
- [x] 扩展现有 timing 分析 CLI 的 `--host-metrics PATH`；复用已核验的阶段记录。运行 Python 工具测试和一次短回放。

## 任务 2 同版基准

**Files** 工作区 `validation/replay-host-metrics/` 的冻结清单、运行命令和报告。

- [x] 核对本机 302 个生产文件及 22 个产物与 `84c5ea9` 已验证清单的身份。使用修改后的工具运行原始产物。
- [x] Retail 和 CBD 各两轮原速回放，同版同配置，交换两种 bag 的运行顺序。确认实际映射、完整记录、输入和确定性结果。
- [x] 汇总每轮图像队列和 LIO/VIO 整步 P95/P99 与同版区间。用低频采样判断波动是否和 CPU 状态同时出现，并记录运行中发现的限制。

## 任务 3 收尾

**Files** 本计划、`docs/regression-tools.md` 和 `docs/engineering-roadmap.md`。

- [x] 保存可复用原速命令和本机基准、验证经过，完成独立复核。
- [x] 审计产物和 bag，清理任务临时构建，本地提交。

## 采样验证

五个新增 Python 用例覆盖可选参数、CPU 亲和性、原始频率与温度单位、计数差分、计数器回退、时间边界和缺失读数。用例在加入接口前失败，加入采样和时间对齐后通过。Noetic 的 `regression_tools_test` 共 51 项通过，完整 Python 工具测试 195 项通过、1 项跳过。

Retail 前 20 秒短回放实际加载 21 个冻结项目库，保存 20 个主机样本和 19 个时间窗。图像队列及 LIO/VIO 整步都有实际对齐记录。复现命令见[回放工具说明](../../regression-tools.md#原速回放与主机状态)。

## 同版原速基准

在本机 x86_64 Intel Core i9-13980HX 上依次回放 Retail、CBD、CBD、Retail。每轮均加载相同的 21 个项目库，两份数据的同版重复和存档参考在输入、迭代、轨迹、回环及最终位姿上逐项一致。

| 数据 | 图像排队 P95 / P99（ms） | LIO 整步 P95 / P99（ms） | VIO 整步 P95 / P99（ms） |
| --- | ---: | ---: | ---: |
| Retail | 32.51–32.61 / 36.03–36.47 | 39.06–39.44 / 42.01–43.31 | 21.68–21.84 / 23.59–23.92 |
| CBD | 42.94–43.23 / 48.21–49.32 | 50.22–50.75 / 53.95–54.40 | 25.66–25.68 / 26.97–27.09 |

Retail 每轮 126 个主机样本与 164,168 条完整计时记录，CBD 每轮 111 个主机样本与 142,812 条记录，均零丢失。采样间隔中位数约 1.09 秒，三项延迟指标的对齐覆盖至少 99.4%。全轮分位数包含窗口外样本。四轮各核的频率中位数约为 1.44 至 1.59 GHz，CPU 封装温度中位数为 70 至 71 °C。

CBD 首轮回放约第 80.38 秒处的 11 次 LIO 更新在两轮中使用相同输入与匹配顺序。首轮整步中位数为 16.65 ms，窗口末端的绑核频率读数为 3.13 至 5.18 GHz。相同更新在第二轮中位数为 44.66 ms，对应采样读数为 1.17 至 1.69 GHz。主机快照能标出这类时段。温度和频率为秒级采样点，CPU 占用覆盖对应间隔内的所有任务。这两轮的 P95/P99 区间作为本机该组绑核和观测状态的对照。

工作区 `validation/replay-host-metrics/` 保存 `repeatability.json`、各轮 `host-metrics.json` 与 `host-timing.json`、原始日志、实际库映射以及独立审查。以同一份快照和相同的回放配置复测，比较前核对主机时间窗与阶段对照指标。

冻结产物和两份 bag 校验完成，已清理约 46 MiB 的本轮临时快照。保留主机样本、覆盖率和同版对照所需的回放证据。
