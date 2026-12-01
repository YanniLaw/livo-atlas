# 回环、求解器与异步位姿图的目录设计

> 此方案记录提交 `322b0ae` 的目录布局。后续版本移除了 `backend/` 转发头，并将异步位姿图编为独立库。[现行设计](2026-12-02-pose-graph-backend-design.md)

基线为 `60872cb`。包内按职责导航，已发布的 C++ SDK 头路径和链接目标继续可用。此次迁移只涉及 `livo-atlas`。

## 模块与入口

以下路径相对于 `include/livo_atlas/`。每个公开类型只有一处定义。

| 现有入口 | 新代码使用的入口 | 职责 |
| --- | --- | --- |
| `backend/loop_closure.h` | `loop_closure/loop_search.h`、`loop_closure/loop_registration.h` | 检索候选、验证几何与报告质量 |
| `backend/loop_task.h` | `loop_closure/loop_task.h`、`loop_closure/loop_closure.h` | 前者定义任务和结果，后者声明执行任务的 `LoopClosure` 和 `RunLoopTask()` |
| `backend/loop_admission.h` | `loop_closure/loop_admission.h` | 管理准入选项、试算结果和提案 |
| `backend/loop_worker.h` | `pose_graph/loop_worker.h` | 调度和收取回环任务 |
| `core/loop_backend.h` | `pose_graph/loop_backend.h` | 为显式调用 Observe、Poll 和 Finish 的 SDK 调用方提供入口 |
| `backend/pose_graph.h` | `optimization/pose_graph.h` | 旧版 `livo_atlas::PoseGraph` 求解接口委托给 `optimization/optimizer.h` 中的 `Optimizer` |

`src/loop_closure/loop_closure.cc` 实现任务执行接口，候选检索进入 `loop_search.cc`。准入阶段的私有声明放入 `src/loop_closure/loop_admission_stages.h`，采用与公开头不同的路径和保护宏。系统运行时使用的 `livo_atlas::pose_graph::PoseGraph` 仍是私有实现，生命周期由 `LivoSystem` 管理。

## SDK 与构建边界

旧路径保留小型转发头，继续提供各旧入口原来能看到的求解、几何和任务类型。库内调用方显式包含所用声明的规范头。保留类名、命名空间、函数签名、对象布局和导出目标，包括下游正在使用的 `livo_atlas::backend`、`livo_atlas::loop_closure` 及 `livo_atlas::online_backend`。CMake 按原有库归属编译迁移后的源文件，尤其是检索函数属于几何回环库，执行任务的函数属于核心库。

测试按被测模块归档。独立安装消费者同时覆盖规范路径和旧 SDK 用法。应用装配与 ROS 公用实现继续使用私有目录。运行配置、并发模型和数据格式沿用现行行为。

[实施计划](../plans/2026-12-02-slam-module-layout.md)
