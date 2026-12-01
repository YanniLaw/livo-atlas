# 由 PoseGraph 承担异步后端

> 本文记录提交 `84c5189` 的库边界。其中面向旧 SDK 的手动回环交付在后续版本移除。[自动交付设计](2026-12-02-automatic-loop-delivery-design.md)

本次决定取代上一版目录方案中保留 `include/livo_atlas/backend/` 的约定。该目录中的五个文件仅转发声明。删除这些文件，全新安装的 SDK 直接按职责提供公开头。

| 原头文件（位于 `livo_atlas/backend/`） | 新路径（相对于 `livo_atlas/`） |
| --- | --- |
| `loop_closure.h` | `loop_closure/loop_search.h`、`loop_closure/loop_registration.h` |
| `loop_admission.h` | `loop_closure/loop_admission.h` |
| `loop_task.h` | 任务数据在 `loop_closure/loop_task.h`，执行接口在 `loop_closure/loop_closure.h` |
| `loop_worker.h` | `pose_graph/loop_worker.h` |
| `pose_graph.h` | 旧同步求解类在 `optimization/pose_graph.h`，新求解调用可直接使用 `optimization/optimizer.h` |

## 所有权与链接方向

每个 `LivoSystem` 会话从前端估计结果中选出关键帧，通过 `AddKeyframe()` 交给它持有的 `pose_graph::PoseGraph`。位姿图的线程池运行回环查询、几何验证与优化试算，串行工作队列接纳约束并提交位姿。处理线程收到就绪通知后交付结果。将这套现有实现编入独立的 `livo_atlas::pose_graph`，使链接方向与运行职责一致。

- `core → pose_graph`。系统生命周期和显式操作系统的 SDK 接口 `LoopBackend` 位于 core 链接边界。SDK 用户通过 `LivoSystem` 管理整个 SLAM 会话。
- `pose_graph → loop_admission → loop_closure / optimization`。几何检索及配准、回环准入、GTSAM 求解均可单独使用。位姿图的线程池、归档、回环查询和串行提交位于 pose_graph 库，避免同一符号被编进两份生产库。
- 普通 CMake 与 Humble 导出相同规范目标。原有 SDK 的 CMake 链接名继续解析，catkin 按依赖顺序导出物理库。原 `core/loop_backend.h` 的调用方继续从规范头获得声明。旧 `backend/` include 的使用方需要修改并重编。
- ROS 配置继续使用 `config/backend.yaml`。本次变更沿用已有线程数、准入策略、求解方法和数据格式。文档记录干净安装前缀的使用方法。

[实施计划](../plans/2026-12-02-pose-graph-backend.md)
