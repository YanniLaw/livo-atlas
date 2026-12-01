# 实现头文件与回环命名

## 目录边界

包的 `src/<模块>/` 放实现，`private/<模块>/` 放包内头文件，`include/livo_atlas/<模块>/` 放安装给使用者的接口。三个目录使用相同的模块名。实现可以直接包含 `"pose_graph/pose_graph.h"`，对应的私有声明在 `private/pose_graph/pose_graph.h`。外部消费者通过 `"livo_atlas/..."` 引用 SDK。现有 Livox 兼容头沿用原安装路径。

这是本包的布局约定。Google 指南要求头文件自包含、保护宏能区分路径，且示例本身使用 `src/bar/baz.h`。保护宏继续按逻辑模块路径命名，例如 `LIVO_ATLAS_APP_GAUSSIAN_VIEW_BRIDGE_H_`。[Google C++ Style Guide](https://google.github.io/styleguide/cppguide.html#The__define_Guard)

50 个实现头整体平移。只有需要它们的构建目标和白盒测试使用私有搜索路径。安装、导出接口以及公共头的独立编译检查继续以公开目录为边界。回放工具的源码指纹和当前开发文档需要覆盖新位置。

## 从子地图封口到接收回环结果

| 原名 | 新名 | 名字表达的事实 |
| --- | --- | --- |
| `RecordMembership`、`QueueQuery` | `UpdateLoopSubmaps`、`QueueLoopQuery` | 更新回环使用的子地图，封口时安排查询 |
| `pending_query_id_`、`active_query_id_` | `pending_submap_id_`、`active_submap_id_` | 保存待查询和正在查询的子地图编号，任务序号独立分配 |
| `CurrentInput`、`PrepareLoopTask` | `BuildLoopInput`、`PrepareLoopQuery` | 构造当前位姿与子地图快照，校验输入并选择候选 |
| `payload`、`MergeBatch` | `result`、`FinishBatch` | 查询结果跨阶段传递，批末收集错误并释放几何缓存 |
| `Intersects`、`Distance` | `ShareKeyframes`、`SubmapIdDistance` | 判断关键帧成员重叠，计算编号间隔 |
| `Sigma`、`ApplyBackendCommit` | `IsValidNoiseSigma`、`ApplyArchiveCommit` | 校验噪声标准差，向系统应用一次归档提交 |

回环配置、结果存储和候选错误使用与实际类型匹配的名称。串行工作队列的三个生产点均返回相同的标志，执行端丢弃它。把队列回调签名简化为 `void()`，保留 FIFO、线程池、回环优化的触发点和通知顺序。系统公开的 `HandleBackendReady()` 同时交付提交和异常，继续表达这个完整契约。
