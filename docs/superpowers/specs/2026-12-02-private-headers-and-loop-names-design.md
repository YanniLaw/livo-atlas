# 模块头文件与回环命名

## 目录边界

每个模块只在两个位置查找。头文件统一位于 `include/livo_atlas/<模块>/`，实现统一位于 `src/<模块>/`。例如，异步位姿图的声明是 `include/livo_atlas/pose_graph/pose_graph.h`，实现是 `src/pose_graph/pose_graph.cc`。项目内统一使用 `"livo_atlas/<模块>/<文件>.h"` 引用。现有 Livox 兼容命名空间保留原路径。

Google 的保护宏示例使用 `src/bar/baz.h`。双目录布局是本包为方便源码导航采用的约定，宏名从逻辑模块路径生成，例如 `LIVO_ATLAS_APP_GAUSSIAN_VIEW_BRIDGE_H_`。[Google C++ Style Guide](https://google.github.io/styleguide/cppguide.html#The__define_Guard)

将原先 50 个实现头与所属模块的其他声明放在一起。构建树内可以看到这些声明，供本项目和白盒测试使用。CMake 明确列出普通 SDK 随安装提供的头文件，以同一份清单生成普通公共头的独立编译检查。Noetic、Humble 的消息及适配头沿用各自安装规则。安装后的包维持此次整理前的 SDK 边界。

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
