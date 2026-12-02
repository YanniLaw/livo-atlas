# 地图发布配置改名与发布链路命名审查

## 实施计划

1. 将公开声明改为 `MapPublisherOptions map_publisher;`，同步维护头文件、参数读取与校验、ROS1/ROS2、测试目标和安装清单。已有 YAML 继续使用 `global_output.*`。
2. 更新 SDK 迁移说明。在 Noetic 与 Humble 编译节点，运行配置、地图发布相关测试，检查安装后的外部 C++ 调用。
3. 从节点跟踪几何地图、轨迹和高斯结果的处理流程，列出类名、内部数据和成员的建议及原因。由维护者审阅这些建议后决定具体命名。

## 命名审查（待决定）

两轮候选名称、调用处的含义和迁移顺序汇总在[框架命名综合审阅稿](../../naming-audit.md)。本节记录第一轮发布链路的审查依据。

读 `LivoNode` 时，最容易误判的是谁生成数据、谁发布消息。几何地图与轨迹的处理线程接收已提交的子图或位姿更新。节点调用 `Poll()` 时，两者按发布频率和线程空闲情况固定本次构建所需的关键帧读取视图。后台线程构建快照，调用者提供的回调再把快照交给 ROS 发布器。高斯的处理线程拿到的则是联合渲染结果及其状态。它合并更新、校验快照、限频触发回调，状态切换可以及时通知显示端。[节点接线](../../../src/app/livo_node.cc) · [高斯接线](../../../src/app/gaussian_mapping.cc)

| 当前类 | 建议名称 | 读调用处时应能识别的职责 |
| --- | --- | --- |
| `GeometryMapOutput` | `GeometryMapWorker` | 保存最新位姿与子图成员变化，在后台调用 `GeometryMapBuilder::Build()`，交付可显示的几何地图快照。 |
| `TrajectoryOutput` | `KeyframeTrajectoryWorker` | 在后台补齐关键帧时间戳，根据位姿快照生成关键帧轨迹。加上 `Keyframe` 能与前端高频里程计轨迹区分。 |
| `GaussianRenderOutput` | `GaussianRenderDispatcher` | 接收 `GetRenderSnapshot()` 的结果，保留最新待发项并在 CPU 线程上回调。就绪图像、失效和停止都经过这条路径。项目中的 `GetLatestPreview()` 专指另一条单子图预览链路。 |

沿用 `GeometryMapSnapshot`、`TrajectorySnapshot`、`GaussianRenderSnapshot` 表示可交付的数据。ROS 两端已有 `GeometryMapPublisher`、`KeyframeTrajectoryPublisher`、`GaussianRenderPublisher`，它们负责构造并发布 ROS 消息。节点成员建议相应命名为 `geometry_map_worker_`、`trajectory_worker_`，高斯接线中的 `publication_` 和 `publisher_` 分别建议使用 `render_dispatcher_` 和 `render_publisher_`。[几何地图线程](../../../include/livo_atlas/core/geometry_map_worker.h) · [轨迹线程](../../../include/livo_atlas/core/keyframe_trajectory_worker.h) · [渲染分发线程](../../../include/livo_atlas/gaussian/gaussian_render_dispatcher.h)

### 优先整理的数据结构与成员

| 位置和现名 | 建议名称 | 依据 |
| --- | --- | --- |
| 地图、轨迹中的 `Observed` 和 `Task` | `PendingUpdate` 和 `BuildJob` | 前者保存版本信息、可选位姿与接收时间，可能被更新替换。后者是交给线程的一次任务，就绪任务带固定的关键帧读取视图。 |
| 构建任务中的 `source`、`groups`、`view` | `update`、`submaps`、`keyframe_view` | 构建调用读作 `builder_->Build(job.submaps, job.update.poses)`。只有几何地图任务携带子图。 |
| 地图与轨迹的 `Poll()` | `SchedulePendingBuild()` | 方法检查时间和忙闲，满足条件才唤醒工作线程。 |
| 三个类的 `Consumer` | 地图和轨迹用 `SnapshotCallback`，高斯用 `PublishCallback` | 前两者交付快照；高斯用布尔返回值统计本地发布是否完成。统计中的 `published` 并不代表订阅端已经收到消息。 |
| 几何地图统计中的 `s.geometry.geometry.cloud_reads` | `stats.builder.cache.cloud_reads` | 第一层实际是 `GeometryMapBuilderStats`，第二层是 `GeometryCacheStats`。对应日志键继续使用 `cloud_reads`。 |
| 高斯分发中的 `latest_`、`pending_` | `last_snapshot_header_`、`pending_snapshot_` | 前者只保留用于去重的元数据，后者可持有等待发送的 RGB 图像。 |

若采用上述线程类名，建议将它们各自消费的 `GeometryMapOutputOptions` 和 `TrajectoryOutputOptions` 对应改为 `GeometryMapWorkerOptions` 和 `KeyframeTrajectoryWorkerOptions`。读取参数仍可直接写作 `config.map_publisher.geometry.max_frequency_hz` 和 `config.map_publisher.trajectory.max_keyframes`。现有的 `GaussianRenderOptions gaussian_render` 已经明确指定。

另有一处涉及坐标正确性的命名值得优先留意。`KeyframePose::map_from_body` 在位姿版本为零时实际存放 `odom_from_body`。读取位姿时建议使用已有的 `parent_from_body()`，以快照的 `parent_frame` 判断坐标系。若要迁移公开字段，需另行核对 SDK 的直接访问和写入处。[位姿定义](../../../include/livo_atlas/mapping/pose_snapshot.h)

## 本次配置改名验证

- 对照 `a4e7198`，22 组有效配置和 19 组非法配置的结果一致，覆盖 206 个参数键和 206 个结果字段。
- Noetic 构建节点，配置测试和 50 个 rostest 用例通过。回放 `Retail_Street.bag` 的前 20 秒，节点收到 4,056 条 IMU、200 帧雷达和 200 帧图像，发布 197 个地图系位姿和 16 条关键帧轨迹，正常退出。
- Humble 完成构建与安装，6 个 CTest 项通过。外部工程直接包含 `livo_atlas/core/map_publisher_options.h`，通过 `config.map_publisher` 从现有 YAML 读到自定义地图坐标系。
