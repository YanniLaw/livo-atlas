# SLAM 同步、几何读取与运行状态设计

## 范围

以 `025183a` 为行为基线。先完成待交付 VIO、几何读取隔离、ROS 子地图目录和分块查询，并在运行中报告同步和后端状态。长程地图和回环召回从受控预算试验及有标注的重访对照开始。现有 C++ 地图读入口由 `OpenMap()`、`CaptureMapView()` 和 `MapReader` 组成。[地图视图首版设计](2026-12-08-map-view-design.md) · [原速回放记录](../plans/2026-12-08-map-view.md)

所有阶段只涉及 `livo_atlas` 包。代码使用 C++17、Google C++ 风格和 GLOG，函数定义之间空一行。SDK 使用普通 C++ 类型。Noetic 与 Humble 共用消息定义、查询调度和状态转换。运行时开关放在 `config/backend.yaml`。

## 1　完成同一帧的视觉更新

`SensorSynchronizer` 仍按现有图像曝光时间、LiDAR 覆盖和 IMU 覆盖生成 LIVO 的 LIO 更新。该更新已经交付后，同一张图像的 VIO 只读取队首图像和其曝光时间。将这一分支移到 LiDAR 和 IMU 队列的通用就绪检查之前。复用已有的 `last_update_` 状态。交付一次 VIO 后恢复下一次 LIO 的原就绪条件。[现有同步逻辑](../../../src/sensor/synchronizer.cc#L90)

`LivoSystem::DrainSensors()` 沿用正常的同步入口。因此 EOF 或正常停止时，已配对但尚待交付的 VIO 进入排空流程。ROS 节点在 `Finish()` 前调用排空。直接使用 SDK `Add*()` 输入、需要接收最后更新的调用方也在 `Finish()` 前显式排空。缺少覆盖的下一张图像仍等待相应观测。LO、LIO 的就绪条件和已有输入接纳顺序按原行为验收。涉及视觉变化时按实际交付时间、类型和图像对照，记录从哪一帧开始出现预期差异。[排空入口](../../../src/core/livo_system.cc#L263) · [既有边界用例](../../../tests/frontend/synchronizer_test.cc#L257)

## 2　从提交中移出派生几何计算

`LivoSystem` 按 `OnlineSubmapDelta::revisions` 维护已交付成员，使用 `committed_submaps_` 替换同义的独立块数。按 ID 覆盖已有成员或在末端追加。应用工作依旧由系统所有者串行执行。一次提交写入关键帧读取前缀、成员修订、位姿前沿和全局修正，随后通知观察者并确认。确认前的几何工作仅涉及这些元数据。[当前提交路径](../../../src/core/livo_system.cc#L832)

`CaptureMapView()` 从已提交成员、`GetKeyframeReadView()` 和 `GetPoseSnapshot()` 取得同一前缀。启用在线关键帧与在线子地图即可捕获，包括首帧前的空视图。会话已挂起的终止异常继续按现有顺序报告。原始文件及其路径在读取期间保持可用。位姿物化和成员复制仍发生在捕获时，因此 ROS 目录按限频捕获。[公开视图类型](../../../include/livo_atlas/core/map_view.h)

为已有 SDK 消费者保留 `GetGeometrySubmap(id)`、`GetGeometryStats()` 和 `submaps.geometry.enabled`。这个入口先检查请求 ID，再用布尔标志判断几何缓存是否落后。落后时以完整成员和位姿调用 `GeometryMapper::Update()`，传入元数据而省略 `new_keyframe`。元数据刷新成功即清除标志，随后按块读取。仅封口也会推进成员修订并置标志。统计量记录这个串行读取者的实际工作。读云失败和几何预算不足传给调用者，已提交状态和下一次前端更新仍可用。归档写入失败仍按会话异常处理。几何发布 worker 按自己的频率与预算生产整图，查询使用独立的按块读取者。[缓存更新规则](../../../src/mapping/geometry_mapper.cc#L180) · [两种几何入口](../../geometry-submaps.md#普通-c-查询)

```mermaid
flowchart LR
    P[PoseGraph 提交] --> O[LivoSystem 应用位姿与成员]
    O --> A[确认提交并继续处理输入]
    O --> V[LivoNode 按需捕获固定 MapView]
    V --> L[ROS 子地图目录]
    V --> R[后台 MapReader 按块读取]
    R --> Q[ROS 查询取回结果]
```

## 3　ROS 子地图目录与按块请求

`global_output.enabled` 和 `global_output.submaps.enabled` 同时启用时，`LivoNode` 提供相对话题 `submap_list` 和服务 `submap_query`。启动时验证已启用在线关键帧与在线子地图，且 `submaps.max_keyframes <= kMaxGeometryKeyframes`，当前上限为 64。只开启 ROS 分块查询时也读取 `submaps.geometry.*` 表示参数。`submaps.geometry.enabled` 继续控制 SDK 的串行几何读取入口。普通 C++ `CaptureMapView()` 可列出较大的合法在线子地图，现有 `MapReader` 在构造时报告成员超过几何上限。Noetic 目录使用 latch、队列 1，Humble 使用 reliable、transient local、depth 1。[现有成员限制](../../../src/mapping/geometry_mapper.cc#L180) · [Cartographer 的目录与查询职责](https://google-cartographer-ros.readthedocs.io/en/latest/ros_api.html#services)

目录在应用提交后的所有者线程生成。第一个目录可以为空。有新成员、封口或位姿前沿时置为待发布，最多每秒捕获并发布一次。长时间无提交时沿用上一次目录。目录包含 `producer_id`、`view_id`、`pose_version`、`frame_count`、父坐标系及各块的编号、成员修订、首个主关键帧、主成员数、活动或封口状态、`parent_from_submap`。`producer_id` 按现有输出的 32 位小写十六进制生成规则每次启动分配，`view_id` 在该发布者内从 1 递增。节点重启和同一位姿版本内追加关键帧都能得到明确的查询身份。

服务使用 `producer_id`、`view_id` 和 `submap_id` 接收请求。发布端保留最近两个目录对应的 `MapView` 及捕获时间。按视图身份、块编号、同键已完成结果、同键在途、其他在途请求的顺序匹配，均未命中时登记新任务。后台只接受一个在途读取并保留一个最近完成结果，处理另一块时仍可读取已完成结果。查询线程复用所绑定视图内的 `MapReader` 和缓存。目录连续替换两次时，耗时读取也可能过期。在途任务读完后重新检查视图保留状态，已释放的视图丢弃结果。ROS 回调只查状态、登记任务或取得已经打包的结果引用，复制响应数据在锁外进行。点云读取、体素构建和点字段编码都在工作线程执行。

| 状态 | 值 | 语义 |
| --- | --- | --- |
| `PENDING` | 0 | 该块已登记或正在生成，客户端稍后查询同一身份 |
| `READY` | 1 | 已取得请求视图中的成员、变换和块局部点云 |
| `BUSY` | 2 | 另一个块正在生成，客户端稍后发起请求 |
| `EXPIRED` | 3 | 发布者或视图无效，客户端读取最新目录 |
| `NOT_FOUND` | 4 | 所请求视图有效，但目录无此块 |
| `ERROR` | 5 | 该块读取、构建或编码失败，可继续查询其他块 |

响应重复请求身份。`READY` 附带 `pose_version`、`frame_count`、`parent_frame`、`SubmapEntry` 和 `sensor_msgs/PointCloud2`。点云以首个主关键帧的机体坐标表示，`cloud.header.frame_id` 用 `submap_<id>`，该名称与请求身份一起解释。父坐标系使用版本 0 的 `camera_init` 或正版本的 `global_output.map_frame`，通过 `parent_from_submap` 变换。目录头和同一视图生成的点云沿用捕获时的 ROS 时间戳，共用读取者以整数纳秒保留该值。点云使用每点 16 字节的小端 `float32` XYZI。构造 `MapReader` 前将该读取者的 `max_voxels_per_submap` 取配置值和 100,000 中的较小值。成员合法但超过点云或体素预算的块仍出现在目录，其查询报告 `ERROR`，响应仅提供状态。完整体素来源和协方差由 C++ `MapReader` 提供。[坐标约定](../../geometry-submaps.md#坐标与来源) · [共用 XYZI 编码](../../../include/livo_atlas/ros_common/geometry_messages.h)

停止时关闭服务接入，在执行器回调退出后回收读取者。等待在途读取完成期间，保留其 `MapView` 引用和原始文件。运行中的最后一次目录由当时已交付的前沿决定，停机后的最终地图由封口档案读回。

## 4　运行状态

`diagnostics.publish_status` 控制相对话题 `slam_status`，默认 `false`。使用 `diagnostic_msgs/DiagnosticArray`，节点存活时最多每秒汇报一次。仅启用状态或子地图目录时也接入已有的单调时钟输出轮询。由处理线程读取轻量 `SlamStatus` 快照，ROS 层只转换和发布。同步等待项分别为 `none`、`lidar`、`imu`、`image`、`lidar_coverage`、`imu_coverage`。启动后首条输入前为 `lidar`，之后由同步器的实际判断更新。`detecting`、`optimizing` 表示配置的后端模式，另外报告 `disabled`、`budget_reached`、`failed`。普通同步等待保留正常级别，触及回环预算为警告，状态快照已有终止错误时为错误。导致进程立即退出的异常由 GLOG 和归档摘要记录。

状态带 `pending_keyframes`、`oldest_backend_wait_ms`、`pose_version`、`frame_count`。`pending_keyframes` 沿用已接纳、尚未向所有者发布的关键帧数，包含正在写入的关键帧。队列等待取仍在 FIFO 排队的最老工作项，空队列为 0，使用独立于阶段计时开关的单调入队时刻。位姿版本和覆盖帧数取所有者已经应用的前沿。无在线子地图时两字段取 0。预算状态通过后端的实际停止标志交付，单次查询受限继续计入现有统计。[现有工作队列](../../../src/pose_graph/pose_graph.cc#L160) · [回环预算与归档](../../online-loop-backend.md#前沿预算和原始结果)

## 5　长程资源与回环召回的后续决策

当前默认超出 5,000 个关键帧或达到 200 条接纳回环后停止新查询。首先在同一输入上以更低预算分别触发两条路径，检查在线状态、后续前端更新和正常封口。然后对照默认设置与 Avia 局部体素滑窗，记录地图体素数、RSS、磁盘增量、队列等待和 LIO/VIO 延迟。短包与人工降低预算用于确认工程边界。实际长期常驻和轨迹精度用连续长数据验收。冻结地图、后端活跃图和原始归档各自定义驻留预算后再引入逐段修剪。[默认回环预算](../../../config/backend.yaml#L72) · [Avia 滑窗](../../../config/avia.yaml#L65)

选择同一归档中的已知重访对，先保存人工标注或对应真值。按实际派发前缀记录位姿版本、锚点距离、候选是否入选、配准和接纳结果。状态至少区分未调度、被阈值筛掉、配准拒绝、试算或接纳拒绝和已接纳。只有当标注显示半径筛选造成可重复漏检时，才设计独立的候选召回方案。Retail 与 CBD 的现有回环结果用于行为复核。加载冻结地图定位和同会话续建沿已有检查点设计继续分阶段处理。[候选筛选](../../../src/loop_closure/loop_search.cc#L64) · [地图复用阶段](2026-12-08-map-view-design.md#分阶段交付) · [停机检查点](../plans/2026-11-30-slam-checkpoint-readback.md#计划停机时的检查点)

## 方案取舍

- 同步按每阶段实际需要的数据推进，使用现有 FIFO 的入队行为和曝光时间作为基准。也可以统一做跨传感器重排，后者需要单独定义时标和等待窗口，超出本次待交付 VIO 的问题范围。
- 单块请求采用带状态的 ROS 服务与后台读取协作。同步读取服务的客户端更简单，但耗时查询会占用 ROS 回调线程。请求和回执话题也可异步交付，需要客户端另行维护请求生命周期。
- 几何隔离保留串行 SDK 入口的签名，已有地图消费者仍可逐步迁移到固定 `MapView`。本阶段有意将几何故障归到查询侧，并把 SDK 的几何统计定义为按需读取产生的统计。

实施顺序与验收命令见[实施计划](../plans/2026-12-09-slam-reliability.md)。
