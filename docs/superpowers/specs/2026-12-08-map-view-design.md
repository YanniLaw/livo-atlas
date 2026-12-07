# 地图加载与子地图查询设计

## 目标

让独立进程可以加载一次已封口的 SLAM 地图、列出子地图并按块读取几何。在线运行的 `LivoSystem` 也能提供同样的只读视图，使读取者在关键帧追加或回环提交期间读到彼此一致的成员、位姿和点云。首版的三项验收是 CBD 封口地图跨进程加载、回环提交期间旧查询仍然一致、单块读取失败后前端继续更新。[CBD 冷读记录](../plans/2026-11-30-slam-checkpoint-readback.md)

Cartographer 将地图状态的加载和分块消费作为明确的接口。LIVO Atlas 的 `KeyframeReadView` 已经能固定原始观测前缀，`OnlineSubmapStore` 能重开成员和位姿文件，`GeometryMapper` 能按需重建局部几何。首版选择组合这些实现，将封口档案和在线提交汇合为一个 C++ 读取入口。离线脚本拼接出的跨进程结果已有验证，面向消费者的接口需要把一致性提升为代码约定。单独打包持久快照适合后续有跨会话标识和断电恢复需求时推进。[Cartographer 状态加载](https://github.com/cartographer-project/cartographer/blob/105c034577220268cd28a304a185adbec46b729f/cartographer/mapping/map_builder.cc#L186-L222) · [Cartographer 子地图接口](https://google-cartographer-ros.readthedocs.io/en/latest/ros_api.html#services) · [现有几何读取](../../geometry-submaps.md#普通-c-查询)

## 结构与接口

```mermaid
flowchart LR
    A[封口的关键帧档案] --> B[OpenMap]
    C[LivoSystem 已交付的状态] --> D[CaptureMapView]
    B --> E[固定的 MapView]
    D --> E
    E --> F[读取子地图成员和位姿]
    E --> G[MapReader 按块读取几何]
    G --> H[GeometryMapper 读取限定前缀内的点云]
```

`MapView` 由 `Calibration`、`KeyframeReadView`、`std::vector<OnlineSubmap>` 和 `std::shared_ptr<const PoseSnapshot>` 组成。创建入口返回 `std::shared_ptr<const MapView>`。调用方持有它即可列出子地图成员、读取锚点位姿，并把同一视图交给 `MapReader` 按需读取 `GeometrySubmap`。公开接口位于 `livo_atlas::core`，该目标已经依赖几何、存储和位姿图模块。一个 `MapReader` 绑定一个视图，自有一个 `GeometryMapper` 和现有容量的几何缓存，由调用方串行调度。[核心链接关系](../../../cmake/core.cmake) · [位姿图链接](../../../cmake/pose_graph.cmake)

| 入口 | 归属 | 行为 |
| --- | --- | --- |
| `OpenMap(keyframes)` | 普通 C++ 核心 | 从已停止写入的在线子地图档案打开最后一个已提交视图 |
| `LivoSystem::CaptureMapView()` | 系统所有者线程 | 取当前已交付的关键帧、子地图成员和位姿快照 |
| `MapReader::ReadSubmap(id)` | 调用方的读取线程 | 按绑定的视图读取子地图局部几何及其父坐标变换 |

### 封口档案

调用方提供已经停止写入的 `keyframes` 目录，并在视图存续期间保留其原文件和路径。打开时使用现有 store 的只读构造函数校验标定、成员修订和连续位姿版本。已索引的主关键帧范围须等于原始帧范围，所有子地图须已封存。有回环记录时，由 `InspectLoopDataset()` 确认 `kConsistent`，其提交版本须与子地图归档的最新版本相等。无回环记录时，完整封存的前缀是可读取判据，调用方负责先停止写入。没有正位姿版本的封口图以版本 0 和 `odom` 坐标读取。空的封口地图返回空目录。成员和位姿在打开时确定，点云在读取具体块时用 `KeyframeReadView::ReadBodyCloud()` 打开。[归档格式](../../online-submap-dataset.md#存储与异常退出) · [回环归档检查](../../online-loop-backend.md#文件与只读检查)

### 在线提交与读取

启用了在线几何的 `LivoSystem` 在已经交付的状态上执行 `CaptureMapView()`。捕获只复制子地图成员和必要的位姿元数据，取出与它们同一个前缀的 `KeyframeReadView`。增量回调用于登记请求，处理循环返回后由同一所有者线程按需捕获。正常 `Finish()` 后也可捕获，会话已经失败时报告原会话错误。追加、封存和优化仍由 `OnlineSubmapDelta` 交付。持有视图的读取端可以等后台提交下一版之后再打开旧视图的点云，读取范围仍由原来的前缀约束。该视图也要求其引用的数据文件在使用期间保持原样。[现有几何所有权](../../../src/core/livo_system.cc#L831) · [只读前缀](../../../include/livo_atlas/io/keyframe_read_view.h)

`pose_version` 描述优化版本。同一版本还可能有新帧和新的成员修订。C++ 调用通过持有同一个 `MapView` 锁定整组数据。后续 ROS 目录和查询使用发布端身份、视图序号及子地图编号定位请求，并附带 `pose_version`、`frame_count` 和成员修订供校验。服务对仍可访问的视图交付原数据，对已释放的视图返回过期状态。几何表示修订用于当前读取实例的缓存，跨进程的地图持久身份随多会话阶段定义。[位姿前沿](../../../include/livo_atlas/mapping/pose_snapshot.h) · [几何修订约定](../../geometry-submaps.md#坐标与来源)

### 坐标与故障

几何在各块首个主关键帧的机体坐标中表示。`GeometrySubmap` 携带所选位姿版本下的 `parent_from_submap`。全局刚性位姿变化可由消费方更新绑定变换。块内相对位姿变化时，几何由该视图的原始机体点云重建。构造 `MapReader` 时校验关键帧总数、位姿帧数和主成员覆盖，并交给 `GeometryMapper` 校验全体成员。比如一个主成员超过 64 帧的合法封口块仍可从 `OpenMap()` 读取元数据，`MapReader` 构造会报告现有几何限制。在线和封口读取都使用调用方提供的 `GeometryOptions`。对照时记录实际选用的体素参数与点数预算。[几何表示与来源](../../geometry-submaps.md#坐标与来源)

打开失败和几何读取失败由 `OpenMap()` 或 `MapReader` 返回给调用方。未知子地图 ID 使用 `std::out_of_range`。工作线程读不到点云时沿用现有读取器的异常和文件路径，后续 ROS 层将其转为查询状态。核心归档写入及正式提交继续走 `LivoSystem` 的会话错误处理。首版的加载语义是读取已封口的地图，运行态续接及断电后的耐久性有独立的检查点验收。[系统故障处理](../../../src/core/livo_system.cc#L803) · [续建边界](../plans/2026-11-30-slam-checkpoint-readback.md#计划停机时的检查点)

## 分阶段交付

| 阶段 | 交付 | 验收 |
| --- | --- | --- |
| 1 普通 C++ 读取 | `OpenMap()`、`CaptureMapView()`、`MapReader`，安装后的消费者示例 | 两进程一致读取 CBD 版本 1 的 97 帧和 10 块。在线追加和回环并发时查询返回固定视图。单块读取失败后仍能推进并封存 |
| 2 ROS 分块查询和状态 | `LivoNode` 发布轻量目录，后台读取者提供按需查询及过期状态。复用 GLOG 和现有计数，增加同步等待来源、后端最旧任务等待时间、地图发布版本 | Noetic 与 Humble 用同一查询语义运行。旧请求能明确过期。未请求的块不触发 PCD 读取。查询积压时仍能看到处理和发布进度 |
| 3 直接离线输入 | bag 适配器经现有消息转换，把固定交付顺序的数据送入 `Enqueue()` 和 `ProcessSensors()`，EOF 走 `DrainSensors()` 和 `Finish()` | 同一输入序列可复现同步与关键帧前缀。现有 ROS 原速回放继续覆盖话题和执行器。异步位姿提交按版本与覆盖范围对照 |
| 4 长期地图与复用 | 为历史块驻留、位姿图活跃范围和磁盘保留定义各自预算。引入可加载的冻结参考地图后，新轨迹从给定初始对齐开始定位，再考虑跨会话约束 | 用小预算主动触发退出驻留并重新读取。随后在同一地图的第二趟数据上验证全局对齐、回环连通性与延迟 |
| 5 同一会话续建 | 以已有冷读计划为基础保存输入游标、同步余点、滤波和局部地图状态，确定位姿图及高斯确认的共同检查点 | 连续运行与重启后按同序输入对照，比较首个 LIO/VIO 更新、关键帧编号和后续位姿提交 |

首版面向独立 CMake、Noetic 和 Humble，以现有 C++17 与依赖为基础。实现遵循 Google C++ 风格，函数定义之间空一行。类型直接声明成员，采用仓库现有的包级头文件布局、YAML 及 GLOG 约定。ROS 接入和 CUDA worker 继续作为使用地图的外围组件。首版的可执行步骤见[实施计划](../plans/2026-12-08-map-view.md)。[Cartographer 离线与指标接口](https://google-cartographer-ros.readthedocs.io/en/latest/ros_api.html)
