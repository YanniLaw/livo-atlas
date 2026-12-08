# SLAM 同步、几何读取与运行状态实施计划

> 实施时使用 `superpowers:executing-plans`。各任务的复选框标记实施与验证进度。

**目标**　补齐 LIVO 的待交付视觉更新，把派生几何移出后端提交路径，并提供双 ROS 的子地图查询与运行状态。

**架构**　`LivoSystem` 持有已交付元数据。`LivoNode` 按需捕获 `MapView`，由共用读取者在后台构建指定块。长程预算和回环召回先建立对照证据。

**技术栈**　C++17、GLOG、GTest、独立 CMake、Noetic catkin 与 Humble ament。

**规格**　[SLAM 同步、几何读取与运行状态设计](../specs/2026-12-09-slam-reliability-design.md)

## 公共约束

- 所有阶段只涉及 `livo_atlas` 包。代码使用 C++17、Google C++ 风格和 GLOG，函数定义之间空一行。SDK 使用普通 C++ 类型。Noetic 与 Humble 共用消息定义、查询调度和状态转换。运行时开关放在 `config/backend.yaml`。
- 基线 `025183a`。各任务针对真实行为先写失败用例，再实施和验收。按已有构建指南配置独立 SDK、Noetic 和 Humble，以下分别以 `$sdk_build`、`$noetic_build`、`$humble_build` 代表已配置测试的构建目录，`$noetic_ws` 代表 catkin 工作区。验证目录、安装前缀及归档输出各自独立。复用本机的 `Retail_Street.bag` 和 `CBD_Building_01.bag`，在其他电脑替换路径即可。[SDK 构建](../../core-build.md) · [双 ROS 构建](../../ros-builds.md) · [回归入口](../../regression-tools.md#在另一台电脑运行)
- 在已配置测试的构建目录运行以下命令。CMake 的 Noetic 测试可能有 catkin 前缀，筛选以目标名结尾。对于双 ROS 集成测试，分别加载发行版和工程环境后运行。修改共享行为的任务至少跑一次独立构建测试及本机 Noetic 测试。

  ```bash
  cmake --build "$build" --target <test_target> --parallel 2
  (cd "$build" && ctest --output-on-failure -R '(^|_)<test_target>$')
  ```

## 优先复核

- LiDAR 或 IMU 队列恰好在 LIO 后变空，以及 EOF 时另一张图像尚未配对。由任务 1 的同步用例和系统排空用例核对。
- 同一前沿封口、捕获超过 64 成员的合法目录，以及单块构建失败后仍能继续提交。由任务 2 的兼容入口和捕获用例核对。
- 查询跨视图替换及节点重启、已完成结果与在途任务并发、只启用 ROS 查询时的几何预算。由任务 3 的读取状态及任务 4 的 ROS 用例核对。
- 回环预算耗尽，已无待处理工作时报告队列等待 0。由任务 5 的队列状态和发布用例核对。
- 两包原速下的更新序列、回环版本及完整关停，以及预算内短包与阈值触发时行为。由任务 6 复核。

## 文件安排

| 任务 | 主要文件 | 职责 |
| --- | --- | --- |
| 1 | `src/sensor/synchronizer.cc`、`tests/frontend/synchronizer_test.cc`、`tests/core/livo_system_test.cc` | 待交付视觉阶段与排空 |
| 2 | `include/livo_atlas/core/livo_system.h`、`src/core/livo_system.cc`、`tests/core/geometry_system_test.cc`、`tests/pose_graph/pose_graph_integration_test.cc`、`docs/geometry-submaps.md` | 提交成员、固定视图、按需 SDK 几何 |
| 3 | `include/livo_atlas/ros_common/submap_queries.h`、`src/ros_common/submap_queries.cc`、`tests/ros_common/submap_queries_test.cc`、`cmake/tests.cmake` | 最多两份目录、单任务、有限历史与按块打包 |
| 3 | `include/livo_atlas/common/producer_id.h`、`src/core/{geometry_map_worker,keyframe_trajectory_worker}.cc` | 共用现有发布者 ID 生成规则 |
| 4 | `msg/SubmapEntry.msg`、`msg/SubmapList.msg`、`srv/SubmapQuery.srv`、`include/livo_atlas/ros_common/submap_messages.h`、`include/livo_atlas/ros{1,2}/submap_publisher.h`、`src/ros{1,2}/submap_publisher.cc`、`tests/ros{1,2}/submap_publisher_test.cc`、`cmake/ros{1,2}.cmake`、`cmake/tests.cmake` | 双 ROS 消息、发布器和实际服务 |
| 4 | `include/livo_atlas/core/map_publisher_options.h`、`src/core/map_publisher_options.cc`、`src/core/livo_config.cc`、`include/livo_atlas/app/livo_node.h`、`src/app/livo_node.cc`、`config/backend.yaml`、`docs/geometry-submaps.md` | 目录开关、所有者捕获、接入说明 |
| 5 | `include/livo_atlas/sensor/synchronizer.h`、`src/sensor/synchronizer.cc`、`include/livo_atlas/pose_graph/{pose_graph,work_queue}.h`、`src/pose_graph/pose_graph.cc`、`include/livo_atlas/core/livo_system.h`、`src/core/livo_system.cc` | 同步等待来源和后端轻量状态 |
| 5 | `include/livo_atlas/core/livo_config.h`、`src/core/livo_config.cc`、`include/livo_atlas/app/livo_node.h`、`src/{app,ros1,ros2}/livo_node.cc`、`include/livo_atlas/ros_common/slam_status_messages.h`、`config/backend.yaml`、`package.xml`、`CMakeLists.txt`、`cmake/ros{1,2}.cmake`、现有同步、位姿图和双 ROS 节点测试 | 状态开关、同语义发布和验证 |
| 6 | `docs/regression-tools.md` 及工作区内独立验证目录 | 原速回放、低预算和回环召回证据 |

## 任务 1　独立交付已配对的 VIO

**接口**　保留 `SensorSynchronizer::TrySynchronize(SensorBuffers*, double, SynchronizedUpdate*) -> SyncStatus` 和 `LivoSystem::DrainSensors()`。

- [x] 将 `PendingVisualStillNeedsCloudQueue`、`PendingVisualStillNeedsImuQueue` 改为 `PendingVisualUsesPairedImageWithoutNewCloud`、`PendingVisualUsesPairedImageWithoutNewImu`。沿用现有输入，第一次得到 `kLidarInertial`，随后在对应队列为空时应得到 `kVisual`，时间均为 `100.125`，且该图像仅消耗一次。再追加一张缺少覆盖的图像，检查仍返回 `kWaiting`。
- [x] 在 `livo_system_test.cc` 用已初始化的 LIVO 场景增加 `DrainSensorsDeliversPendingVisual`。用合成点云、图像和 IMU 生成一组 LIO，调用 `ProcessSensors()` 停在该次更新。`DrainSensors()` 关闭输入并恰好交付一次相同时间的 VIO，第二次排空不重复，`Finish()` 成功。对直接 `Add*()` 输入执行一次等价的显式排空。初始 LO、LIO、非有限时间与无覆盖的既有用例继续覆盖边界。
- [x] 构建并运行 `synchronizer_test` 和 `livo_system_test`。确认失败来自 `kWaiting` 或丢失的尾帧。
- [x] 在 `Synchronize()` 先处理 LIVO 模式且处于 `kLidarInertial` 的视觉交付，检查队首图像后走现有 `SynchronizeLivo()` 分支。初始 LIO 的曝光与时间覆盖检查沿用原实现。保留 `last_update_` 的单次交付逻辑。
- [x] 重跑两个目标。冻结此阶段候选的 Noetic 二进制，与 `025183a` 分别对照两份原速包。按类型和传感器时间匹配更新。报告预期补交付的视觉更新及剩余输入、解算或回环差异。通过后提交 `fix: deliver paired visual updates without waiting for new input`。

## 任务 2　提交成员和位姿，延后 SDK 几何读取

**接口**　保留 `CaptureMapView() const -> std::shared_ptr<const MapView>`、`GetGeometrySubmap(std::uint64_t) -> GeometrySubmap`、`GetGeometryStats() const -> GeometryCacheStats`。`CaptureMapView()` 的前提是在线关键帧和子地图。`submaps.geometry.enabled` 仍控制后两个接口。

- [x] 在 `geometry_system_test.cc` 增加 `CaptureMapViewWithoutGeometry`。关闭核心几何，核对空视图版本 0 和后续已交付帧数，再用 `MapReader(view, {})` 读取同一块。增加 `ListsLargeOnlineSubmapWithoutGeometry`，用 `PoseGraphTestPeer` 送入 `65` 帧，令最大成员为 `65` 且位移、旋转、时间阈值均高于该测试轨迹。核对所捕获的一块包含 `65` 个主成员，`MapReader` 构造报告现有成员限制。把 `GeometryFailureStopsCommittedWriter` 改为 `GeometryQueryFailureLeavesSessionUsable`。配置 `max_voxels_per_submap = 1`，先核对正常提交时 `cloud_reads = 0`、`full_builds = 0`，再令 `GetGeometrySubmap(0)` 失败，随后提交新帧并成功封口。
- [x] 增加 `GeometryQuerySeesSealAtSamePoseFrontier`。先读活动尾块，调用 `Finish()`，再读同一块。保持位姿版本与帧数，封口状态和成员修订必须更新。保留已有的刚性修正复用测试和 `MapReadSpansLoopCommit`。
- [x] 构建并运行 `geometry_system_test`、`pose_graph_integration_test`、`map_view_test`。确认当前捕获依赖几何开关，高负载几何用例在显式查询前会终止。
- [x] `LivoSystem` 通过 `committed_submaps_` 消费 `OnlineSubmapDelta::revisions`，替换 `submap_count_`。提交保留原异常处理和交付顺序。移除提交期间的 `UpdateGeometry()`，每次有在线提交时将可选串行缓存置为待刷新。在 `GetGeometrySubmap()` 检查已知 ID 后按需调用 `GeometryMapper::Update(committed_submaps_, GetPoseSnapshot())`，省略 `new_keyframe`，刷新成功先清标志再使用 `GetSubmap(id)`。`CaptureMapView()` 检查已存在的终止异常与在线前沿，直接复制元数据。更新 `geometry-submaps.md` 中开关、异常与统计说明。
- [x] 重跑上述三组以及 `geometry_map_worker_test`、`online_submap_system_test`、`pose_graph_system_test`。确认同步幂等回执、旧视图、刚性缓存和实际帧写入都通过。提交 `refactor: build system geometry only on request`。

## 任务 3　共用查询读取者

**接口**　在 `livo_atlas::ros_detail` 定义以下普通 C++ 接口。`SubmapCloud` 含该结果的 `PoseFrontier frontier`、`OnlineSubmap membership`、`RigidTransform parent_from_submap`、`std::int64_t stamp_ns`、`std::uint32_t point_count` 和 `std::vector<std::uint8_t> bytes`。`SubmapQueryResult` 含 `SubmapQueryStatus status`、`std::string message`、`std::shared_ptr<const SubmapCloud> cloud`。

```cpp
using SubmapRead = std::function<GeometrySubmap(
    std::shared_ptr<const MapView>, std::uint64_t)>;
SubmapRead MakeSubmapRead(GeometryOptions options);

class SubmapQueries {
 public:
  explicit SubmapQueries(SubmapRead read);
  ~SubmapQueries();
  const std::string& producer_id() const;
  std::uint64_t AddView(std::shared_ptr<const MapView> view,
                        std::int64_t stamp_ns);
  SubmapQueryResult Request(const std::string& producer_id,
                            std::uint64_t view_id, std::uint64_t submap_id);
};
```

- [x] 注册 `submap_queries_test`。用闩锁控制 `SubmapRead`，在首次读取执行前核对同一请求 `PENDING`、其他有效请求 `BUSY`。在同一位姿版本内追加新视图后读取前一视图，结果版本、帧数、成员和捕获时间与旧视图一致。阻塞下一读取后再次查询此前的已完成结果，仍返回 `READY`。第三个目录发布后旧视图 `EXPIRED`，重启后的 `producer_id` 变化，旧请求继续 `EXPIRED`。未知块在读云前报告 `NOT_FOUND`。
- [x] 添加 `ReadFailureDoesNotPoisonOtherSubmaps` 和 `PacksSubmapInLocalFrame`。模拟缺失云和超预算请求，`ERROR` 后有效块仍 `READY`。构造 `centroid=(1,2,3)`、强度 `4` 的单体素和非单位父变换，解码 16 字节结果，确认点保持块局部坐标。重复的已完成请求读取次数保持 1。保持一项请求阻塞并连续替换目录两次，再释放闩锁，核对该请求过期，静止于最新视图后新请求可成功。
- [x] 构建这个目标并确认 RED 来自查询者尚未实现。随后创建 `SubmapQueries`。用一个互斥锁保护最近两份视图、在途请求与最近结果，一个条件变量唤醒工作线程。在工作线程读取和打包，使用 `StoreFloat32()`。查询回调锁内只取得状态或结果引用。`MakeSubmapRead()` 在绑定视图变化时重建 `MapReader`，并把 `max_voxels_per_submap` 限为现有预算与 100,000 的较小值。
- [x] 在发布者构造时沿用现有 32 位小写十六进制 `producer_id` 生成规则。将 `geometry_map_worker.cc` 和 `keyframe_trajectory_worker.cc` 的同一实现抽到 `include/livo_atlas/common/producer_id.h`，三个发布端调用 `ProducerId()`，消息身份格式一致。测试中可以使用受控读取函数，生产构造传入 `MakeSubmapRead()`。
- [x] 运行 `submap_queries_test`、`map_view_test`、`geometry_map_worker_test` 和 `keyframe_trajectory_worker_test`。所有状态、打包结果与停止时在途任务的释放用例通过后提交 `feat: serve pinned submap views on a read worker`。

## 任务 4　接入 Noetic 和 Humble 的子地图目录与服务

**接口**　消息和服务共用下列字段。状态编码遵循规格。`SubmapPublisher` 在 `ros1` 和 `ros2` 命名空间分别接受原生 Node、`GeometryOptions`、地图帧名，公开 `void Publish(std::shared_ptr<const MapView> view)`。纯 C++ `SubmapQueries` 由发布器持有。

| 文件 | 字段 |
| --- | --- |
| `SubmapEntry.msg` | `uint8 ACTIVE=0`、`uint8 SEALED=1`、`uint64 id`、`uint64 membership_revision`、`uint64 anchor_keyframe_id`、`uint64 primary_count`、`uint8 state`、`geometry_msgs/Transform parent_from_submap` |
| `SubmapList.msg` | `std_msgs/Header header`、`string producer_id`、`uint64 view_id`、`uint64 pose_version`、`uint64 frame_count`、`SubmapEntry[] submaps` |
| `SubmapQuery.srv` 请求 | `string producer_id`、`uint64 view_id`、`uint64 submap_id` |
| `SubmapQuery.srv` 响应 | 状态常量、`uint8 status`、`string message`、请求三字段、`uint64 pose_version`、`uint64 frame_count`、`string parent_frame`、`SubmapEntry submap`、`sensor_msgs/PointCloud2 cloud` |

- [x] 先添加消息和服务，完成 `add_message_files()`、`add_service_files()` 与 `rosidl_generate_interfaces()` 归属。为两个 ROS 版本新增 `SubmapPublisher` 声明和测试 `SubmapPublisherTest.LateSubscriberReadsCatalogAndSubmap`、`SubmapPublisherTest.OldRequestKeepsItsTransform`。ROS1 测试接入 `lidar_callback_test`，ROS2 接入 `ros2_node_test`。断言目录队列、两种父帧、版本变化、`PENDING → READY` 或已就绪后的 `READY`，以及 `EXPIRED` 仅交付状态。先运行目标，预期因实现缺失或服务不可用失败。
- [x] Noetic 用原生 `ros::ServiceServer` 和 latched publisher，Humble 用原生 `rclcpp::Service` 和 `transient_local` publisher。在共用转换头构造目录和服务响应。目录与其所有块使用捕获时刻，`READY` 响应复制 worker 已打包的数据。点字段为小端 `x,y,z,intensity`，每点 16 字节，其他状态交付响应控制字段。使用现有几何 publisher 的字段和时间转换方式。目录坐标和查询局部坐标以固定视图的 `parent_from_submap` 核对。
- [x] 读取 `global_output.submaps.enabled` 到 `MapPublisherOptions::submaps_enabled`，默认 `false`。验证 `global_output.enabled`、在线关键帧、在线子地图及 `max_keyframes <= 64`。将 ROS 分块开关纳入 `ReadGeometryOptions()` 的表示参数读取条件。两端 `livo_config_test.cc` 验证仅启用查询时使用指定的体素和读云预算，并拒绝 `65` 成员配置。在 `LivoNode::ObserveSubmapDelta()` 标记目录需要刷新，在 `PollOutputs()` 每秒最多捕获和发布一次，初始允许空目录。使仅启用子地图输出时也注册增量回调并调度 `PollOutputs()`。停止时先收服务接入、等待回调退出，再回收 worker。`config/backend.yaml` 和 `geometry-submaps.md` 记录配置和两个工具的命令。
- [x] 在两端运行对应测试目标。Noetic 加载 `$noetic_ws/devel/setup.bash` 并使用隔离的本地 ROS master，运行 `"$noetic_ws/devel/lib/livo_atlas/lidar_callback_test" --gtest_filter='SubmapPublisherTest.*'`。Humble 运行 `(cd "$humble_build" && ctest --output-on-failure -R '^ros2_node_test$')`。检查未启用查询的现有启动用例，复跑公开头和安装消费者验证。提交 `feat: expose versioned submap queries in ROS`。

## 任务 5　发布同步与后端状态

**接口**　`SensorSynchronizer::wait_reason() const -> SyncWaitReason`，枚举成员为 `kNone`、`kLidar`、`kImu`、`kImage`、`kLidarCoverage`、`kImuCoverage`。`LivoSystem::GetSlamStatus() const -> SlamStatus` 由所有者调用。`PoseGraph::GetQueueStatus() const -> pose_graph::QueueStatus` 返回等待队列的轻量状态。`SlamStatus` 含 `SyncWaitReason wait_reason`、`LoopState loop_state`、`std::optional<PoseFrontier> pose_frontier`、`std::size_t pending_keyframes`、`std::chrono::steady_clock::duration oldest_backend_wait` 和 `bool failed`。`LoopState` 的成员为 `kDisabled`、`kDetecting`、`kOptimizing`、`kBudgetReached`、`kFailed`。

- [x] 在同步回归中增加 `ReportsWaitReason`，初始化原因为 `kLidar`。随后分别清空 LiDAR、IMU、图像或让 LiDAR、IMU 覆盖不足，核对 `kLidar`、`kImu`、`kImage`、`kLidarCoverage`、`kImuCoverage`。使用 LIO 的 `latest_imu_time` 和 LIVO 的队尾观测分别验证。完成更新或丢弃过期图像后为 `kNone`。待交付 VIO 两种缺队列情况仍交付，状态为 `kNone`。
- [x] 在 `pose_graph_integration_test.cc` 的 `BackendNotifiesUntilEachCommitIsAcknowledged` 搭接状态断言，前一个提交阻塞确认时，后一个常规工作项等待为正，队列清空后为 0。让 `AcceptedLoopBudgetStopsDispatchWithoutStoppingInput` 核对 `kBudgetReached` 已可从运行态读取，后续归档和收尾仍保留现有行为。未配置回环时观察 `kDisabled`。
- [x] 实现内部同步结果与等待原因，`TrySynchronize()` 继续返回 `SyncStatus`。在 `WorkItem` 增加 `queued_at` 单调时间，在 `Enqueue()` 和 `EnqueueLoopResult()` 实际进入 FIFO 时赋值，保留原 `time` 对应的阶段计时范围。`QueueStatus` 包含 `pending_keyframes`、`oldest_wait`、`budget_reached` 和 `failed`，在队列锁内一次读取。`StopLoopQueries()` 对 `budget_stopped_` 的写入采用同一锁。核心读取所有者位姿前沿和计数，未启用在线图时前沿缺省。
- [x] 将 `diagnostics.publish_status` 读入 `LivoConfig::publish_status`，默认 `false`。两端用 `diagnostic_msgs/DiagnosticArray` 注册相对话题 `slam_status`，共享转换生成 `sync_wait`、`loop_state`、`pending_keyframes`、`oldest_backend_wait_ms`、`pose_version` 和 `frame_count`，名称为 `livo_atlas/slam`。`PollOutputs()` 每秒最多调用一次 `LivoNode::PublishSlamStatus(const SlamStatus&)`。Noetic 与 Humble 分别用原生 publisher 和时间 API。在 `CMakeLists.txt`、`cmake/ros{1,2}.cmake` 和 `package.xml` 添加 `diagnostic_msgs` 的 ROS 依赖。
- [x] 两端配置与节点用例覆盖只启用状态、无图、正常等待及预算警告。运行 `synchronizer_test`、`pose_graph_integration_test` 和两个 ROS 集成测试入口，确认 `diagnostics.stage_timing=false` 时队列等待仍可用，普通等待继续报告正常。提交 `feat: report synchronization and backend status during SLAM`。

## 任务 6　工作流回归与后续方案的证据

- [x] 验证最终代码的独立 SDK、Noetic 和 Humble，分别使用该环境的依赖及干净的安装前缀。范围包括公开头检查、安装消费者、传感器同步、系统几何、后台读取、位姿图、ROS 查询、状态和退出。ROS 服务和消息也用安装后的 `rossrv show livo_atlas/SubmapQuery` 或 `ros2 interface show livo_atlas/srv/SubmapQuery` 检查。[安装消费者说明](../../regression-tools.md#在另一台电脑运行)
- [x] 冻结最终 Noetic 快照的源码、节点和动态库，复用任务 1 冻结的原基线和同步修正回放，按同一配置对最终代码回放两包。标准对照的 `src/livo-atlas/config` 保持一致，验证输出分别写入新目录。沿用已验证的回放和时序分析入口。[原速回放方法](../../regression-tools.md#原速回放与主机状态)

  ```bash
  source /opt/ros/noetic/setup.bash
  python3 tools/run_baseline.py --workspace "$snapshot_ws" \
    --bag "$bag" --duration "$seconds" --rate 1 \
    --loop-closure --keyframe-trajectory --stage-timing --host-metrics \
    --output "$output"
  ```

  Retail 使用 `136` 秒，CBD 使用 `119` 秒。保存实际输入计数、交付时间和更新类型、关键帧哈希、回环接纳记录、位姿快照、时延分位数和退出结果。通过条件包括输入与 bag 一致、已有输入拒绝计数保持正常、前缀完整送达并正常封口。保留新增尾帧对应的输出。正常区间如有差异，按传感器配对和提交顺序定位原因。另在启用核心几何、ROS 查询的配对会话中覆盖约束一致性、过期请求与单块错误，重用已验证的安装读回与回放归档检查。[既有地图首版回归](2026-12-08-map-view.md)

- [x] 在隔离快照中启用 `diagnostics.publish_status`，分别将 `loop_closure.admission.max_keyframes` 设为 `12`、将 `loop_closure.admission.max_loops` 设为 `1`，各自以原速回放 Retail，其他条件一致。验证状态明确进入 `budget_reached`、之后前端持续更新、最终封口可读。若当前 Retail 候选没有接纳回环，以任务 5 的受控用例验证接纳上限，记录实际回放处于预算内。使用同一快照另跑 Avia `map_sliding_en=false/true` 配对，收集 RSS、磁盘增长、姿态与回环差异和处理时延。对没有足够长连续观测的场景，将结论限定为触发后的功能行为和当前短包观测。
- [x] 标注现有数据中要对照的重访，保存 `query_id`、`target_id` 及标注依据。按归档派发前缀重建位置比较并对照 `loop_closure` 记录。可用 `livo_atlas_propose_loops "$keyframes" "$new_output" --pose-version 0 --config "$offline_config"` 做额外的离线对照。输出候选是否进入、配准、接纳和预算阻断结果。需要改候选召回时，以可重复的漏检及误检成本提出独立方案。[离线回环配置](../../online-loop-backend.md#构建与开启)
- [x] 记录两包证据、限额试验、实际地图复用范围和未执行的长程验收。在连续实测数据可用后再按[地图复用阶段](../specs/2026-12-08-map-view-design.md#分阶段交付)细化冻结地图与活跃图预算。提交验收记录与受控配置说明。
