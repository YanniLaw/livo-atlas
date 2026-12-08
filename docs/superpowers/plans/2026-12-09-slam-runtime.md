# SLAM 输入可靠性首轮实施计划

> **实施流程**　用 `superpowers:executing-plans` 在当前会话逐项实施。复选框标记实际完成与验收结果。

**目标**　在队首受阻时接纳能推进同步的已入队观测，为 LiDAR 时间回拨和设备重启建立明确的会话边界。

**架构**　`SensorDispatcher` 在同一个有界队列内选取最早的指定传感器输入。`LivoSystem` 依据 `SyncWaitReason` 统一在线和排空的受阻处理，并在接纳边界维护时间和计数。

**技术栈**　C++17、GLOG、GTest、独立 CMake、Noetic catkin 与 Humble ament。

**规格**　[SLAM 输入可靠性与长时运行设计](../specs/2026-12-09-slam-runtime-design.md)

**验收**　[独立 CMake、双 ROS 与原速回放记录](../../regression-tools.md#2026-12-09-输入接纳与设备重启)

## 公共约束

- 以 `6c83e59` 为代码与回放基线。范围为 `livo_atlas` 包。使用现有依赖、包级头文件布局及 YAML，遵循仓库 Google C++ 格式，函数定义之间空一行。
- 队列操作仍由单个处理线程执行，ROS 回调只追加或交付输入错误。单次检查和交付的容量沿用 `sensor_buffer`，真实超限走现有会话错误路径。
- 各阶段先完成可重复的回归，再提交状态。验证使用工作区内独立的回放及安装目录，保留用户原始 bag 和已有归档。
- 以下 `$sdk_build`、`$noetic_build`、`$humble_build` 指各自已启用测试的构建目录。构建命令在对应环境中运行。Noetic CTest 目标可能带 catkin 前缀，因此按目标名后缀匹配。[独立构建](../../core-build.md) · [双 ROS 构建](../../ros-builds.md)

## 优先复核

- 指定流被选中后，生产者有新追加或报告失败。任务 1 验证期间位置、计数及首次错误的处理。
- 指定流的第一条观测仍超限。任务 1 验证所选流的顺序，任务 2 验证真实溢出交付。
- 驱动修正模式的 LiDAR/IMU 顺序和普通模式的等待覆盖分别验证。任务 2 还需保留传播缓冲可在接纳时腾出空间的用例。
- 回拨碰到已排队扫描、待配对图像或启动时的负时间。任务 3 覆盖接纳计数、已排队数据、首锚及随后的估计。
- EOF 时最后一个 VIO 已配对，设备重启后从更低的时基进入新实例。任务 2 保留 VIO 排空用例，任务 4 核对两个会话的封口档案。

## 文件安排

| 任务 | 文件 | 职责 |
| --- | --- | --- |
| 1 | `include/livo_atlas/sensor/sensor_dispatcher.h`、`src/sensor/sensor_dispatcher.cc`、`tests/common/sensor_dispatcher_test.cc` | 选取指定传感器、容量检查、顺序和计数 |
| 2 | `include/livo_atlas/core/livo_system.h`、`src/core/livo_system.cc`、`tests/common/sensor_dispatcher_test.cc`、`tests/core/input_seal_test.cc` | 同步受阻时的在线及排空接纳 |
| 3 | `include/livo_atlas/core/livo_system.h`、`src/core/livo_system.cc`、`include/livo_atlas/ros_common/slam_status_messages.h`、`tests/core/livo_system_test.cc`、`tests/ros{1,2}/node_test.cc` | 有效 LiDAR 的时间接纳和双 ROS 诊断 |
| 4 | `tests/core/geometry_system_test.cc`、`docs/ros-builds.md`、`docs/regression-tools.md` | 新旧会话边界、双包与安装验收 |

## 任务 1　有界队列按需取出指定传感器

**接口**　增加 `SensorDispatcher::DispatchOne(Sensor sensor, const CapacityCheck& would_exceed) -> DispatchStatus`。
普通入口 `DispatchOne(const CapacityCheck& would_exceed = {})` 仍用于 FIFO。指定入口的 `kEmpty`
表示队列内没有该流，`kDeferred` 表示该流的第一条样本需等待容量。

- [x] 新增 `SensorDispatchTest.DispatchesOldestRequestedSensor`。按 LiDAR `100`、IMU
  `100.0625`、图像 `100.125`、IMU `100.1875 s` 入队。对 IMU 使用总是受限的容量检查，
  断言 `kDeferred`、零交付和两个待处理 IMU。允许接纳后只取 `100.0625 s` 的 IMU，
  剩余普通出队顺序为 LiDAR、图像、IMU。另断言指定流缺失时返回 `kEmpty`。
- [x] 将现有 `ProducerCanEnqueueDuringCapacityCheckAndDelivery` 和
  `RechecksFailureAfterCapacityCheck` 扩展到指定流选中的样本位于队列中间的情形。沿用
  闩锁，在锁外容量检查时追加数据或注入首个异常，核对计数和错误。用
  `cmake --build "$sdk_build" --target sensor_dispatcher_test --parallel 2` 确认 RED。
- [x] 在 `SensorDispatcher` 增加共用私有实现 `Dispatch(std::optional<Sensor>, const CapacityCheck&)`。
  普通选择为下标 0，指定流选择为匹配该类型的最小下标。持锁定位，锁外检查容量，
  持锁重新检查失败并移出选中项。生产者只追加，因此两个临界区之间保留数字下标和选中
  测量的引用。使用 `pop_front()` 处理队首，移除中间项时更新所属流的计数。锁外调用既有
  接纳回调与计时路径。空容量检查的普通路径一次持锁完成出队。
- [x] 在独立 SDK 和 Noetic 构建 `sensor_dispatcher_test` 并执行
  `ctest --output-on-failure -R '(^|_)sensor_dispatcher_test$'`。提交
  `feat: dispatch the oldest sample from a requested sensor`。

## 任务 2　同步受阻时的在线与排空

**接口**　保留 `ProcessSensors(const ResultCallback&) -> SensorStep` 和
`DrainSensors(const ResultCallback&)`。私有 `DispatchAfterSyncWait(const SensorDispatcher::CapacityCheck&) -> bool`
处理受阻时的接纳，返回值表示是否消费了一条输入。增加
`WouldExceedInputLimit(const SensorDispatcher::Measurement&) const -> bool` 复用现有三个类型重载。

- [x] 在 `sensor_dispatcher_test.cc` 增加 `ImuBehindBlockedLidarCompletesLio`。
  将 `max_lidar_scans` 设为 1。先处理 `100.0 s` LiDAR 至等待，然后把 `100.25 s`
  LiDAR 放在 IMU `100.03125`、`100.15625 s` 之前入队。与 IMU 先入队的对照比较
  就绪更新、剩余 LiDAR 和失败状态。已有第一条 IMU 时也重复，覆盖 `kImuCoverage`。
- [x] 增加 `ImageBehindBlockedLidarCompletesLivo`。用默认 3 秒时间跨度，输入
  `100.0` 到 `103.0 s` 的 31 次扫描与 `100.1875 s` IMU。等图像时先入队 `103.1 s`
  LiDAR，再入队 `100.125 s` 图像。与图像先入队的对照比较同步结果。
  在 `input_seal_test.cc` 增加 `DrainAdmitsImageBehindBlockedLidar`，用同组输入验证排空
  能接纳该图像并收尾。沿用 `DrainSensorsDeliversPendingVisual` 校验已初始化 LIVO 的成对尾帧。
- [x] 增加 `DriverFixPreservesLidarImuOrderWhenBlocked`，用同一 LIO 序列加
  `driver_fix=true` 核对两条待处理 IMU 保持原次序并进入现有超限路径。再核对缺少可接纳
  所需输入时仍由队首接纳报告首次错误。先运行 `sensor_dispatcher_test` 和
  `input_seal_test`，确认两个可恢复的队头受阻用例在旧逻辑中出现 `overflow_error`。
- [x] 让 `DispatchAfterSyncWait()` 使用最近的 `synchronizer_.wait_reason()`。按规格中的
  对应表调用任务 1 接口。仅在实际消费一条所需数据时返回，否则转交普通队首接纳。
  `ProcessSensors()` 在 `kDeferred` 加 `kWaiting` 时调用此函数。`DrainSensors()`
  封闭接入队列后，继续先完成就绪更新，再按容量接纳下一条输入。遇到 `kDeferred`
  也调用同一函数。成功消费和交付时保留缓冲采样，数目受每批和每次处理约束。
- [x] 在独立 SDK 和 Noetic 执行 `sensor_dispatcher_test`、`input_seal_test`、
  `synchronizer_test`、`livo_system_test`、`processing_test`。核对
  `AdmitsImuWhenPropagationCanBeTrimmed` 和 `PreservesDriverFixAnchorOrderAndImageFifo` 通过。
  提交 `fix: admit needed sensor input when the queue head is blocked`。
- [x] 处理复核发现的传播队列边界。在满 LiDAR 队首后提供可推进同步的 IMU，同时使现有
  传播队列含有已覆盖的样本。用 `CoveringImuReclaimsPropagationSpace` 复现在线误报，
  修复后验证在线与排空均交付该估计，传播队列保留与估计时间相等的样本。

## 任务 3　有效 LiDAR 的时间回拨

**接口**　`last_lidar_time_` 使用 `std::optional<double>`。`SlamStatus` 追加
`std::uint64_t lidar_rollback_rejections = 0`，两端 `slam_status` 用同名 KeyValue。

- [x] 替换 `LidarRollbackResetsCapacityWithoutCountingEmptyScans` 的回拨预期。
  对已入队 `100` 和 `100.5 s` 的两帧拒绝 `99 s`，保留两帧及容量，并核对回拨计数 1。
  空扫描和无效扫描继续按已有验证处理。更新 `EmptyCloudCannotErasePendingScanBeforeRollback`，
  在 `200 s` 排队后拒绝 `199 s`，最终交付 `200.125 s`。
- [x] 用 `LidarRollbackKeepsImuAnchor` 替代 `NegativeLidarRollbackWaitsForTheNextDriverAnchor`。
  分别开启和关闭启动缓存，接纳 `100 s` 的 LiDAR 后拒绝 `-0.25 s`，
  再用 `100.125 s` 的 IMU 补齐原扫描。继续接纳时间增加的观测。用
  `RejectsRollbackAfterNegativeOne` 验证已接纳 `-1.0 s` 也能拒绝 `-1.25 s`。
  复用 `NegativeLidarTimeDoesNotReleaseStartupData` 覆盖有序负时间前缀和首个非负锚点。
- [x] 增加 `QueuedLidarRollbackDoesNotReplaceValidScan`，核对经 `Enqueue()` 的回拨同时累加
  `lidar_rollback_rejections` 和 LiDAR 的 `system_rejected`。先在独立构建
  `livo_system_test` 验证旧回拨行为失败。涉及新字段的断言随字段声明一起编译。
- [x] 在 `AddLidar()` 预处理确认有效后执行严格小于上一接受时间的检查。
  回拨直接返回 false，记录计数。首次非负锚点由 `have_first_lidar_` 驱动，
  最近接纳时间在成功后更新。检查 `WouldExceedInputLimit()` 会把待拒绝的回拨帧交给接纳，
  避免把它误报为容量受限。IMU/图像启动条件根据首个非负锚点判断，IMU 整秒修正取已接纳
  的时间。整理 `AcceptLidarAnchor()` 中此前服务于会话内二次锚定的分支，保留启动批次的校正、
  截断、计数和接纳顺序。
- [x] 从所有者读入 `SlamStatus`，在共用消息转换末尾追加计数。两端节点的状态转换用例读取
  `lidar_rollback_rejections` 并核对值。运行独立 SDK 和 Noetic 的核心测试，
  再运行两端节点测试。提交 `fix: reject lidar timestamp regressions within a session`。

## 任务 4　会话重启与实际回放

- [x] 在 `geometry_system_test.cc` 增加 `DeviceRestartStartsNewArchive`。建立在线子地图后给
  第一会话接纳较高时基扫描，拒绝回拨，正常 `DrainSensors()` 与 `Finish()`。
  用不同输出目录的新实例接纳低时基输入，封口后各自通过 `OpenMap()` 读回。
  核对两份独立的帧编号、原始时间和位姿覆盖。保留之前的只读视图直到新会话结束。
- [x] 更新 `docs/ros-builds.md` 的会话重启与诊断用法。设备确认重启后，用现有停机命令封口，
  为下次启动指定新的 `output.directory`。核对 `slam_status` 的回拨计数和新实例的首帧。
- [x] 运行独立 CMake、Noetic 与 Humble 相关套件和公开头检查。Noetic 在独立 ROS master
  运行 `lidar_callback_test`。Humble 运行 `ros2_node_test`。两端运行
  `shutdown_process_idle`、`sensor_dispatcher_test`、`geometry_system_test` 和
  `pose_graph_integration_test`。主用例以 CTest 结果和 GTest 断言为准。
- [x] 冻结当前 Noetic 源码、节点和实际加载的共享库，作为候选快照。基线可使用
  `6c83e59` 的同配置冻结快照。两份 bag 在独立目录按 1 倍速回放，Retail 136 秒，
  CBD 119 秒。记录并匹配输入计数、前端更新类型与传感器时间、原始轨迹、关键帧哈希、
  回环接纳和封口位姿。归档的异步提交尾部有差异时，对照相同的派发前缀与共同覆盖位姿。
  记录阶段 P95/P99 作为后续慢帧复测基线。[跨机器构建与回放](../../regression-tools.md#在另一台电脑运行) · [主机采样](../../regression-tools.md#原速回放与主机状态)
- [x] 在 `docs/regression-tools.md` 保存三种构建、受控试验与两包结果。提交
  `test: verify slam input ordering and session restart`。

## 后续实施顺序

| 阶段 | 执行动作 | 开始下一项的依据 |
| --- | --- | --- |
| 复测 LIO 长尾 | 用 `tools/analyze_timing.py` 找同场景慢帧。在独立采样构建复用 12 月 5 日的匹配探针，检查点数、迭代和树访问，保存未插桩的 P95/P99 对照 | 选定可复现的残差搜索开销后提交独立的小改动，用数值和原速回归核对 |
| 输出截止时间 | 在 `ros_common/processing` 里用输出回调给出的最近截止时间安排等待，`LivoNode` 应用后端提交后更新目录截止时间。用 `processing_test` 和两端空闲节点验证初次发布、后端唤醒、IMU 传播及停机 | 用稳定的空闲窗口对照空轮询次数和两端实际发布节奏 |
| 子地图读取成本 | 在启用 `submap_list` 和查询的同一会话量测目录捕获、体素构造和读云。比较同一封口块跨视图、刚性修正和相对位姿变化三条路径 | 已观察到重复读云或捕获抖动后，再确定缓存或共享元数据的边界，并用 `submap_queries_test` 和安装消费验证 |
| 对外时间契约 | 给同一次估计保存传感器时间与 ROS 发布时间，用 Retail 和 CBD 对齐轨迹行，核对传感器时基与 TF 的关联 | 需要对外融合时，据实际驱动和回放时域定义消息或映射，并在两端验证相同语义 |
| 长时地图 | 分别记录局部地图、活跃位姿图、历史块和磁盘占用。重用 `OpenMap()` 和低预算回放，做不同活跃窗口的跨窗闭环与冻结地图初始对齐 | 有界活跃图能够跨窗口继续接纳正确约束，历史块能读回。连续数据用于量化真实长程精度和召回 |

后续各阶段先保存测量和验收条件，再形成对应的实现任务。相关方法已记录在[长时运行设计](../specs/2026-12-09-slam-runtime-design.md#5-长时间运行与地图复用)。
