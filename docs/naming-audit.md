# 命名与职责整理清单

本页合并发布链路和全框架变量两轮审查。源码基线为 `3c7dc59`，审查以 `include/livo_atlas/` 的 150 个头文件和 `src/` 的 116 个实现文件为索引，覆盖 16 个模块。下表列出本轮实施的名称。构建、协议和回放的实际覆盖范围见[实施记录](superpowers/plans/2026-12-03-slam-naming-implementation.md)。

**已确定的名称。** 配置使用 `MapPublisherOptions map_publisher` 和 `GaussianRenderOptions gaussian_render`。保留 `VIOManager`、`Frame`、`Feature`、`Pose6D`、`SubSparseMap`、`VOXEL_LOCATION` 六个类型名，其成员仍可逐项审阅。[当前配置声明](../include/livo_atlas/core/livo_config.h#L22)

## 本轮迁移

### 发布链路的构建、分发和发布

| 当前类 → 建议类 | 节点或接线类中的成员 | 后台工作和下游接收者 |
| --- | --- | --- |
| `GeometryMapOutput` → `GeometryMapWorker` | `LivoNode::geometry_` → `geometry_map_worker_` | 合并子图与位姿更新，调用 `GeometryMapBuilder` 构建 `GeometryMapSnapshot`。ROS 的 `GeometryMapPublisher` 接收快照并发布地图。 |
| `TrajectoryOutput` → `KeyframeTrajectoryWorker` | `LivoNode::trajectory_` → `trajectory_worker_` | 读取关键帧时间戳，结合位姿构建 `TrajectorySnapshot`。`Keyframe` 指明了轨迹的采样对象，ROS 的 `KeyframeTrajectoryPublisher` 发布该结果。 |
| `GaussianRenderOutput` → `GaussianRenderDispatcher` | `GaussianMapping::publication_` → `render_dispatcher_`，`publisher_` → `render_publisher_` | 接收已经生成的 `GaussianRenderSnapshot`，合并待发更新、控制频率，把就绪、失效或停止状态交给 ROS 的 `GaussianRenderPublisher`。 |

三个后台组件使用普通 C++ 类型，将 `Snapshot` 交给 ROS `Publisher`。高斯分发器的输入取自 `GetRenderSnapshot()`。另一条单子图预览链路通过 `GetLatestPreview()` 返回 `GaussianPreview`。[地图与轨迹接线](../src/app/livo_node.cc#L117) · [联合渲染接线](../src/app/gaussian_mapping.cc#L135) · [两种高斯结果](../include/livo_atlas/gaussian/online_gaussian_mapper.h#L93)

| 相关接口、结构或成员 | 建议名称 | 审阅依据 |
| --- | --- | --- |
| `GeometryMapOutputOptions`、`TrajectoryOutputOptions` | `GeometryMapWorkerOptions`、`KeyframeTrajectoryWorkerOptions` | 与对应的工作类一起决定。调用处可读 `config.map_publisher.geometry.max_frequency_hz` 和 `config.map_publisher.trajectory.max_keyframes`。 |
| 地图、轨迹类的 `Observed`、`Task` | `PendingUpdate`、`BuildJob` | 前者可能被新的更新覆盖。后者已交给线程，就绪任务带有固定的关键帧读取视图。 |
| 构建任务的 `source`、`groups`、`view` | `update`、`submaps`、`keyframe_view` | 只有几何地图任务携带子图。改名后的构建调用可读作 `builder_->Build(job.submaps, job.update.poses)`。 |
| 地图、轨迹类的 `Poll()` | `SchedulePendingBuild()` | 检查更新、频率和线程是否空闲，满足条件后才安排构建。 |
| 三个类各自的 `Consumer` | 地图和轨迹用 `SnapshotCallback`，高斯用 `PublishCallback` | 前两者交付快照。高斯统计 `published` 根据回调返回值累计本地发布成功次数，订阅端接收情况需要在订阅端观测。 |
| 几何地图统计的 `s.geometry.geometry.cloud_reads` | `stats.builder.cache.cloud_reads` | 两层分别是 `GeometryMapBuilderStats` 和 `GeometryCacheStats`。日志键仍为 `cloud_reads`。 |
| 高斯分发的 `latest_`、`pending_` | `last_snapshot_header_`、`pending_snapshot_` | 前者保存去重元数据，后者可持有等待发送的 RGB 图像。 |

外部 C++ 工程按公开头文件和签名迁移。任务结构和队列成员属于各模块的私有实现。[SDK 迁移说明](core-build.md) · [几何地图线程](../include/livo_atlas/core/geometry_map_worker.h#L44) · [轨迹线程](../include/livo_atlas/core/keyframe_trajectory_worker.h#L40) · [高斯分发线程](../include/livo_atlas/gaussian/gaussian_render_dispatcher.h#L38)

### 坐标、单位和标识符

| 现名 | 建议 | 从实现能确认的含义 |
| --- | --- | --- |
| `VIOManager::SetImuToLidarExtrinsic(transl, rot)` | `SetImuFromLidarExtrinsic(imu_from_lidar_translation, imu_from_lidar_rotation)` | 调用方传入 `calibration.imu_from_lidar`，即将 LiDAR 坐标变换到 IMU 坐标。函数内部取逆后保存 `Rli` 和 `Pli`，相应成员可叫 `lidar_from_imu_rotation_` 和 `lidar_from_imu_translation_`。现有参数次序是平移在前。 [调用](../src/frontend/frontend.cc#L49) · [取逆](../src/frontend/vision/vio.cc#L48) |
| `ImuOptions::initialization_frames`、`SetInitializationFrames(num)` | `initialization_samples`、`SetInitializationSampleCount(sample_count)` | 初始化对一批数据中的每条 IMU 采样自增计数。一帧雷达里可以有多条采样。初值 1 和严格大于阈值的完成条件属于现有算法。 [参数读取](../src/core/livo_config.cc#L341) · [采样循环](../src/frontend/imu/imu_processor.cc#L121) · [退出条件](../src/frontend/imu/imu_processor.cc#L538) |
| `Feature::id_` | `frame_id` | 建立观测时赋的是 `new_frame_->id_`，后面拿它查对应参考帧的图像块变换缓存。多个特征可以共享这个 ID。`Feature` 是公开数据结构。 [创建观测](../src/frontend/vision/vio.cc#L831) · [查缓存](../src/frontend/vision/vio.cc#L685) |
| `VoxelMapOptions::half_map_size`、`sliding_thresh` | `half_map_size_voxels`、`slide_distance_m` | 滑窗触发比较两次位置的欧氏距离。窗口边界则先将位置除以体素边长，再加减以格数表示的半宽。 [滑窗计算](../src/mapping/voxel_map.cc#L844) |
| `planner_threshold_`、`planer_threshold_` | `max_plane_normal_variance`（配置字段），`max_plane_normal_variance_`（节点类成员） | 判断平面时，要求点坐标协方差的最小特征值**小于**阈值，即限制法线方向方差的上界。已有 YAML 键为 `lio.min_eigen_value`。 [配置映射](../src/core/livo_config.cc#L394) · [判定](../src/mapping/voxel_map.cc#L62) |
| `KeyframePose::map_from_body` | 读位姿时使用已有的 `parent_from_body()` 和 `PoseSnapshot::parent_frame` | 版本零使用里程计坐标系，优化后使用地图坐标系。若迁移存储字段，需单独处理 SDK 中直接读写该字段的代码。 [位姿声明](../include/livo_atlas/mapping/pose_snapshot.h#L16) |
| `LoopAdmissionInput::query_id` | `query_submap_id` | 写入的是发起查询的子图 ID。同一条归档记录里另有 `task_id` 标识这次调度，两个序号独立。 [构建回环输入](../src/pose_graph/pose_graph.cc#L400) · [写归档](../src/io/loop_closure_store.cc#L390) |
| `max_factor_residual` | `max_whitened_residual_norm` | 准入条件实际比较每个里程计或回环因子的最终白化残差范数。阈值无量纲；米和弧度有各自的诊断量。 [计算](../src/optimization/optimizer.cc#L67) · [比较](../src/loop_closure/loop_admission.cc#L147) |

### 成员状态、函数参数和局部变量

两轮都遇到 `publication_`。在 `GaussianMapping` 中它指向有独立线程的对象，建议叫 `render_dispatcher_`。在 `PoseGraph` 中它存储一份可被取走的提交，建议叫 `pending_commit_`。同一类的 `awaiting_delivery_` 记录提交还在等待确认，建议叫 `awaiting_commit_ack_`。

| 现名 | 建议 | 调用处变得清楚的地方 |
| --- | --- | --- |
| `PoseGraph::publication_`、`awaiting_delivery_` | `pending_commit_`、`awaiting_commit_ack_` | `TakeProgress()` 取走数据就清空槽位。布尔量要等系统应用提交并完成回调后才清除，两者在此期间可以分别为空和为真。 [取走和确认](../src/pose_graph/pose_graph.cc#L212) · [系统应用](../src/core/livo_system.cc#L759) |
| `ValidateLoopCommit()` 的 `a`、`b`、`n` | `dispatch_poses`、`current_poses`、`dispatch_frame_count` | 提交时允许多出关键帧，派发时已经存在的位姿前缀必须匹配。读者可以从名称判断比较方向。 [版本与前缀检查](../src/pose_graph/loop_commit.cc#L69) |
| `Optimizer::raw_poses_`、`OnlineSubmapArchive::raw_poses_` | `odometry_poses_` | 两者都写入 `odom_from_body`。使用者能直接区分前端里程计位姿和后端优化位姿。 [优化器](../src/optimization/optimizer.cc#L97) · [归档](../src/pose_graph/online_submap_archive.cc#L29) |
| `VIOManager::grid_num` | `cell_types_` | 元素保存视觉地图、点云或未知这三类标记。读取 `cell_types_[i]` 表达第 i 格的类别。 [声明](../include/livo_atlas/frontend/vision/vio.h#L103) · [写入和使用](../src/frontend/vision/vio.cc#L776) |
| `InitializeImu()` 的 `gyr_acc` | `angular_velocity` | 直接取自 `imu.angular_velocity`，用来更新平均角速度。`acc` 容易让人代入角加速度。 [赋值和累积](../src/frontend/imu/imu_processor.cc#L125) |
| `Feature` 构造参数 `_point`、`_patch` | `landmark`、`owned_patch` | 两个都是裸指针，但生命周期相反。特征借用地图点，接管图像块数组并在析构时释放；建立观测的调用处能看到所有权移交。若改用智能指针表达所有权，应单独审查构造和复制语义。 [构造与析构](../include/livo_atlas/frontend/vision/feature.h#L47) · [移交图像块](../src/frontend/vision/vio.cc#L898) |
| 两个 `Camera::Project(point)` 的 `point` | 三维入参用 `camera_point`，二维入参用 `normalized_point` | 三维重载先除以深度，二维重载接收归一化平面坐标，输出才是像素。 [接口](../include/livo_atlas/camera/camera.h#L29) · [针孔投影](../src/camera/pinhole_camera.cc#L29) |
| `LivoNode::PublishResult(..., elapsed, ...)` | `frontend_seconds` | 计时从进入到离开 `frontend_.Process()`，着色、写盘和 ROS 发布都发生在它之后。 [计时与回调](../src/core/livo_system.cc#L563) · [节点接口](../include/livo_atlas/app/livo_node.h#L68) |
| `SensorQueueStats::combined_peak` | `sampled_combined_peak` | 采样时取“分发队列待处理数＋系统缓冲数”的最大值。它描述采到的峰值，IMU 还计入传播缓冲区。 [采样](../src/sensor/sensor_dispatcher.cc#L137) · [输入口径](../src/core/livo_system.cc#L182) |
| `TransportCounters::lost` | `observed_message_losses` | ROS1 累加同一发布连接上向前跳过的序号，ROS2 累加中间件报告的事件。监测能力取决于接入端，零表示没有观测到丢失。 [Noetic](../src/ros1/livo_node.cc#L39) · [Humble](../src/ros2/livo_node.cc#L44) |
| `OnlineGaussianMapper::acknowledged_map_` | `acknowledged_map_sequence_` | 这是序号。`kMapWritten` 后先保留待确认快照，只有 `kMapCommitted` 回复到达才推进这个值。 [两种回复](../src/gaussian/submap_scheduler.cc#L464) |
| `OnlineGaussianStats::effective_training` | `effective_training_jobs` | 一次符合深度监督、有效梯度和参数更新等条件的训练任务只加一。 [计数位置](../src/gaussian/submap_scheduler.cc#L386) |
| `Publish(path, replace, write)`、`Task::OnDependenyCompleted()` | `WriteRecordAtomically(path, replace_existing, write_record)`、`OnDependencyCompleted()` | 前者在同目录写临时 YAML 再重命名为正式记录。后者是线程池内部拼写错误，改拼写即可。 [归档写入](../src/io/loop_closure_store.cc#L37) · [依赖完成通知](../src/common/task.cc#L95) |

### 单独验证的数据表示

- **同一个命令字段传了三种序号。** `OnlineGaussianMapper::Command::state_sequence` 在清理资产时取已确认的地图序号，在保存评测时取评测序号，在保存状态时取映射器状态序号。建议让相应命令分别携带 `map_sequence`、`evaluation_sequence`、`status_sequence`。这是对命令数据的调整，要逐条核对生产、传输和应答，尤其是清理请求现有的 `map_sequence` 协议键。 [三处赋值](../src/gaussian/submap_scheduler.cc#L182) · [清理请求](../src/gaussian/submap_commands.cc#L304) · [评测应答](../src/gaussian/evaluation_scheduler.cc#L107)
- **PCL 存储字段有特定协议。** Livox 的纳秒偏移换算为毫秒后存入 `Point::curvature`；同步器切分点云时还会调整时间原点。建议算法读写处用 `PointTimeOffsetMs` / `SetPointTimeOffsetMs` 标识含义，保留 PCL 点类型的存储布局与时间换算。 [写入](../src/sensor/lidar_preprocessor.cc#L103) · [切分与重定位](../src/sensor/synchronizer.cc#L107)

### 采用和验证的顺序

Cartographer 的 `last_dispatched_time_` 和 `num_finished_nodes_` 都指出了事件发生在哪一步；在只有一种回调含义的队列中，类型名 `Callback` 已经足够。对应到本工程，变换标明方向，原始数值在单位易混时标明单位，跨线程标志写清“什么已发生”，计数器写清“每次加一代表什么”。类型或紧邻的公式能说明含义时，`fx`、`fy`、像素 `u/v` 和局部雅可比 `J` 可以保留。类数据成员、结构体字段和局部变量沿用项目现有 Google C++ 约定。[Cartographer 有序队列](https://github.com/cartographer-project/cartographer/blob/master/cartographer/sensor/internal/ordered_multi_queue.h) · [Cartographer 异步约束构建](https://github.com/cartographer-project/cartographer/blob/master/cartographer/mapping/internal/constraints/constraint_builder_3d.h) · [Google C++ 变量命名](https://google.github.io/styleguide/cppguide.html#Variable_Names)

1. **先做不改变接口行为的改名。** 优先整理局部变量、函数参数和私有成员。每次沿一条调用链核对赋值和使用；后端确认状态对应现有的[提交确认测试](../tests/pose_graph/pose_graph_integration_test.cc#L160)。
2. **再迁移公开 C++ 接口。** 三个发布相关类的名称可先一起审定，实现时按地图、轨迹、渲染三条链路分别提交。每条链路连同配置、回调、头文件和 SDK 消费者一起迁移。前端及后端公开字段按各自模块提交，保留既有 YAML 键、ROS 消息、归档字段及日志解析契约。[外参及前端测试](../tests/frontend/frontend_test.cc) · [外部 SDK 消费者](../tests/installed_admission_consumer/main.cc)
3. **把数据表示改动单独验证。** 对高斯命令覆盖三种序号各自的请求及应答，对点内时间覆盖不同驱动和跨图像切分；实际改动后再用 Retail 和 CBD 已有数据比对输入计数、关键帧和位姿版本。[高斯测试](../tests/gaussian) · [同步测试](../tests/frontend/synchronizer_test.cc)

## 历史迁移记录

下面的名称和验证对应当时的整理阶段。[历史验证](p4-naming-validation.md)

### 已实施的整理方向

| 旧名称或位置 | 当前名称或位置 | 职责 |
|---|---|---|
| `runtime/` | `core/` | 普通C++系统入口、调度和组合 |
| 原基础定义 `core/` | `common/` | 共享状态、数学类型与数学运算 |
| `MappingSession` | `LivoSystem` | 组织输入、同步、前端和结果消费 |
| `MappingAdapter` | `ros1::LivoNode` / `ros2::LivoNode` | 各版本ROS节点接口 |
| `ResultPublisher` | `LivoPublisher` | 发布里程计、轨迹、点云、图像、标记和TF |
| `ImuMeasurement` | `Imu` | IMU采样值；缩写按项目Google命名约定处理 |
| `ImageMeasurement` | `TimedImage` | 时间戳和图像 |
| `PointCloudMeasurement` | `TimedPointCloud` | 时间戳和规范化点云 |
| `OutputProcessor` 中的点云处理 | `mapping/CloudColorizer` | 点云累积、投影和着色 |
| `OutputProcessor` 中的COLMAP图像准备 | `io/` | 导出需要的去畸变图像 |
| `internal/legacy/` | 按职责合并后移除 | 消化旧别名与包装，不把兼容大头文件直接搬入common |

构建目标同步迁移：`livo_atlas::core` 现在是承载完整LivoSystem的物理库，
显式依赖前端、同步、预处理、着色与I/O；common只承载共享定义，没有单独物理库。

### 用户明确保留的名称

以下六个类型保留原有名称、拼写和大小写，此约束优先于通用命名建议：

- `VIOManager`
- `Frame`
- `Feature`
- `Pose6D`
- `SubSparseMap`
- `VOXEL_LOCATION`

整理文件归属、命名空间和兼容头时仍保留这些类型名。职责通过目录和注释说明，
例如SubSparseMap仍表示当前视觉跟踪使用的数据，不因此将其定义为后端持久子地图。

### 其他已实施的组件和数据类型

| 旧名称 | 当前名称 | 根据实际职责判断的原因 |
|---|---|---|
| `Preprocess` | `LidarPreprocessor` | 处理雷达点云过滤、按线组织和特征分类 |
| `ImuProcess` | `ImuProcessor` | IMU初始化、传播和点云去畸变；与当前文件名一致 |
| `pointWithVar` | `PointWithCovariance` | 携带多个坐标系中的点和协方差，不是单个标量方差 |
| `Warp` | `PatchWarp` | 图像块仿射变换及搜索层级 |
| `VOXEL_POINTS` | `VisualVoxel` | 体素内的视觉地图点集合及其现有所有权 |
| `VoxelOctoTree` | `VoxelOctreeNode` | 实例表示八叉树节点，包含八个子节点和平面 |
| `orgtype` | `LidarPointAttributes` | 雷达点的距离、邻域几何和特征分类 |
| `PointToPlane` | `PointPlaneMatch` | 点与平面对应关系及残差计算所需数据 |
| `SynchronizationResult` | `SyncStatus` | 返回等待、就绪、丢图、无效点云等状态，没有结果数据载荷 |

内部辅助类型优先留在实际使用的组件中；不为每个小结构体新建文件。
`DS_POINT` 和只有声明、没有使用的旧智能指针别名已移除；实际使用的FramePtr保留。

`State` 已命名为 `FilterState`，表示包含逆曝光、偏置和重力的19维前端滤波状态；
字段、状态顺序和运算语义保留。

### 配置、文件和成员保持对应

| 旧名称 | 当前名称或位置 |
|---|---|
| `SessionOptions` / `runtime/options.h` | `SystemOptions` / `core/system_options.h` |
| `MappingOptions` / `runtime/mapping_options.*` | `LivoConfig` / `core/livo_config.*`；完整应用配置，包含系统配置与接入设置 |
| `NodeParameters`、`NodeOptions` | `LivoConfig`，ROS 参数入口为 `ros1/livo_config.h` 和 `ros2/livo_config.h` |
| `PreprocessOptions` | `LidarPreprocessorOptions` |
| `ResultWriter` / `io/result_writer.*` | `LivoExporter` / `io/livo_exporter.*`；轨迹、记录、点云、图像与COLMAP文件导出 |
| `OutputOptions` | `ExportOptions` |
| `OutputProcessorOptions` | `CloudColorizerOptions`，仅含相机、模式、间隔与最小着色距离 |
| `PreparedOutput` | 已移除；直接传递彩色云指针，导出器内部准备COLMAP图像 |
| `app/mapping_main.cc` | `app/livo_main.cc` |

文件归属也同步核对：`frontend/imu_propagation.*` 归入 `frontend/imu/`，
`frontend/image_options.*` 的视觉配置校验归入 `frontend/vision/`。
ROS1根测试目录中的节点/转换测试移入 `tests/ros1/`，与ROS2的对应测试保持一致。

新增或实际重命名的类使用对应snake_case头/源；明确保留的类型不会因这一通用规则机械改动文件名。
配置读取函数、成员名、测试和安装消费示例随实际迁移一同更新。
`LivoConfig` 的命名表示完整应用配置；`SystemOptions` 等Options表示具体组件的构造选项。
ROS参数键、话题、消息字段、坐标系及现有运行入口属于外部运行接口，单独于C++名称迁移管理。

### 需要明确职责后再处理的内容

`VoxelMapManager` 同时持有体素地图、建立点面对应、执行LiDAR状态估计和维护滑动地图。
直接改成VoxelMap会把估计职责藏起来。先保留完整职责说明；需要拆分时再明确
LiDAR更新组件与局部体素地图的边界，避免本轮命名整理演变成另一轮估计流程重构。

`SensorSynchronizer`、`FrontendResult`、`RigidTransform`、`Camera`、`PinholeCamera`、
`EquidistantCamera` 和 `VisualPoint` 目前结合其模块位置已能表达含义，不需要为统一前缀而改名。

`MeasurementGroup` 已改为 `UpdateMeasurements`，强调它对应一次前端更新；
`SynchronizedMeasurements` 已说明同步含义，不必单纯为了缩短而换成Packet等更模糊的名称。
其 `lio_vio_flg`、`pcl_proc_cur`、`pcl_proc_next` 已改为 `update_kind`、`current_cloud`、`next_cloud`，
保留时间切分、游标更新和消费顺序。

`Frame` 的旧坐标缩写已调整：`w2c` 返回的是像素，`w2f` 才返回相机三维坐标。
保留Frame类名；前者已改为 `WorldToPixel`，后者改为 `WorldToCamera`；
`c2f` 对应 `PixelToBearing`，`f2w` 对应 `CameraToWorld`，`pos` 对应 `CameraPositionInWorld`。
保留矩阵方向与运算正文，避免后续后端、COLMAP或3DGS接入时混用像素与三维坐标。

### 命名之外已核对的约定

- 原全局算法类型已迁入 `livo_atlas`，ROS类型继续使用ros1/ros2子命名空间。
- 公开头已移除全局 `using namespace`，以实际依赖的规范头和限定名称替代兼容大头文件。
- 单位和坐标方向进入注释与接口约定：`curvature` 当前实际保存点内时间偏移（毫秒），
  属于PCL存储兼容字段；清理时明确访问含义，不能把它误当作几何曲率或顺带改变点布局。
- IMU进入系统前与前端处理时的时间修正阶段不同；明确入口契约，不借重命名改变两次量化、
  driver fix、曝光或时间偏移顺序。
- `RotMtoEuler`、`StatesGroup`、`V3D` 等旧包装与别名已删除，调用方使用同一份规范实现。
- C++ `patch_pyrimid_level` 已更正为 `patch_pyramid_level`，外部既有参数键保留。
- 更新CMake、公开include、安装导出、现有测试和当前文档；历史验证报告保留原始名称。
- 命名迁移不改变算法公式、常量、数组/状态顺序、对象所有权与有效期，也不引入新插件层。
