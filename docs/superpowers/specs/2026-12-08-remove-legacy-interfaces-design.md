# 收敛 LIVO Atlas 的旧接口

本轮在 `6b36bf7` 上继续收敛六处兼容入口。应用和 SDK 直接调用现有实现。依次迁移薄包装、在线配置、同步数据、子地图通知和 SDK 链接目标，每批作本地提交。

## 接口迁移

| 旧入口 | 当前入口及迁移内容 |
| --- | --- |
| `LivoSystem::ProcessNext()` | 直接调用 `Update()` 并使用同一回调。ROS 处理循环调用 `ProcessSensors()`。 |
| `RunLoopTask(task, options)` | 使用 `LoopClosure(options).Run(task)`。异步 `PoseGraph` 通过 `PrepareLoopQuery()` 和 `ScheduleLoopQuery()` 调度。 |
| `loop_closure.options_file` | 在线读取 `backend.yaml` 的 `loop_closure.search`、`registration`、`admission`、`geometry` 与 `pose_graph`。旧文件的 `graph` 字段归 `pose_graph`。离线 `livo_atlas_propose_loops --config` 使用 `ReadLoopAdmissionOptions()`。 |
| `SynchronizedMeasurements`、`UpdateMeasurements` | `SensorSynchronizer::TrySynchronize(buffers, estimate_time, update)` 接收当前估计时间，输出一个 `SynchronizedUpdate`。`SensorSynchronizer` 持有初始 LiDAR 锚点和余点，`Frontend` 持有估计时间。独立 `ImuProcessor::Process()` 返回本次到达的估计时间。 |
| `SetOnlineSubmapCallback()`、`OnlineSubmapUpdate` | 使用 `SetOnlineSubmapDeltaCallback()`、`OnlineSubmapDelta`。追加交付关键帧、解析后的位姿和前沿，封存交付修订，优化交付新快照和位姿修正。SDK 所有者线程按需调用 `GetPoseSnapshot()`。 |
| `livo_atlas::backend`、`livo_atlas::loop_backend`、`livo_atlas::online_backend` | 改链接 `livo_atlas::optimization`、`livo_atlas::loop_admission`、`livo_atlas::core`，统一前两个物理库的文件名。Noetic 的 catkin 清单使用新的物理库名。外部工程需要在新安装前缀重新编译和链接。 |

## 回调与数据边界

子地图提交在 `LivoSystem` 的所有者线程交付。几何、轨迹和高斯消费者接收同一条增量通知。几何和轨迹 worker 在收尾时更新到系统的最后提交前沿，高斯索引在位姿提交时校验新版本及已优化帧范围，并按新位姿更新分组。保留各数据段的覆盖、失败和资源预算检查。

归档读取继续根据已声明的格式版本处理历史数据。在线参数收敛只移除 ROS 配置中的文件选择分支，离线读取器继续服务命令行工具。已使用 `options_file` 的部署先迁移参数值，再升级节点。

## 验收

每批编译相关公开头和调用用例。用既有测试覆盖同步三种模式、首帧参考时间、跨扫描余点、IMU 初始化及去畸变。增量通知覆盖关键帧追加、封存、优化提交、末帧收尾、异常和 Gaussian 位姿索引。

冻结当前 Noetic 产物作为参考。在同步迁移和通知迁移完成后，分别跑完整 Retail_Street 与 CBD_Building_01 原速回放，核对传感器输入、LIO/VIO 更新顺序、轨迹、关键帧载荷、回环结果及最终位姿。异步位姿提交以相同版本的共同位姿和最终快照核对，记录实际回调次序导致的中间尾帧数量差异。

最终在 Noetic、Humble 和独立 CMake 构建安装版消费者，检查规范目标、实际库文件、头文件与运行时加载路径。本地证据在工作空间 `validation/remove-legacy-interfaces`。
