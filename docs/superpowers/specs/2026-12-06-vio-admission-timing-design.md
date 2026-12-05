# VIO 与测量接入分段诊断

以 `6d5b4ed`（生产程序同 `fa1aa56`）为基准，实施已认可的 VIO 分段与接入完成诊断。目标是用粗粒度阶段解释视觉慢帧和输入交付开销，形成下一处优化热点的依据。沿用当前处理线程、调度、算法表达式和有界记录器，默认关闭。

## 方案选择

采用与 LIO 相同的普通数据计时结构：算法方法填写耗时，`LivoSystem` 在成功更新的现有作用域内记录。直接在视觉算法中逐条输出会引入 IO 和上下文耦合；增加通用追踪线程、事件框架或每像素/迭代探针会扩大成本，因此本轮只采用粗粒度结构。接入阶段直接在已有分发器的测量回调外计时。

## VIO 边界与接口

新增 `VioTiming`，六个秒数字段为 `imu_seconds`、`image_preparation_seconds`、`map_retrieval_seconds`、`state_estimation_seconds`、`map_update_seconds`、`visualization_seconds`。所有字段初始为零。

- `vio_imu`：视觉更新中的 `ImuProcessor::Process` 调用。
- `vio_image_preparation`：图像准备、Frame 构造、初始帧状态与网格重置。
- `vio_map_retrieval`：`RetrieveFromVisualSparseMap`。
- `vio_state_estimation`：`ComputeJacobianAndUpdateEkf`，包括现有残差/雅可比与滤波迭代。
- `vio_map_update`：`GenerateVisualMapPoints`，以及可视化之后的 `UpdateVisualMapPoints`、`UpdateReferencePatches`，按两段累加。
- `vio_visualization`：`DrawTrackedPoints` 与启用绘图时的 `ProjectReferencePatches`。

调用顺序、图像克隆/灰度转换、滤波公式和视觉地图更新保持原有语义。视觉计时阶段之和只覆盖上述调用，不声称等于整个 `Frontend::Process`，剩余时间包含输出视图准备等其他工作。

保留 `Frontend::Process(update)`、`Process(update, LioTiming*)` 和旧测量缓冲入口，增加 `Process(update, LioTiming*, VioTiming*)`。保留四参数 `VIOManager::ProcessFrame`，增加第五个 `VioTiming*` 的重载。旧入口转发空计时指针。前端入口重置计时结构，按更新类型选择采样；跳过的视觉更新保持零，不输出成功 VIO 阶段。空图像的已有错误行为不改动，空视觉地图/零匹配阶段可正常计时。

`LivoSystem` 只对成功视觉更新记录六个阶段，使用现有 `update_id` 和 `kind=vio`。LIO 更新不产生 VIO 阶段；关闭模式不读取新增诊断时钟、不生成新样本。`VIOManager` 不直接访问全局记录器。

VIO 阶段的 `time_ns` 由系统在处理后记录时采样，不能据此重建每个算法阶段的精确绝对端点；阶段归属由更新编号确定，耗时由算法内采样。下述接入完成记录则显式保存实际返回端点，用于跨线程时间配对。

## 测量接入边界

新增 `lidar_admission`、`imu_admission`、`image_admission`。在队列锁外、紧接 `on_measurement_` 调用前采样开始，回调正常返回后立即采样结束，再记录耗时和真实结束时刻。返回 false 的接入尝试也已完成，记录后沿用现有拒绝计数；抛异常则原样传播，不产生该次完成样本。空队列、背压延后与未分发失败不产生接入样本。

原有队列排队计时继续止于回调调用之前。接入开始在排队样本写入之后，二者之间的记录器与调用准备间隔可以单独重建。接入包含 LiDAR 预处理等已有逻辑；`lidar_preprocess` 是其子区间，不能重复累加。ROS 消息转换发生在入队之前，不属于此接入区间。接入样本使用编号零、类型 none。

使用同一传感器 FIFO 序列、真实采样时刻与持续时间配对入队、排队结束及接入完成。工具报告排队、分发后间隔、回调耗时与入队到完成的分布，核对时间单调与数量；正常回放无拒绝/异常，三组记录应与输入计数匹配。它们是墙钟区间，不能直接当作 CPU 占用。

## 验证与交付

先用原有接口添加缺少 VIO/接入阶段的失败回归，再实现最小接口。测试覆盖真实视觉跟踪下计时与旧入口的状态/协方差/图像/地图行为一致、空地图与零匹配、跳过更新、结构重用清零、更新关联和默认关闭。接入测试覆盖三传感器、正常拒绝、异常、背压与空队列，使用回调内标记保证时刻边界，不用睡眠或严格耗时门限。

Noetic 与 Humble 构建和运行相关回归，检查 SDK 头/入口兼容。保存原程序源码与库摘要；使用独立源码快照回放完整 Retail 与 CBD 前 119 秒，各比较新版开关以及旧版输出，核对输入、滤波、轨迹、关键帧、回环和最终位姿。开启须零丢失且阶段/接入关联完整。新增记录预估仍小于 262,144 上限，以实际计数验收。

从成功 VIO 更新中分析 P95/P99 慢帧的阶段占比，并列出接入、排队及新增诊断的观测成本。只据实提出下一处优化点，本轮不顺带改变算法。设计、计划、结果文档与生产改动本地提交，清理本轮临时构建和帧负载，保留原始 bag 与原始采样证据。只改 `livo-atlas`，遵循 Google C++ 风格，无 Pimpl、无新配置项，函数实现之间留空行。
