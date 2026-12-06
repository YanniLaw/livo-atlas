# 后续优化与工程改造建议

跨电脑复用的 SDK、双 ROS 测试、安装消费者、几何基准及可选回放入口已整理为
[工程回归工具](regression-tools.md)。两次 Humble 完整 bag 回放已通过，
[验证记录](humble-full-validation.md)包含同环境重复性和跨 ROS 数值差异。
跨环境首次分歧及 Eigen 版本效应已完成 [单变量诊断](cross-ros-numerics.md)。
构建依赖、线程预算记录及回归工具两项边界已收尾，见 [工程回归工具](regression-tools.md)。
联合渲染邮箱竞争路径与日志布尔词尾校验已收尾，后续已完成
[真实 GPU 与双 ROS 全链路验证](gpu-slam-validation.md)，并修复 Humble 预览接收工具的
数值类型转换问题。[双 ROS 正常退出](graceful-shutdown-validation.md)已完成 STOPPED
接收、暂停仿真时钟、启动取消及末段重复信号验证。
重复信号与超时报告的直接断言也已补齐。[在线留出评估](gaussian-online-evaluation.md)
已实现训练前冻结、完整训练历史隔离、独立查询、封口调度、固定指标及资源验收。
[最终快照评分](gaussian-heldout-scoring.md)支持与在线共用C++空间选块内核；
完整Noetic配对验证见[空间留出对照](spatial-heldout-comparison.md)。
随后完成[固定预算采样与空洞诊断](controlled-gaussian-sampling.md)：每次150次训练/3000步，
覆盖收益保留，但单块SSIM与共同深度L1存在取舍。随后完成
[预留比例参数化与六次敏感性验证](gaussian-coverage-ratio.md)：25%提供联合质量折中，
单块SSIM仍有损失。随后完成[定额替换与十次同版本对照](gaussian-seed-replacement.md)，
uniform原有覆盖保留明显改善，但未恢复单块SSIM且有深度代价，默认仍为uniform/resample；下一项先诊断覆盖与纹理冗余的关系。
随后完成[CBD Building第二场景复验](cbd-building-sampling.md)：85次训练/1700步、五条件各两次，
覆盖保留收益复现，单块SSIM/共同深度代价扩大；补齐归档相机容差与原生准备器的一致性。
已补齐[有界种子诊断](gaussian-seed-diagnostics.md)：真实像素/XYZ、历史稀疏支持及120步参数变化，
双场景各一批点的12次追踪核验通过。随后完成[均值/尺度冻结试验](gaussian-optimization-ablation.md)：
双场景三条件各两次完整前缀训练，冻结均值或尺度均降低画质与覆盖，并增大共同深度误差；
不采用完全冻结，不改默认。随后完成[正均值学习率减半试验](gaussian-means-rate.md)：
复用八份经源指纹验收的原率/零率归档，仅新增四次训练；半率仍降低画质、覆盖及共同深度表现，
保留原率，不继续本轮网格搜索。随后完成[有界覆盖诊断](gaussian-coverage-diagnostics.md)：
两个开发查询的四次诊断，记录实际选点/预渲染掩码与保留集合，重建投影和GPU渲染。
多数最终空洞附近缺少4像素邻域中心，但约97%空洞也缺查询深度，不能确定唯一成因。
随后完成[全量候选与实际种子对照](depth-candidate-support.md)：复用四份模型，新增训练/渲染为零。
4像素邻域中约76%–80%空洞附近有输入候选，但窗口内实际种子仅约4%–7%；采样支持损失代理
显著，仍不能证明因果或直接加点。已开始[固定预算二维分层采样对照](stratified-seed-sampling.md)：
审查修正后438项回归、静态304批重放、16次完整前缀训练及独立审计通过。分层提高覆盖/PSNR，
但SSIM和原有覆盖保留变差，共同深度收益依赖场景/策略，保持默认不变；
随后完成[固定共同覆盖纹理诊断](common-coverage-texture.md)：复用16份归档，无新增训练/渲染，
审查修正后454项Python/CUDA回归及33查询独立审计通过。共同weak的SSIM均下降，CBD部分strong改善；
全图MSE收益主要来自新增覆盖，并被丢失覆盖部分抵消。补齐旧split/静态来源复查。
随后完成[仅对补入点分层的对照](stratified-additions.md)：保留 flat 基底和移除顺序，
两场景联合覆盖约增加 0.12/0.09 个百分点，共同弱梯度 SSIM 和深度 L1 均改善。
Retail 的[两对 Noetic 整包回放](noetic-stratified-additions.md)均完成前端、回环、在线训练和封口。
两对联合覆盖分别增加 0.40 和 0.38 个百分点，共同弱梯度 SSIM 均上升，深度 RMSE 方向相反。
候选的全部训练 P95 首对高 8.20 ms、反序对低 1.29 ms，两次封口均约长 0.9 秒。
随后完成 [Retail 深度定位与 CBD 在线整包复验](cbd-noetic-stratified-additions.md)。
Retail 65 号视角的互换试验定位到所属子地图 4 的模型。CBD 联合覆盖增加 0.15 个百分点，
共同弱梯度 SSIM 增加 0.00866，共同深度 RMSE 降低 10.04 mm，封口相差约 0.04 秒。
随后完成 [Retail 遮挡区域深度诊断](retail-depth-visibility.md)。25、65 号多帧支持的高误差
像素上，分层补点的近层权重增加，且加权中位数使误差增大。后续用独立视角和多帧支持度
评估近层几何与权重。
随后完成 [双场景多帧深度支持复验](multiview-depth-support.md)。两种邻域下，参考层重复支持且
近层未重复的像素中，三对单块和联合的 L1/RMSE 均下降。正平方误差增量在该组以外更集中，
后续优先评估深度标签可见性，并定位仍退化的视角。
已将多帧支持接入[离线评分命令](gaussian-depth-support.md)，六份归档与既有 CPU 结果一致。
Retail 1 号的净增量集中在扩大邻域后显现近层竞争的像素。CBD 73 号在两种半径均支持的
像素上仍有增量，主要由渲染深度向远处移动贡献。
[CBD 73 号互换试验](cbd-73-depth-attribution.md)定位到所属块 7。固定四种组合共同覆盖
的 557 个标签，只换块 7 增加 172.84 m² 平方误差。高误差射线上，块 7 的远层权重由
12.64% 增至 36.09%。[不透明度对照](cbd-opacity-ablation.md)将其中 26 个高斯降至原值的
75%。73 号的 565 个目标标签 RMSE 下降 15.7 mm，全部共同深度标签的 RMSE 上升 0.7 mm。
65 号丢失 11 个图像覆盖像素，原有深度标签均保留。结果用于局部权重诊断。
[遮挡区域射线归因](cbd-73-occlusion-attribution.md)复算了 44 条退化、1 条丢失覆盖及 19 条
对照射线。退化射线的近层权重和层内加权深度变化合计解释 95.9% 的正平方误差增量，43 条
在 4 px 内同时获近层和参考层重复支持。下一项深度监督试验先核对独立视角的像素可见性。
[留出视角像素级复验](heldout-pixel-visibility.md)覆盖两袋 23 个主视角。另一组帧只在约
0.81% 和 1.54% 的标签上给出明确判定，同像素规则的 26 个标记均缺少可复核证据。深度监督
配对训练前先扩大同一可见表面的复核覆盖。
[同层三角补投影](triangle-depth-visibility.md)将明确复核比例提升到 2.73% 和 5.93%，
新增几何证据主要支持参考层。两个开发视角的边界补点超容差比例为 14.13% 和 29.65%，
59 个前景标记均缺纯实测复核，深度监督配对训练仍待更可靠的边界证据。
[高斯观测深度损失消融](gaussian-depth-loss-ablation.md)复用四份 0.05 归档并配对运行
四份 0.0。关闭已有损失后，Retail、CBD 的共同深度 RMSE 平均增加 139.0、97.9 mm，
联合覆盖增加 0.30、1.16 个百分点。0.05 作为几何优先的比较基准。
[0.025 中间权重对照](gaussian-depth-midpoint.md)重算了三档权重、两个种子的共同标签。
相对 0.05，CBD 的共同深度 RMSE 平均增加 2.2 mm，Retail 增加 45.6 mm，联合覆盖增加
0.384 和 0.144 个百分点。Retail seed 1 的 SSIM 略降，四个配对中三组达到折中口径。
同环境精确回归与跨环境数值对照继续分开解释；3DGS、长距离数据、ARM 实机等方向保留如下。

C4c 对照基准为 `2318335`。该阶段已用 Noetic 跑通几何回环、在线高斯训练和封口的配对回放。
以下记录待推进项和工程改造建议。[C4c 验证](p6-03c4c-validation.md)

## 后续 3DGS 优化

| 方向 | 交付和验收 |
| --- | --- |
| 在线留出画质与指定相机渲染 | 基础链路已实现，见[完整对照](spatial-heldout-comparison.md)。[设计](superpowers/specs/2026-11-26-online-heldout-evaluation-design.md)：训练前冻结 manifest，普通训练、重建及恢复均禁止使用留出数据；对在线封口快照与最终模型评分，按同源查询对比 `uniform`/`coverage`。首轮沿用 Retail_Street |
| 自由视角浏览与高斯地图导出 | 已支持 CPU 导出、SuperSplat 离线浏览及两块互补选取。Noetic 和 Humble 共用 Qt 入口。自由相机单独启用时在一轮内容作业后可派发。松手后的最终视角可根据匹配的过期通知提前重试一次，保留限频与 500 ms 超时兜底。[PLY 导出](gaussian-ply-export.md) · [选块对照](gaussian-pair-coverage.md) · [在线自由相机](gaussian-online-free-camera.md) · [交互对照](gaussian-interactive-viewer.md#过期通知对照) |
| 画质和几何一致性 | 从留出视角定位空洞、重影和跨块接缝。测得有效密度不足时，试验定额内增密与裁剪，同时核对共同深度误差、显存和训练延迟 |
| 跨场景与真值复验 | 有合适数据时补测不同光照、动态物体及重访。使用有真值的路线评估轨迹误差、回环误检和留出视角画质 |
| Humble GPU 全链路 | 已完成本机共用 worker 的完整 bag 训练、回环修正、ROS2 接收及封口，[记录](gpu-slam-validation.md)包含复现步骤；[正常退出通知](graceful-shutdown-validation.md)也已验证，后续补其他电脑复验 |
| 长时地图与续建 | [终态报告](superpowers/plans/2026-11-29-gaussian-failure-publication.md)记录故障和历史前沿。[按需读取](superpowers/plans/2026-11-29-gaussian-catalog.md)、[跨进程续训](superpowers/plans/2026-11-29-gaussian-resume.md)和[历史位姿重绑](superpowers/plans/2026-11-29-gaussian-rebinding.md)已用 CBD 验证。[真实回环重访](superpowers/plans/2026-11-29-gaussian-revisit.md)、[历史双块](superpowers/plans/2026-11-29-gaussian-revisit-pair.md)和[深度约束选块](superpowers/plans/2026-11-30-gaussian-revisit-depth.md)对照了覆盖、深度与读取量。Retail 的两段重访沿用 CBD 规则，实测逐帧切换的误差收益和读取代价。[Retail 复验](superpowers/plans/2026-11-30-gaussian-revisit-retail.md) |
| P6-04 高斯辅助定位 | 先记录基于确认地图的位姿诊断，再用有真值的退化场景对照收益，结合已有视觉量测的相关性考虑估计器接入 |

历史查询及已验证快照的选中块渲染可按需读取高斯参数。CBD 和 Retail 的三段深度选块查询
打开训练观测文件的次数为零，资产读取返回量降低约 98.85%。[轻量渲染读取](superpowers/plans/2026-11-30-gaussian-render-loading.md)

CBD 完整回放验证了在同一 SLAM 会话内更换 Gaussian worker。原节点在交接期间持续估计，
新 worker 以原会话的确认前沿继续渲染、训练和持久化。整个 LivoSystem 从档案续建还需要恢复
前端和位姿图。[同一会话的 worker 断点恢复](superpowers/plans/2026-11-30-gaussian-worker-restart.md)

CBD 封口档案通过关键帧、位姿图、几何子地图与 Gaussian 的统一边界核验，恢复方案列出了
同步器、滤波和局部地图必须补存的状态。[LivoSystem 档案冷读](superpowers/plans/2026-11-30-slam-checkpoint-readback.md)

在线留出和自由视角查看可以共享一个指定相机的渲染入口。地图质量优化按留出结果选定首个问题。
[在线 Gaussian 边界](online-gaussian.md) · [C4b 留出结果](p6-03c4b-validation.md) ·
[阶段路线](superpowers/specs/2026-11-08-online-submaps-design.md#p6-01-之后的阶段路线)

## ROS 执行器与后端线程

两端共用 `src/app/livo_main.cc`。Noetic 用 `ros::AsyncSpinner`，Humble 用
`MultiThreadedExecutor` 接收消息。`LivoNode` 的回调转换测量后调用 `LivoSystem::Enqueue()`。
共用处理线程通过 `LivoSystem::ProcessSensors()` 推进系统内部的 FIFO、同步和前端。
位姿图提交触发同一线程直接调用
`LivoSystem::HandleBackendReady()`。
启用相关功能后，`PoseGraph`、`OnlineGaussianMapper`、Gaussian 预览输出、轨迹和几何地图输出
各有后台线程。GPU 训练另由 Python worker 进程执行。编译支持时，LIO 和 VIO 内部还会并行计算。
[共用主入口](../src/app/livo_main.cc) · [Humble 节点](../src/ros2/livo_node.cc) ·
[回环所有权与停止](online-loop-backend.md#sdk-所有权与停止)

[共用 SLAM 处理流程设计](superpowers/specs/2026-12-01-slam-processing-design.md) ·
[实施计划](superpowers/plans/2026-12-01-slam-processing.md) ·
[双 ROS 与整包回放验证](slam-processing-validation.md)

[传感器分发设计](superpowers/specs/2026-12-01-slam-dispatch-design.md) ·
[实施计划](superpowers/plans/2026-12-01-slam-dispatch.md) ·
[双 ROS 与反序回放验证](slam-dispatch-validation.md)

共用 `app::LivoNode` 持有原生 ROS 订阅、发布器、系统和可选输出。`main()` 读取配置后通过节点
启停在线 SLAM，收尾由节点按顺序交付。
[节点所有权设计](superpowers/specs/2026-12-02-livo-node-ownership-design.md) ·
[实施计划](superpowers/plans/2026-12-02-livo-node-ownership.md) ·
[双 ROS 与整包回放验证](livo-node-ownership-validation.md)

[节点接入与核心输入边界](superpowers/specs/2026-12-02-livo-input-ownership-design.md) ·
[实施计划](superpowers/plans/2026-12-02-livo-input-ownership.md) ·
[双 ROS、SDK 与整包回放验证](livo-input-ownership-validation.md)

位姿图使用 Cartographer 2.0.0 的 `ThreadPool`、`Task` 和 `WorkQueue`。单线程执行线
依序写入观测及成员修订、调度回环、验收提案并提交正式位姿。几何验证、GTSAM 试算和写入在交接锁外执行。
`LivoSystem` 收取已提交前沿并向 SDK、轨迹、几何地图和高斯输出交付。
[Cartographer 来源与许可](cartographer-scheduler.md) ·
[位姿图与归档](../src/pose_graph/pose_graph.cc) · [系统发布边界](../src/core/livo_system.cc)

线程池和日志迁移后，Noetic 完整回放的轨迹、前端数值输出和原始关键帧与 C4c 均匀采样侧一致。
13 次回环查询均完成，接纳 2 次，位姿版本为 2，13 个高斯子地图完成封口。工作区记录位于
`validation/cartographer-thread-pool-20261122/full-verified-comparison.json`。

C4c 的 Retail_Street 完整均匀侧有 13 次查询，其中 4 次的候选数大于 1。第 12 项任务的
5 个候选验证耗时合计约 809 ms，GTSAM 求解约 6.8 ms。候选并行的收益需要按端到端延迟、
前端负载和内存复测。原始记录位于工作区的
`validation/P6-03c4c-20261122/full-uniform/keyframes/loop_closure/queries/12.yml`。
[候选验证与优化](../src/loop_closure/loop_admission.cc)

### 候选并行

`PoseGraph` 发起的回环查询通过 `Task` 依赖连接准备、验证、汇总和试算。准备任务独占
可变几何缓存，验证任务只读快照。下一批读取几何前，上一批必须全部完成并释放目标快照。
批次上限同时受后台线程数减一和几何驻留数减一约束，单线程池沿相同依赖关系推进。

结果按检索顺序归并，私有试算与几何复核由单个后续任务执行。`PoseGraph` 的串行
`WorkQueue` 独占接受历史与正式位姿提交。仍保留一个在途查询和一个最新待查 ID。
完整任务图在短临界区内注册，后续计算在锁外，工作线程无需等待或再次 Schedule。
[回环调度](../src/loop_closure/loop_query.cc)

后端线程池使用 `pose_graph.num_background_threads`，缺省为 4，可设为 6，1 用于单线程回归。
线程池负责归档与回环任务，候选验证复用同一线程池及 `Task` 依赖。
当前预算矩阵的回放与故障注入已完成，见 [线程验证记录](threading-validation.md)。
分段计时已完成，见 [回环计时结果](loop-stage-timing.md)。早期回放加载了线程审计探针，
后续采样发现它显著影响 FLANN 查询，原阶段占比不能直接代表日常运行；数值回归仍有效。

候选并发已确认，端到端延迟尚未显示稳定下降。进一步优化依照各阶段测量推进。本轮已完成
[验证内部剖析与局部查询复用](loop-verification-reuse.md)，完整配对的反向查询次数下降约57%。
已完成 [GICP 协方差剖析与复用](gicp-covariance-reuse.md)，完整配对的协方差数组计算由76次降至40次。
异常估计器子计时已补齐，另做不加载线程探针的 CPU 采样与重复完整对照，见
[采样记录](gicp-cpu-profile.md)。进一步优化依据无探针测量，避免继续追逐审计开销。

已有四次无探针回放的几何准备归因与 owner 交付边界已补齐，见
[几何准备与交付记录](geometry-delivery-timing.md)。缓存逐次记录请求、构建及版本切换；
接纳回环单独记录位姿交付延迟，避免把普通归档发布等待混入其中。
本轮保持3块驻留预算与原有失效策略；跨查询共享仍需单独评估。

随后完成 [几何完整构建累计优化](geometry-build-reuse.md)：未发布临时 builder 直接累计，
公开增量入口保留异常回滚。三组预载真实点云的离线配对显示完整构建中位耗时下降约
36%～39%，一组完整 bag 的数值与归档不变；局部基准收益不代表全系统固定加速。

性能对照为各侧分配同一组至少六个可用逻辑 CPU，
固定前端 OpenMP 预算，对比 1、4、6 个工作线程的回环耗时、前端 P95、实际并发、过期结果
和 RSS。核对候选排序、接纳 ID、位姿版本、旧任务丢弃和停止排空。

## 构建能力与 YAML 运行选择

CMake 根据目标平台选择接入代码和桥接库，YAML 选择本次会话的功能。
同一个节点可启动为纯 LIVO、回环检测或检测加位姿图优化。节点在创建输出目录前校验参数组合。

| 功能 | 编译期 | 运行期 |
| --- | --- | --- |
| GTSAM 位姿图与几何回环 | 常规构建需要 GTSAM 4.2 和 PCL 的 registration、kdtree | `loop_closure.enabled` 控制检测，`pose_graph.enabled` 控制用检测约束优化位姿 |
| 在线 Gaussian | Linux 目标编入 C++ socket 桥接 | `gaussian.enabled` 控制连接和建图，Python worker 在运行时检查 CUDA 等依赖 |
| OpenMP | 工具链探测 C++ OpenMP，按目标链接 `OpenMP::OpenMP_CXX` | 用 `frontend.openmp_threads` 指定并行区预算，1 表示串行 |

[当前 YAML 解析](../src/core/livo_config.cc) · [在线回环配置](online-loop-backend.md) ·
[Gaussian 节点装配](../src/app/gaussian_mapping.cc)

`LIVO_ATLAS_USE_OPENMP` 支持 `AUTO`、`ON`、`OFF`。`AUTO` 以目标工具链实际探测结果为
准，`ON` 要求工具链提供 OpenMP，`OFF` 显式关闭。目标、测试和安装依赖应使用同一探测结果，
涵盖普通 SDK、Catkin 和 Ament。ROS 版本由构建目标选择。

平台相关的选项根据 `CMAKE_SYSTEM_PROCESSOR` 判断目标架构，x86_64 和 ARM 均通过编译器
探测决定 OpenMP 能力。`frontend.openmp_threads` 默认 2，取代配置机器上的处理器计数；
每个前端实例的并行区使用自己的预算。无 OpenMP 时记录串行回退。
架构判断可使用工具链。若添加指令集优化，需核对它与外部 PCL 和 Eigen 的对齐约定。
选项实现沿用项目 CMake 3.16 基线。本机已核对 x86_64 的现有配置，ARM 的配置和运行结果
需要用对应目标环境验证。[当前 OpenMP 设置](../cmake/core.cmake) ·
[PCL 内存兼容回归](../tests/pcl_memory_compatibility_test.cc) ·
[CMake 目标处理器](https://cmake.org/cmake/help/v3.16/variable/CMAKE_SYSTEM_PROCESSOR.html) ·
[FindOpenMP](https://cmake.org/cmake/help/v3.16/module/FindOpenMP.html)

ROS1 配置形态如下。Humble 的参数适配器提供同名字段给共用读取逻辑。
OpenMP 的缺省预算为 2，可按同机基线和目标机器的资源调整。

```yaml
frontend:
  openmp_threads: 2
loop_closure:
  enabled: true
pose_graph:
  enabled: true
  num_background_threads: 4
gaussian:
  enabled: true
```

示例展示功能和线程选择。开启相应功能时按照现有配置提供 keyframes、online submaps、
Gaussian socket 和输出目录。[在线回环参数](online-loop-backend.md#构建与开启) ·
[在线 Gaussian 参数](online-gaussian.md)

## 可以一起收敛的工程问题

- 正常退出流程及报告断言已收尾，见 [退出验证](graceful-shutdown-validation.md)。
- 启动时汇报目标架构、编译能力、有效运行开关和线程数。缺少能力时给出具体依赖和开关名称。
- 从共用 `main` 提取会话装配、轮询和收尾代码，明确线程 join、系统销毁及 ROS publisher 的
  生命周期。改动覆盖两端入口、停止次序及暂停仿真时间下的结果交付。
- 给回环分阶段计时，单列几何读取、候选验证、GTSAM 试算和 `Poll()` 中的持久提交。利用实际
  数据判断下一处开销，对照前端回调尾延迟及后台高水位。

建议先收敛编译能力和运行参数，再验证有界的候选并行。两步各用现有 SDK 消费者、双 ROS
启动检查和 Retail_Street 回放验证。

## 前端输出预算与计时

传感器配置中的 `publish.max_pending_color_points` 限制等待着色的点数，缺省为 2,000,000。相机持续看不到点时，缓存优先保留最近进入的点。启用 `diagnostics.stage_timing` 时，退出日志中的 `colorizer_buffer` 汇报上限、退出时的待处理点数、历史峰值和累计淘汰数。发生淘汰时也会记录这行摘要。

设置 `diagnostics.stage_timing: true` 后，glog 以秒输出以下阶段。回放工具的 `--stage-timing` 会启用该设置，并在 `summary.json` 的 `stage_timing_seconds` 记录统计。

| 阶段 | 计时范围 |
| --- | --- |
| `synchronization` | 准备本次就绪的测量。 |
| `frontend_process` | 调用估计器处理测量。 |
| `cloud_colorization` | 累积待着色点及将点投影到图像取色。 |
| `frontend_export` | 前端提交导出的耗时，含诊断和轨迹写入。异步模式计入产品快照的复制与入队，同步模式计入产品写入。 |
| `export_colmap`、`export_pcd`、`export_image`、`export_debug_images` | 各类产品的生成与写入耗时。异步模式在导出线程上采样。 |
| `export_pcd_finish` | 退出时生成和写入累计点云的耗时。 |
| `frontend_update_total` | 从开始同步到结果回调返回，含关键帧准备和入队。传感器入队等待和前置的位姿图交付各自有独立指标。 |

[计时与预算实施记录](superpowers/plans/2026-12-03-frontend-output-budget.md)

## 异步产品导出

`config/backend.yaml` 默认启用 `output.async_products`。导出线程依次写入图像、PCD、COLMAP 和调试图像。估计日志和 TUM 轨迹在前端同步写入。直接构造 C++ `ExportOptions` 或使用省略该键的配置时，采用同步模式。

`output.max_pending_product_mib` 默认是 64，含队列中和正在写入的任务。这个预算按快照的数据和元数据字节估算。PNG 编码的临时空间与 `pcd_save.interval: -1` 的累计点云单独占用内存。长时间采集时可用正数 `pcd_save.interval` 分段写入点云。

异步导出的 `product_export.yml` 在启动时标记为 `running`，正常排空后标记为 `complete`。预算吃满时已接收的任务会继续写完，导出标记为 `incomplete`。产品写盘失败时停止产品写入，状态记录首个失败原因和任务统计。估计日志、轨迹及位姿图归档可继续完成。

[异步导出实施与验证记录](superpowers/plans/2026-12-03-async-product-export.md)

## 同步器与前端边界

`SensorSynchronizer` 持有 LiDAR 启动时间锚、待交付 VIO 阶段和跨图像保留的点云。等待时，待处理图像继续计入输入队列预算。一次同步交付一份 `SynchronizedUpdate`，`Frontend` 处理后通过 `estimate_time()` 提供实际推进到的时间。C++ 调用方可继续使用 `SynchronizedMeasurements` 入口。

[时序规则、实施计划与验证](superpowers/plans/2026-12-05-synchronizer-frontend-boundary.md)

## LIO 分段计时

`diagnostics.stage_timing` 同时采集 LiDAR 更新的 IMU 与去畸变、点云准备、状态估计和体素地图更新。首次建图所在更新及建图本身各有独立的统计项。Noetic 和 Humble 的回放器把这些阶段汇总到 `summary.json` 的 `stage_timing_seconds`。

[采样范围、复现命令与回放结果](superpowers/plans/2026-12-05-lio-stage-timing.md)

`lio_state_estimation` 进一步记录每帧准备、迭代内匹配准备、点面残差搜索、雅可比与观测权重构建、EKF 求解。各迭代的耗时累加到所属帧，实际迭代次数随该帧记录。

[状态估计分段规则与实测](superpowers/plans/2026-12-05-lio-estimation-timing.md)

默认两线程的基线回放中，点面残差搜索占最慢约 1% 的 LIO 更新总耗时的 49.9% 至 52.5%。两份数据的函数内采样均显示临时数组准备是可单独优化的一段。

[两线程基线、残差搜索采样与优化范围](superpowers/plans/2026-12-05-lio-residual-profile.md)

`EstimateState()` 复用候选残差和命中标志缓冲区，每轮按当前点数重置命中标志。配对回放中，Retail 和 CBD 的残差搜索 P99 分别下降 37.6% 和 40.8%。

[残差缓冲区实现与配对回放结果](superpowers/plans/2026-12-05-lio-residual-buffers.md)

Noetic 原速对照覆盖完整 Retail 和 CBD 前 119 秒。四次回放均收齐输入，LiDAR 和图像输入与发布的计数差在进度采样中保持有界。串行汇集占两份数据残差搜索累计耗时的约 30%。

[原速运行结果与残差汇集采样](superpowers/plans/2026-12-05-lio-realtime-replay.md)

`EstimateState()` 每轮按命中索引读取候选残差，每帧在终止迭代后生成一次完整列表。原速诊断分别将 Retail 和 CBD 的串行汇集 P99 从 1.38 ms 降到 0.43 ms、从 2.43 ms 降到 0.80 ms。

[残差索引实现与验证](superpowers/plans/2026-12-05-lio-residual-indices.md)

CBD 同版复跑的 LiDAR 排队 P99 从 4.39 ms 变为 0.13 ms。匹配采样中，树访问与平面评分占已计时分段约 64%–66%。按线程复用相邻点的根体素后，两段诊断中实际主体素查询减少 53.3% 和 47.9%，逐轮残差摘要一致。

[慢帧归因、查询复用与原速验证](superpowers/plans/2026-12-05-lio-tail-latency.md)

平面评分采样中，协方差与门限计算占已计时分段约 36%–37%，完整结果填写约占 13%。延后填写只能消除约 8.7% 和 5.6% 的重复填写。候选通过了数值与双 ROS 回归，原速反序对照的整步耗时未显示稳定收益，候选实现已撤回，保留多候选与邻体素回归和实验记录。

[平面评分开销、候选试验与反序对照](superpowers/plans/2026-12-05-lio-plane-scoring.md)

`EstimateState()` 按帧重新构造点协方差列表并复用其容量。两份原速对照的估计准备 P99 分别从 1.41 ms 降到 0.97 ms、从 1.86 ms 降到 1.29 ms，数值结果与基线一致。整步收益较小，临时点云联合复用经对照后撤回。保留字段重置及点云元数据回归，记录整步耗时与排队的实际变化。

[临时内存采样、复用范围与原速对照](superpowers/plans/2026-12-05-lio-memory-reuse.md)

雅可比构建每轮复用传播后的 LiDAR 旋转乘积，保留传播状态与内部状态别名时的求值范围。传感器入队锁释放后先通知处理线程，再输出阶段计时。两份原速对照的雅可比 P99 分别从 3.20 ms 降到 2.66 ms、从 4.62 ms 降到 4.00 ms，LIO 整步 P99 下降约 4.8% 和 2.5%。7,195 轮匹配与观测摘要一致，17 组双 ROS 相关回归通过。

[雅可比采样、通知时序与原速对照](superpowers/plans/2026-12-05-lio-jacobian.md)

阶段计时改为有界内存记录，在节点和工作线程停止后统一通过 glog 导出。每条记录保留单调采样时刻、连续序号及 LIO/VIO 更新编号，避免用延后生成的日志时间推断传感器处理顺序。两套回放器检查批次尾标记、计数和丢失，拒绝对不完整采集生成正常阶段分位数。SDK 在所有生产者结束后显式导出。

完整 Retail 与 CBD 前 119 秒的开启模式分别保留 125,905 和 109,352 条记录，零丢失；关闭模式不采集。开关模式与旧版在滤波、轨迹、关键帧、回环和最终位姿上逐项一致。集中导出会增加退出耗时，有界缓存不能覆盖任意长度的诊断；本轮不据此声称整步稳定提速。

[有界计时、SDK 接口、完整性与原速验证](superpowers/plans/2026-12-05-buffered-timing.md)

同一 `fa1aa56` 程序的三对 CBD 开关回放中，开启计时的普通前端 LIO P99 增加 0.10–0.25 ms（约 0.5%–1.2%），VIO P99 变化方向不一致。回放采样 CPU 增加 0.28–0.85 秒，峰值采样 RSS 增加约 9–24 MiB，退出增加约 0.27–0.30 秒。六轮算法输出一致，开启记录完整且零丢失。这些是本机有限配对观测，前端统计范围为 `Frontend::Process`，不代表完整端到端或记录器单次调用成本。

保留当前默认关闭的计时实现，下一步优先设计粗粒度 VIO 分段与测量接入完成时刻，并继续核对新增诊断的影响。

[同版开关方法、资源窗口、重复波动与验证](superpowers/plans/2026-12-06-timing-overhead.md)

VIO 现在通过普通 `VioTiming` 返回 IMU、图像准备、视觉地图检索、状态估计、地图更新和可视化耗时，由系统关联成功更新后记录。分发器记录三路测量回调的实际完成端点，用于区分排队、记录/分发间隔和接入处理；现有调用入口、计时开关和调度保持可用。

完整 Retail 与 CBD 前 119 秒的新开关回放与旧版在滤波、轨迹、关键帧、回环和最终位姿上一致；开启模式完整保存 164,168 / 142,812 条记录，零丢失。最慢约 1% 的 VIO 更新中，状态估计占前端累计时间约 45% / 48%，视觉地图检索约 34% / 35%。下一步先区分视觉状态估计内部的残差/雅可比与求解开销，再选取局部优化。

[VIO 阶段、接入完成、双 ROS 回归与原速结果](superpowers/plans/2026-12-06-vio-admission-timing.md)

视觉状态估计的隔离采样中，观测构建和 EKF 代数各占已采样阶段约 47%–48%。两条更新路径现在只读借用检索准备好的金字塔 patch，取消每点每轮的完整数组复制；两份诊断段合计消除约 494 万次逻辑复制。72 次两种模式的求解调用消除目标分配，完整系数输出一致；两份 bag 合计 38,658 轮的数值与决策摘要一致，双 ROS 相关回归通过。

正式原速对照与一对 CBD 反序复跑的输出一致，但状态估计 P99 变化为 Retail +1.23%、CBD −0.55% / −9.27%，且复跑中未修改的 LIO 路径也明显变化。本轮保留范围小且不增加接口复杂度的只读引用，不宣称稳定延迟或资源收益。后续若继续优化，应先测量视觉地图检索的工作量，避免叠加尚未验证的矩阵缓存。

[视觉状态估计采样、分配消除与数值/原速验证](superpowers/plans/2026-12-06-vio-estimation-optimization.md)

视觉地图检索的隔离采样中，准备阶段约占已采样时间 39%–40%，warp 约 29%–35%，查询与栅格选择约 19%–25%；私有 trace 会扰动这些占比，后续优化应轻量复核。结果提交不到 1%。接收的 patch 现在移动进子地图，取消两份诊断段合计 325,343 次、约 333 MB 的逻辑复制。真实调用分配减少断言与 443,208 个系数值的逐字节比较通过，2,534 次检索的数值/决策/非目标工作量一致，双 ROS 回归通过。

六次正式原速回放输出一致。检索 P99 的旧/新变化为 Retail +3.46%、CBD −9.00% / −0.48%；同版 CBD 旧版复跑本身变化 −9.55%，所以本轮不宣称稳定时延或资源收益。保留这处不增加接口复杂度的所有权改进，后续重点复核准备与 warp 的实际重复工作。

[检索阶段、所有权分配、同版波动与原速验证](superpowers/plans/2026-12-06-vio-retrieval.md)

每次非空检索读七次时钟的复核确认，准备阶段占已采集分段 38.4% / 41.2%，其中点云准备占 30.0% / 32.5%，深度图创建约 4%。逐点稀疏计时外推超出整段时长，阶段结论以纯边界计时为准。warp 样本指向金字塔采样，求逆开销尚无单独证据。

体素收集沿用下标插入，消除了新键的重复预查找。两份诊断段累计减少约 376 万次容器访问请求（11.1%）。2,534 次检索的选择与数值摘要、真实调用的完整键遍历及 460,194 个系数值一致。双 ROS 相关回归通过。正式对照的检索 P99 略降（2.01% / 1.36%），中位数略升，保留的依据是减少重复请求与简化代码。

[轻量复核、体素收集与两份原速对照](superpowers/plans/2026-12-06-vio-retrieval-light-profile.md)

对 133 组实际 warp 输入和 79 个边界用例进行逐位比较，批量对照中像素采样候选将 warp 金字塔耗时中位降低 42.8% / 42.5%。跨层复用逆矩阵的约 2% 降幅落在同版波动内。正式代码直接采样已验证的灰度邻域，沿用共享的权重算术和原有异常校验。

两段完整数值探针 2,534 次检索与原版相同，Noetic 14 组和 Humble 15 组通过。四次正式原速输出一致。Retail/CBD 的检索 P99 在本机配对中降低 9.16% / 7.16%，VIO 整步 P99 降低 1.94% / 5.55%。

[warp 批量边界验证与原速对照](superpowers/plans/2026-12-06-vio-warp-kernel.md)

LIO 匹配在平面根节点只有一个候选时，有限方差及至多三倍标准差的门限能保证通过门限的分数为正，可以直接填写残差。树内候选继续按原有分数比较。两份诊断的 11,944 轮匹配摘要一致，平面根节点的 478,882 次采样评分已省去。

原速候选的图像排队 P99 为 37.21 / 48.92 ms，比同版两次回放的均值低 0.83 / 3.38 ms。Retail 邻近反序对照的图像排队 P99 低 1.01 ms，整步 P99 处于三轮基准波动之内。

[匹配长尾、等价性与回放证据](superpowers/plans/2026-12-06-lio-matching-tail.md)

LIO 匹配列表现在按残差有效标志收录结果。门限通过但概率为零时，前端跳过该点。门限判定也用于公开的单点匹配接口和邻体素回退。新增用例覆盖有限方差下溢、正无穷投影方差、树内已有命中和一、两线程。两份数据的 11,944 轮正常匹配数值一致。

[零分匹配修复与验证](superpowers/plans/2026-12-06-lio-residual-validity.md)

Noetic 原速回放现可选采集绑核 CPU 的频率、占用和温度。离线分析使用单调时钟对齐主机样本和前端阶段。冻结 `84c5ea9` 的同版重复中，Retail 图像排队 P99 为 36.03 至 36.47 ms，CBD 为 48.21 至 49.32 ms，两份数据的轨迹和回环一致。

[主机状态采样与同版回放基准](superpowers/plans/2026-12-06-replay-host-metrics.md)
