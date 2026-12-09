# SLAM 正确性与工程化实施计划

> **执行流程**　编码获准后，使用 `superpowers:executing-plans` 逐项实施。
> 每项完成失败复现、最小修复、定向验证和本地提交，再进入下一项。
> 复选框表示实际完成情况。

**目标**　先建立前端、预处理、IMU 和同步的正确性契约，再推进有界资源、可靠调度及长程 SLAM。

**架构**　`LivoSystem` 串行拥有前端与已交付状态，`PoseGraph` 在共享线程池中异步执行后端。
`LoopClosure` 和 `Optimizer` 复用现有算法接口。各阶段交付独立可验收的结果。

**技术栈**　C++17、Eigen、PCL、OpenCV、GLOG、GTSAM、GTest、Noetic catkin、Humble ament。

**规格**　[SLAM 正确性、资源与工程化设计](../specs/2026-12-10-slam-hardening-design.md)

**实施状态（2026-12-10）**　A1–A13 已完成；[验收记录](../../regression-tools.md#2026-12-10-前端正确性与工程诊断phase-a)。B–E 尚未实施，继续遵守各阶段测量与设计门槛。

## 公共约束

- 基线为 `35c1139`。修改范围为 `livo_atlas` 包。
- 采用 Google C++17 风格，函数实现之间空一行。沿用 `VIOManager`、`Frame`、
  `Feature`、`Pose6D`、`SubSparseMap` 和 `VOXEL_LOCATION`。
- `LivoSystem` 是完整 SLAM 系统入口，持有输入分发、前端和 `PoseGraph`。
  `LoopClosure`、`Optimizer` 保持各自的算法职责。
- 用已有数据类型和直接成员表达状态。检查放在配置、外部输入和实际采样边界。
- ROS 执行器并发接收，系统处理线程串行更新滤波、局部地图与已交付位姿。
  后端线程池负责异步计算和串行提交。消费者使用固定读视图。
- 运行行为继续由 `config/` 中的 YAML 控制。诊断构建参数只控制开发工具的插桩。
- GLOG 用于运行日志，阶段计时与数值基准分别采集。
- 保留原始 bag 和既有封口档案。验证记录放在工作区的独立 `validation/` 子目录。
- 阶段 A 先完成。B 至 E 先执行各自的测量和设计任务，再形成对应的编码任务。
  每阶段以预算、数值和失败恢复证据决定后续选择。

## 复核重点

- normal 关闭但 inverse composition 开启，参考观测被删除或全部 patch 越界。
  Task 4、5 核对状态及协方差保持有限，缺失参考能在下一帧重新选择。
- 点云跨负坐标边界、非单位体素、非整除图像及非连续 OpenCV ROI。
  Task 3、4、12 覆盖一致索引、完整采样边界和正确的图像 stride。
- 初始化窗口位于 Unix 时基、首点偏移非零、外推批次中角速度方向变化或时间相等。
  Task 8、9 覆盖时基平移不变、单次去畸变与批次积分等价。
- 相机快于雷达、无新扫描但旧 remainder 仍有后续点、输入末尾只剩待配对 VIO。
  Task 10 覆盖逐点守恒、截止边界和排空。
- 共线／重合／等方差点集、大平移、非单位外参及两个实例并发。
  Task 2、11、12 覆盖退化拒绝、坐标等变与实例隔离。

## 文件与职责

| 任务 | 主要文件 |
| --- | --- |
| 1 | `CMakeLists.txt`、新增 `cmake/diagnostics.cmake`、`docs/core-build.md` |
| 2、11、12 | `include/livo_atlas/mapping/voxel_map.h`、`src/mapping/voxel_map.cc`、`tests/frontend/frontend_test.cc` |
| 3 | `src/frontend/vision/{vio,image_options}.cc`、上述体素头、`tests/frontend/adapter_contract_test.cc` |
| 4、5 | `include/livo_atlas/frontend/vision/{vio,feature}.h`、`include/livo_atlas/mapping/visual_point.h`、`src/frontend/vision/vio.cc`、现有视觉采样／参考用例 |
| 6、7 | `src/sensor/lidar_preprocessor.cc`、`include/livo_atlas/sensor/lidar_scan.h`、两端转换／订阅文件、`tests/sensor/preprocess_test.cc` |
| 8 | `include/livo_atlas/frontend/imu/imu_processor.h`、`src/frontend/imu/imu_processor.cc`、同步器和 IMU／同步测试 |
| 9 | `include/livo_atlas/core/livo_system.h`、`src/core/livo_system.cc`、`tests/core/livo_system_test.cc` |
| 10 | `include/livo_atlas/sensor/synchronizer.h`、`src/sensor/synchronizer.cc`、同步与排空用例 |
| 13 | `docs/regression-tools.md`、阶段记录及两端现有启动／回放工具 |

## 验证入口

下列变量由实施者在目标电脑设置，构建前 source 相应 ROS 或依赖环境。
独立核心使用新的目录，与正式 Release 回放分开。

```bash
package_dir="$PWD/src/livo-atlas"
trial_dir="$PWD/validation/slam-hardening-20261210"
cmake -S "$package_dir" -B "$trial_dir/sdk-build" \
  -DLIVO_ATLAS_ROS_VERSION=0 -DBUILD_TESTING=ON \
  -DCMAKE_BUILD_TYPE=Release \
  -DSophus_DIR="$Sophus_DIR" -DGTSAM_DIR="$GTSAM_DIR" -Dglog_DIR="$glog_DIR"
```

本计划各任务的 `$build_dir` 指所选构建目录，`$test_dir` 指对应 GTest 可执行目录。
独立 CMake 二者相同，Noetic 的测试程序通常在工作区 `devel/lib/livo_atlas/`。
先用 `ctest -N` 核对匹配数量，避免空测试集被当作通过。
Task 1 完成后可设置 `LIVO_ATLAS_SANITIZERS=address,undefined` 建立插桩构建。

## Task 1　全工程诊断构建与修复基线

**文件**　新增 `cmake/diagnostics.cmake`，修改 `CMakeLists.txt`、`docs/core-build.md`。
**接口**　CMake 字符串 `LIVO_ATLAS_SANITIZERS` 支持空值、`address,undefined`、
`thread`。包级编译／链接选项作用到本包算法库、节点、工具和测试，安装导出记录相应构建身份。

- [x] 用现有 Release 构建采集当前套件清单与 `35c1139` 源码身份，保存两包最近基线的引用。
- [x] 加入 GCC／Clang 的 `-Wall -Wextra`。诊断构建使用符号、frame pointer 及
  对应 sanitizer 的编译和链接参数。TSan 与 ASan 分开构建。
- [x] 检查 `compile_commands.json`、链接命令与 `ldd`，证明算法共享库实际插桩。
  现有仅链接 ASan runtime 的生命周期入口改为消费插桩后的库。
- [x] 构建运行 `sensor_preprocess_test`、`vio_sampling_test`、`imu_measurement_test`、
  `synchronizer_test`，保存既有失败。后续任务逐项解释并关闭对应错误。
- [x] 提交 `build: instrument SLAM libraries and enable compiler warnings`。

## Task 2　稳定平面拟合与退化拒绝

**文件**　`src/mapping/voxel_map.cc`、`tests/frontend/frontend_test.cc`。
**接口**　保留 `VoxelOctreeNode::InitializePlane(const std::vector<PointWithCovariance>&,
VoxelPlane*)`。结果有效性由 `is_plane_` 表达，无效结果的已发布数值字段保持有限。

- [x] 增加 `VoxelPlaneTest.RejectsDegeneratePoints`，分别输入空集、重合点、直线点和
  六个正负坐标轴点。断言不越界，退化集不提供有效法向。
- [x] 增加 `FitIsTranslationInvariant`，同一平面分别放在原点和 `(1e6,-2e6,3e6)`。
  法向按符号对齐后误差小于 `1e-8`，平移前后半径和特征值在相应舍入容差内一致。
- [x] 在旧实现运行上述用例，保存等特征值的错误索引或数值失败。
- [x] 用中心化协方差和升序自伴特征分解实现规格 4.6。对零范数、不可分离最小特征空间
  和明显非 PSD 的输入返回非平面，正常平面沿用当前配置阈值。
- [x] 运行 `frontend_test` 及插桩的定向用例，提交
  `fix: fit voxel planes with stable symmetric covariance`。

## Task 3　统一体素索引、图像网格和可见性

**文件**　`mapping/voxel_map.h`、`mapping/voxel_map.cc`、`frontend/vision/vio.cc`、
`frontend/vision/image_options.cc` 及现有前端、图像配置、视觉采样测试。
文件路径分别位于 `include/livo_atlas/`、`src/` 和 `tests/` 的对应职责目录。
**接口**　`VoxelKey(const Eigen::Vector3d&, double) -> VOXEL_LOCATION`，与规格 4.1 一致。
正常入口和直接初始化使用同一网格覆盖规则。

- [x] 用 `voxel_size=0.5` 核对 `-0.75→-2`、`-0.5→-1`、`-0.25→-1`、
  `0→0`、`0.5→1`，组合三轴正负值，覆盖插入、检索和 raycast。
- [x] 增加 `PartialGridCoversAcceptedPixels`，图像 `1280×1024`、格宽 100、
  patch 10、3 层，期望 `13×11` 网格。核对原点及右下边界中心均在图内。
  正常系统入口应接纳修复后完整覆盖的配置。
- [x] 为相机前后同投影坐标的点建立用例，断言仅正深度点生成观测。对状态变化后的
  负深度观测也核对拒绝。
- [x] 保存旧索引失败后实现一次 `floor()` 和向上取整，更新
  `ImageOptionsTest.RejectsUncoveredTail` 为验证覆盖后的配置。
- [x] 运行 `frontend_test`、`adapter_contract_test`、`vio_sampling_test`，
  提交 `fix: unify voxel indexing and visual grid coverage`。

## Task 4　参考观测与完整采样边界

**文件**　`frontend/vision/vio.h`、`mapping/visual_point.h`、`src/frontend/vision/vio.cc`、
`tests/vio_sampling_test.cc`。
**接口**　`GetImagePatch(const cv::Mat&, const Vector2d&, float*, int) -> bool`。
所有调用点检查返回值。缺少参考时跳过本轮，下一次检索可以重新选定。

- [x] 扩展采样夹具到 normal 开／关与 inverse composition 开／关组合。
  覆盖缺参考、删除旧参考、细层有效但粗层无效、相机平面后方点和全部无效观测。
- [x] 为 `GetImagePatch` 输入有行 padding 的 ROI，比较相同像素的连续图。
  越界时断言返回 false，预填 -1 的 patch 保持原值。
- [x] 为反向采样提供可控邻接存储，改变 padding 值后状态应相同。
  全部失效时断言进入前后的状态和协方差一致。
- [x] 运行旧路径确认失败，再实现默认空参考、选定参考赋值、按 stride 采样和每轮有效行清理。
  梯度 margin 覆盖额外的左右／上下采样，所有移位服从已验证的层级范围。
- [x] 运行视觉采样与 `livo_system_test`，ASan／UBSan 核对直接调用和正常前端入口，
  提交 `fix: validate reference observations and visual patch sampling`。

## Task 5　NCC 独立评分

**文件**　`src/frontend/vision/vio.cc`、`tests/vio_reference_patch_test.cc`。
**接口**　复用 `UpdateReferencePatches()` 和 `ComputeNcc()` 的现有用途。
无纹理比较按规格 4.2 排除，零个有效比较时保留已有有效参考或等待后续观测。

- [x] 在现有六观测夹具中加入不同相关系数的 patch，比较结果与逐对计算的绝对 NCC 平均值。
  交换观测顺序，分数应在 `1e-6` 内相同。
- [x] 加入全常量、常量与有纹理混合、已缓存和未缓存均值用例。
  断言分数有限、无效对不提高分数、有效参考仍可选中。
- [x] 先运行旧实现记录累加偏差，再每对重置分子与能量。按有效对数归一化。
- [x] 运行 `vio_reference_patch_test`、`vio_timing_test` 和视觉采样用例。
- [x] 提交 `fix: score reference patches with independent correlations`。

## Task 6　预处理初值和 Livox 有效点时间

**文件**　`src/sensor/lidar_preprocessor.cc`、`tests/sensor/preprocess_test.cc`。
**接口**　保留 `LidarPreprocessor::Process(const LidarScan&, PointCloud*)`，
明确规格 4.3 中原始有效点与输出降采样的区别。

- [x] 以重复使用的非零存储构造预处理器，核对 `disA=0.01`、`disB=0.1`，
  并运行真实特征提取路径检查结果有限。
- [x] 构造正常间隔的 Livox 点，在序列中插入 `line=N_SCANS` 的无效点。
  有效原始点时间设为 0、0.5、1.0、1.5 ms，断言无效点之后仍为 1.0、1.5 ms。
- [x] 分别开启盲区过滤、`point_filter=2`、首点无效以及跨扫描重复调用。
  检查实际保留点、时间与之前有效原始点的对应关系。
- [x] 先记录旧实现失败，再分开初始化两个参数，使用显式“前一有效原始点”时间状态，
  同步每次 Process 的状态重置。
- [x] 运行 `sensor_preprocess_test` 及插桩用例，提交
  `fix: initialize feature thresholds and preserve valid Livox timing`。

## Task 7　扫描结束时间与双 ROS 偏移

**文件**　`src/sensor/lidar_preprocessor.cc`、两端
`measurement_conversions.cc`、`livo_node.cc`，对应公开转换头及转换测试。
**接口**　两端 `ConvertLivox(message, double time_offset, LidarScan*) -> std::string`。
预处理统一输出按相对毫秒稳定排序的点云。

- [x] 对每个支持型号构造时间乱序和等时间点，断言有效点保留且末点为扫描时间最大值。
  核对单点、空云与缺点时间推算路径。
- [x] 两端分别输入扫描头 100 s、偏移 `+0.125` 和 `-0.125` s，
  断言 Livox 与标准点云得到相同的 100.125／99.875 s 头时间。
- [x] 先复现当前排序或偏移失败，再统一输出排序并将 Livox 偏移接入正常订阅路径。
- [x] 在 `docs/ros-builds.md` 记录各型号的字段、原点、单位、驱动依据及转换公式。
  证据缺失的型号保留当前单位行为并列出需补的来源验证。已证实的单位错误单独提交和迁移。
- [x] 运行预处理、同步、两端转换和真实节点用例，提交
  `fix: order preprocessed scans and apply Livox time offsets`。

## Task 8　IMU 初始化时基与首点去畸变

**文件**　`frontend/imu/imu_processor.h`、`src/frontend/imu/imu_processor.cc`、
`sensor/synchronizer.h`、`src/sensor/synchronizer.cc`、
`tests/imu_measurement_test.cc`、相关前端与同步测试。
**接口**　保留 `ImuProcessor::Process()`。内部明确“当前滤波状态时间”与
“当前切分块 reference_time”，替换把初值 0 当作有效时间起点的用法。
增加 `SyncStatus::kStaleCloud`，表示 LO／LIO 目标时间已被当前状态覆盖。
调用者把它作为已消费扫描处理，本轮不产生估计。已有状态使用显式标志，
首个有效负时间与“尚未初始化”可以分别表达。

- [x] 增加 `DeskewIsInvariantToEpochShift`，同一运动分别使用 `100` s 和
  `1700000100` s 时基，偏移均为 1/64 s 的整数倍。状态和去畸变点误差小于 `1e-8`。
- [x] 初始化窗口后继续执行普通 `Process()`，核对首个积分起点是窗口末样本，
  不通过测试夹具手动关闭初始化来绕过正常入口。
- [x] 用零／非零首点偏移和 3 个以上 IMU 区间验证每点恰好变换一次，
  刚性匀速／匀角速度结果与解析解一致。
- [x] 对更晚终点的重叠扫描，检查输出只包含本轮积分位姿覆盖的点后缀，
  早于初始化末状态的点同样丢弃。核对丢弃计数与剩余点标识。
- [x] 状态到达 100.5 s 后输入终点 100.4375 s 的扫描，断言返回
  `kStaleCloud`、仅移出该扫描、IMU 保留、状态和协方差不变。
  直接调用 Process 的对应情形返回 100.5 s 和空点云。随后更晚终点仍可推进。
- [x] 首个 LO 扫描从 -2 s 开始时仍可更新，连续负时间扫描使用实际前次状态判断过期。
- [x] 先运行旧逻辑记录失败，再设置明确状态时间、按有效积分区间生成局部偏移，
  首点处理后结束整个反向点遍历。核对初始化前的点处理策略并写入用例。
- [x] 运行 `imu_measurement_test`、`frontend_test`、`livo_system_test`，
  提交 `fix: anchor IMU propagation and deskew to explicit state time`。

## Task 9　外推消费全部增量 IMU

**文件**　`include/livo_atlas/core/livo_system.h`、`src/core/livo_system.cc`、
`tests/core/livo_system_test.cc`。
**接口**　保留 `PropagateLatest() -> std::optional<PropagationResult>`。
新增内部样本消费序号，前端更新后从固定估计重放保留后缀。

- [x] 在已初始化的 LIO 系统中依次接纳 4 条 IMU，前两条绕 X 轴、后两条绕 Y 轴。
  比较逐条外推和一次批量外推，位置、速度和旋转在 `1e-12` 内一致。
- [x] 覆盖等时间戳、重复调用没有新数据、新估计到来，以及
  `PropagationRetainsImuForBackToBackLidarEstimates` 的重叠扫描。
  将旧逆序估计预期更新为 Task 8 的过期扫描契约，核对拒绝后仍可外推到 100.625 s。
  每个被接纳的增量样本应消费一次，重放后可继续消费下一条。
- [x] 先复现单槽积分差异，再基于已有传播缓冲和序号修正消费。
  清理已覆盖样本时同步推进缓冲起始序号，避免用时间严格比较吞掉等值样本。
- [x] 运行系统、分发和处理循环测试，检查原有容量回收和前端估计边界。
- [x] 提交 `fix: integrate every pending IMU sample before propagation output`。

## Task 10　图像快于扫描时再次切分剩余点

**文件**　`sensor/synchronizer.h`、`src/sensor/synchronizer.cc`、
`tests/frontend/synchronizer_test.cc`、`tests/core/livo_system_test.cc`。
**接口**　同步器保存 remainder 对应的上次切分时间，使用
`std::optional<double>` 表示其有效性，独立于前端是否发布过估计。
已知 LiDAR 覆盖终点取各有效扫描终点的最大值，独立于新扫描队列是否为空。

- [x] 输入一帧 `100` s 扫描，点偏移 0、25、50、75、100、125 ms，
  图像依次为 100.05、100.075、100.1 s，IMU 覆盖末尾。
  断言每次 LIO 只含对应左闭右开区间，未到期点继续保留。
- [x] 在没有新扫描的下一图像继续验证，所有已交付点与 remainder 的标识并集
  等于原集合，交集为空。覆盖负时基和初始化期间前端未更新。
- [x] 叠加扫描起点有序、终点逆序的两帧，检查已知覆盖取最大终点。
  本轮输出和 remainder 各自按点时间稳定排序，等时间点维持原入队顺序。
- [x] 保留并扩展 `DrainSensorsDeliversPendingVisual`，验证配对 VIO 仅交付一次。
- [x] 先记录旧逻辑混入未来点，再对旧 remainder 与新扫描使用同一时间轴切分。
- [x] 运行同步、系统、输入排空与处理循环测试，提交
  `fix: partition pending lidar points at every image timestamp`。

## Task 11　测量协方差的外参变换

**文件**　`src/mapping/voxel_map.cc`、`tests/frontend/frontend_test.cc`。
**接口**　测量部分显式使用 `world_from_imu.rotation * imu_from_lidar.rotation`，
保持 `body_var` 的原始 LiDAR 坐标系契约。

- [x] 用非各向同性测量协方差与绕 Z 轴 90° 的外参构造残差，
  核对 `R * covariance * R.transpose()`，误差小于 `1e-12`。
- [x] 增加世界姿态变化、非零平移、单位外参对照，检查状态协方差项所处坐标系。
  保留逐迭代使用传播状态的既有测试。
- [x] 在旧实现确认外参用例失败，再统一残差准备与建图中的测量变换。
- [x] 运行 `frontend_test` 与 LO／LIO／LIVO 系统入口，断言协方差有限、对称。
- [x] 提交 `fix: rotate lidar measurement covariance through calibration`。

## Task 12　邻体素单位与实例编号

**文件**　`mapping/voxel_map.h`、`src/mapping/voxel_map.cc`、
`tests/frontend/frontend_test.cc`。
**接口**　邻居判定使用 `PointWithCovariance::point_w`。
平面编号计数由 `VoxelMapManager` 持有，节点创建时显式取得所属实例的分配状态，
子节点沿用同一来源。构造调用与安装消费一并更新。

- [x] 对 `voxel_size=0.25、0.5、1.0、2.0` 输入相同归一化位置，断言选择同一
  相对邻居。覆盖负坐标、主体素失败和邻居为空，保留既有严格评分顺序。
- [x] 两个实例并发拟合相同输入，核对各自编号唯一、相互独立以及发布后的编号稳定。
  用 TSan 运行关闭 OpenMP 的双实例用例。
- [x] 先记录旧邻居或编号测试失败，再修正坐标比较，移除头文件全局可变计数。
  更新独立节点夹具和 SDK 受影响的构造方式。
- [x] 运行前端、可视化快照、公开头与安装消费者。
- [x] 提交 `fix: use metric voxel neighbors and map-owned plane identifiers`。

## Task 13　阶段 A 整体验收

**文件**　`docs/regression-tools.md`，阶段 A 受影响测试与必要的迁移说明。
**接口**　复用现有回放摘要、固定读视图和 `OpenMap()`。

- [x] 按任务逐项复核旧兼容性断言。只更改能够指向已复现缺陷的期望，记录每项数值变化原因。
- [x] 完成独立 CMake、Noetic 和 Humble 的相关定向测试，再执行全套 CTest、公开头及
  干净安装消费者。两端真实节点覆盖有效／非法输入、关停和状态消息。
- [x] 运行全库 ASan／UBSan 的缺陷用例。调度及双实例使用独立 TSan 构建，
  `LIVO_ATLAS_USE_OPENMP=OFF`。OpenMP 1、2 线程单独比较有效观测和数值。
- [x] 固定 CPU、OpenMP、源码及实际加载动态库，以 1 倍速完成 Retail 136 秒和
  CBD 119 秒回放。核对实收输入、非有限值、更新时间与点时间守恒、关键帧和最终读回。
  已知正确性变化保存单项修复对照。
- [x] 报告阶段 P95／P99、RSS、退出时间、回环结果和档案状态。
  有真值时使用固定时间关联、SE(3) 对齐和 ATE／RPE。现有 bag 无对应真值时记录可验证指标。
- [x] 提交 `test: record SLAM correctness and sanitizer verification`。

## 阶段 B　资源和 I/O 的实施任务

| 顺序 | 文件及交付 | 验证与进入下一项的条件 |
| --- | --- | --- |
| B1 | `vio.cc`、`voxel_map.cc`、`frontend/diagnostics.h` 增加轻量计数，保存局部体素、视觉点、观测和不同图像字节数 | 用连续穿窗合成数据确定驻留来源，RSS 与对象计数一起记录 |
| B2 | 在 `frontend_options.h`、`config/` 和视觉／体素地图实现共同局部范围及参考图像预算 | 淘汰在本轮消费后进行，所有保留参考有效。固定预算下多次穿窗驻留达到平台，档案仍能读回 |
| B3 | `online_submap_archive.cc`、`online_submap_store.cc`、`keyframe_store.cc` 复用固定元数据并合并单次读取 | 故障注入仍保留原子提交，在线热路径不逐帧重读已持有位姿，独立打开仍拒绝损坏档案 |
| B4 | `loop_query.cc`、`geometry_mapper.cc` 为原始云与几何建立受预算约束的复用 | 计数核对相同块读回、整体刚性修正和组内形变，结果与无缓存对照一致，内存不超过配置 |
| B5 | 根据实测确定版本存储的增量／二进制方案及旧档案转换方式 | 写入放大达到实测瓶颈后开展，完成断电恢复、旧读视图和跨版本读回 |

B1 的计数随 B2、B3 的正式资源诊断复用。B2 和 B4 的预算配置、淘汰顺序及失败行为在
实测后保存为该阶段方案。单纯增加缓存槽数以可重复的预算和命中证据验收。

## 阶段 C　调度和恢复的实施任务

| 顺序 | 文件及交付 | 验证与进入下一项的条件 |
| --- | --- | --- |
| C1 | `ros_common/processing.{h,cc}`、`app/livo_node.cc` 和两个 Worker 提供最近截止时间／就绪事件 | 空闲状态无 1 ms 周期轮询，初次发布、后端唤醒、IMU 和关停按期执行 |
| C2 | `system_options.h`、`livo_system.cc`、`sensor/synchronizer.cc` 设计相机中断与恢复状态机 | LIVO→LIO 连续传播后回到正确图像时间，复用相机正常、缺失和恢复的同组运动序列 |
| C3 | `pose_graph.cc`、`loop_query.cc`、`optimizer.cc` 协作取消及批量提交 | 不交付半提交位姿，持续关键帧下回环得到时间片，取消耗时由不可中断调用和收尾界定 |
| C4 | 各输入头、两端转换、离线来源和同步器统一整数绝对时间及校正契约 | 逐来源记录时域和单位，边界纳秒转换、等时间、驱动修正与会话重启均有对照 |

C2 明确各传感器丢弃和恢复策略后，才修改当前真实超限的失败行为。
C3 先测量当前 ACK 往返和队列公平性，批量接口保留固定前沿及逐项归档结果。

## 阶段 D　工程接口和可复现性的实施任务

| 顺序 | 文件及交付 | 验证与进入下一项的条件 |
| --- | --- | --- |
| D1 | `core/livo_config.cc`、`system_options.cc`、两端配置读入和 `config/`，提供具体报错、未知 YAML 键检查、生效配置 | 加载保存后的配置得到同一系统参数，双 ROS 对合法／非法输入给出一致语义 |
| D2 | `ros1/`、`ros2/`、`ros_common/` 提取相同转换并统一 IMU 外推时钟契约 | 用模拟时间暂停、快进和回退以及非有限消息比较，保留独立 ROS API 代码 |
| D3 | `cmake/`、Livox 消息夹具和安装规则，整理共用源归属和公共依赖 | 真实驱动共存、三个安装消费者与消息服务查询通过，再建立 CI 矩阵 |
| D4 | 运行计数、阶段文件记录与 `tools/compare_trajectories.py` 的真值入口 | 日志量受预算控制，ATE／RPE 有固定关联及对齐契约，移除能够用事件替代的测试 sleep |
| D5 | `package.xml`、来源授权记录与仓库入口索引 | 核实上游许可后修正实际元数据，文档索引指向有效方案与启动入口 |

D1 一并更新包内拼写错误的配置键，对旧拼写给出替换提示。新增运行参数写入 `config/`。
D5 的维护者身份与实际再授权路径由项目所有者提供，技术修复可以独立推进。

## 阶段 E　长程 SLAM 的实施任务

| 顺序 | 设计和实现交付 | 验证 |
| --- | --- | --- |
| E1 | `optimization/` 与 `pose_graph/` 的刚性子地图变量、关键帧观测、重力和边噪声模型 | 有解析解的合成图、退化运动、水平面与噪声权重对照 |
| E2 | 终态优化、错误回环撤销，再比较批处理与 iSAM2 | 同一因子集的优化目标、误差及资源曲线，失败结果不会进入已提交版本 |
| E3 | `loop_closure/` 的全局候选描述子和抗误匹配 | 大漂移重访、重复走廊及错误候选集的召回、误接纳和运行成本 |
| E4 | 有界活跃图、历史块读取和跨窗口约束 | 多次达到资源上限后仍能接纳跨窗真实回环，旧块按需读回 |
| E5 | 冻结地图、已知初始对齐、重定位、纯定位与持久化 | 跨进程加载、两次会话、真实连续数据的 ATE／RPE 和耐久报告 |

每项进入实现前，形成覆盖其变量、接口、预算、坐标系和失败恢复的独立方案与任务。
从 E1 开始，既有关键帧、图像、标定和原始位姿继续作为可追溯的观测来源。

## 完成检查

- [ ] 阶段 A 的每项结论有对应失败记录、修复提交和通过记录。
- [ ] 后续 B 至 E 的测量结果、预算选择与设计输出可追溯到本计划。
- [ ] 三构建、安装、两包、插桩和真值验证的实际覆盖范围写入验收记录。
- [ ] 局部地图、后端、ROS 和授权说明各有明确入口，代码命名及函数间距完成复核。
