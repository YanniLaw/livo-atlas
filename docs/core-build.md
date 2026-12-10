# 独立核心与 ROS 构建

相机模型、图像基础操作、同步、预处理、前端、文件输出与运行调度均为普通
C++17 库。`cmake/ros1.cmake` 和 `cmake/ros2.cmake` 分别加载 Noetic 与 Humble
接入库；公共 `cmake/node.cmake` 从同一个 `src/app/livo_main.cc` 创建节点。双版本操作见 [ros-builds.md](ros-builds.md)。
`rpg_vikit` 不再是 livo-atlas 的构建或运行依赖；工作区里原有的依赖源码可以保留。

## 依赖与编译选项

- CMake 3.16、C++17 编译器、Eigen3、PCL 的 common/filters/io/registration/kdtree。
- OpenCV 的 core/imgproc/calib3d/imgcodecs。
- Google glog。在 Ubuntu 使用 `libgoogle-glog-dev`。仅提供 `libglog.pc` 的旧版
  开发包通过 `pkg-config` 查找，自定义安装可通过 `glog_DIR` 或 `CMAKE_PREFIX_PATH` 指定。
- 兼容 `sophus/se3.h` 的旧版 Sophus（原工程所用的非模板版本）。通过
  `Sophus_DIR` 或 `CMAKE_PREFIX_PATH` 指定实际安装配置；不硬编码库名。
- OpenMP 可选。`LIVO_ATLAS_USE_OPENMP=AUTO` 为默认值，按目标工具链探测；
  `ON` 要求提供 C++ OpenMP，`OFF` 关闭相关编译及链接依赖。
- GTSAM 4.2。Noetic 主机可使用系统的 `ros-noetic-gtsam`，编译和运行前先 source
  Noetic 环境。其他前缀通过 `GTSAM_DIR` 或 `CMAKE_PREFIX_PATH` 指定。
  [Noetic 安装与迁移](ros-builds.md#noetic)
- Linux 目标包含 Gaussian C++ 桥接库。ROS 启动时通过 `gaussian.enabled` 选择是否使用。
- GTest 和 Python 3.8+ 仅测试需要。`BUILD_TESTING=OFF` 构建独立库、数据集检查工具及离线导出工具。

统一构建、CTest、安装消费者、几何基准和可选回放的入口见
[可复现工程回归](regression-tools.md)。

算法目标使用编译器默认指令集，不加 native ISA 或 fast-math。使用单任务编译，
并在构建完成后回放 bag，避免同时占用大量内存。

## 普通 CMake 工程

工程源码启用 GCC／Clang 的 `-Wall -Wextra`。开发验证可在独立构建目录设置
`-DLIVO_ATLAS_SANITIZERS=address,undefined` 或 `thread`，编译和链接整个工程的
库及程序。默认空值。线程检查使用 `-DLIVO_ATLAS_USE_OPENMP=OFF` 的单独构建。
构建身份文件包含插桩配置，安装消费者的编译告警设置由消费者自己的工程决定。
`frontend_lifecycle_check` 也使用当前算法库的插桩设置。

在 livo-atlas 包目录执行：

```bash
cmake -S . -B build-core \
  -DLIVO_ATLAS_ROS_VERSION=0 \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$PWD/install-core"
nice -n 10 cmake --build build-core -- -j1
cd build-core
OMP_THREAD_LIMIT=1 ctest --output-on-failure
cd ..
cmake --install build-core
```

静态库增加 `-DBUILD_SHARED_LIBS=OFF`。无需 OpenMP 时增加
`-DLIVO_ATLAS_USE_OPENMP=OFF`。构建入口不会在 mode 0 查找 catkin 或 vikit。
前端预算由传感器 YAML 的 `frontend.openmp_threads` 配置，默认 2，正整数，1 为串行。
SDK 使用 `FrontendOptions::openmp_threads`。LIO 和 VIO 均按输入顺序归并结果，
VIO 的误差汇总顺序保持串行 EKF 终止行为。预算属于各个实例，不更改 OpenMP 默认设置；
`OMP_THREAD_LIMIT` 和运行库动态调度仍可能缩小实际团队。无 OpenMP 的工具链接受相同参数，
通过 GLOG 记录串行回退。此预算独立于 `pose_graph.num_background_threads`。

SDK 安装前缀可以在同一平台移动；系统依赖仍需可用，旧 Sophus 的非标准库目录
会由配置记录为运行搜索路径。跨平台应在目标平台重新编译和验证。

节点和 C++ 工具在入口初始化 glog，默认将日志发往 stderr。向 stdout 输出 JSON 的工具保留原有格式。
独立 SDK 应用可以在 `main` 中调用 `livo_atlas::InitializeLogging(argv[0])`。
[日志入口](../include/livo_atlas/common/logging.h)

外部工程使用：

```cmake
cmake_minimum_required(VERSION 3.16)
project(my_frontend LANGUAGES C CXX)
find_package(livo_atlas REQUIRED CONFIG)
add_executable(my_frontend main.cc)
target_link_libraries(my_frontend PRIVATE livo_atlas::core)
```

配置外部工程时指定 `-DCMAKE_PREFIX_PATH=/实际/sdk/前缀`。公开入口为
`livo_atlas/core/livo_system.h`。`livo_atlas::core` 提供完整输入、同步、估计与输出组合；
仅需自己调度前端时可使用 `livo_atlas/frontend/frontend.h` 和 `livo_atlas::frontend`。
`livo_atlas::camera`、`livo_atlas::colorizer`、`livo_atlas::io` 可以分别链接。
`livo_atlas::keyframes` 提供快照、选择及几何操作，`io` 提供数据集读写；
格式、位姿版本和检查工具见[关键帧数据集](keyframe-dataset.md)。
子地图成员与逐帧版本几何重建由同一 io 目标提供，见[子地图数据集](submap-dataset.md)。
`livo_atlas::geometry` 提供独立的几何子地图统计和版本化查询；启用、查询与导出方法
见[几何子地图使用说明](geometry-submaps.md)。
`livo_atlas::ExportColmap` 和安装在bin的 `livo_atlas_export_colmap` 也归同一io目标；
导出选定版本的相机、居中去畸变图像与LiDAR种子，使用及坐标契约见[离线导出说明](colmap-export.md)。
`common/` 提供共享类型与工具。阶段计时记录器由独立的
`livo_atlas::timing` 库提供；核心和其他算法目标会传递其链接依赖。
`tests/installed_consumer` 实际通过 Frontend 和 LivoSystem 两种接口执行连续
LO/LIO/VIO，并检查视觉跟踪、有限状态和文件写入。它只依赖安装头和导出目标。

`SystemOptions::frontend_mode()` 由传感器启用设置派生模式。调用方可以用
`SystemOptions::sensor_buffer` 调整同步队列和 IMU 传播缓存的上限。运行期超限后，
后续输入、推进及显式收尾继续抛出首个 `std::overflow_error`，已提交视图可读。输出流随
`LivoSystem` 析构关闭。
[模式与缓存参数](ros-builds.md#传感器模式与输入缓存)

Frontend、LivoSystem 等公开类直接声明私有成员，头文件包含这些成员所需的普通 C++ 类型。
移除 Pimpl 后对象布局发生变化：升级时请重新编译本包、节点和使用这些类的下游程序，
不要将旧版二进制与新版库混用。Eigen、PCL 和 OpenCV 等仍由导出目标提供所需构建依赖。

## ROS1 Noetic

默认 `LIVO_ATLAS_ROS_VERSION=1`。在 catkin 工作区执行：

```bash
source /opt/ros/noetic/setup.bash
catkin_make -DCMAKE_BUILD_TYPE=Release \
  -DCATKIN_BLACKLIST_PACKAGES="vikit_common;vikit_ros" -j1
source devel/setup.bash
catkin_make run_tests_livo_atlas -j1
rostest livo_atlas lidar_callbacks.test
roslaunch livo_atlas mapping_avia.launch
```

若工作区还有其他包，按该工作区原有约束调整黑名单。不要删除其他包源码。
节点名、话题和配置入口沿用现有行为，输出目录继续由 `output/directory` 指定。
mode 1 保留 catkin 包配置；独立 SDK 的 `find_package` 配置由 mode 0 安装。

外部 Noetic 工程通过 `${catkin_LIBRARIES}` 消费普通核心时，导出列表包含完整的
核心库及静态链接所需运行库。独立消费示例同时调用公开标定校验和连续 LO/LIO/VIO：

```bash
source devel/setup.bash
cmake -S src/livo-atlas/tests/catkin_consumer -B build-catkin-consumer
nice -n 10 cmake --build build-catkin-consumer -- -j1
build-catkin-consumer/catkin_consumer
```

该示例应在独立 CMake 工程中运行，以验证导出的库文件；它会拒绝借用原工程目标。
各模式的实际验证范围见[本轮记录](p4-naming-validation.md)。

`LIVO_ATLAS_ROS_VERSION=2` 提供 Humble 接入，要求已 source Humble 环境。
其 ament 安装导出同一套 namespaced core target；mode 0 不需要 ROS。
独立 SDK 提供关键帧、子地图、位姿版本、离线 COLMAP 导出及 GTSAM 回环试算和在线接纳。

## 数值与接口约定

相机配置描述原始图像，新模型只缩放一次。为保持迁移可比较，保留旧库的
畸变开关和鱼眼光轴特殊分支；细节见
[参考样本说明](../tests/camera/data/README.md)。原始 native 库的 FMA 差异
单独记录，不用于放宽 bag 和导出比较。

`FrontendResult` 的状态为值快照，图像和点云视图有效期到下一次 `Process`。
直接调用同步器、前端或 IMU 处理器的 SDK 使用 `SynchronizedUpdate`。给 `TrySynchronize` 传入 `Frontend::estimate_time()`，并将就绪的更新交给 `Frontend::Process()`。
直接使用 Frontend 时，文件写入和 ROS 发布由调用者处理，跳过发布也会正常消费视觉帧。
LivoSystem 组合 CloudColorizer 和 LivoExporter；`Update` 处理一次同步结果，
`ProcessAvailable` 处理到等待输入，回调可为空。调用方串行执行输入、处理和传播，
正常退出调用 `Finish`。回调视图在下一次处理前消费。使用过 `ProcessNext` 的 SDK 调用方改用 `Update` 后重新编译。
ROS 层仅对成功更新打印一次整体 LIO/VIO 耗时；LivoSystem测量耗时，估计仍使用传感器时间。

## 阶段计时

ROS 配置使用 `diagnostics.stage_timing`，SDK 使用
`SystemOptions::stage_timing`，默认均为关闭。开启后，阶段样本先记录到有界内存；
实时接入与处理线程不逐条输出计时日志。默认最多 262,144 条，超过容量或记录无效时
累加 `dropped`，算法与传感器输入继续运行。关闭时不预留样本存储。

ROS 公共入口在节点及全部工作线程结束后统一通过 glog 导出。SDK 应在所有系统和自己的
接入线程均停止后显式导出；某个系统的 `Finish()` 不会导出其他仍运行系统的样本。
以下片段假定 `options` 已完成传感器与输出配置：

```cpp
#include "livo_atlas/common/timing.h"
#include "livo_atlas/core/livo_system.h"

options.stage_timing = true;
{
  livo_atlas::LivoSystem system(options);
  // Submit and process measurements. Stop and join external producers first.
  system.Finish();
}
livo_atlas::FlushStageTimings();
```

异常路径同样先让系统和后台工作者完成析构，再导出。重复空导出不打印样本。
外部 CMake 工程通过 `livo_atlas::core` 获得链接依赖，catkin 工程使用
`${catkin_LIBRARIES}`；安装导出包含 `common/timing.h`。

普通前端调用方可直接取得阶段数据，已有处理入口继续可用：

```cpp
livo_atlas::LioTiming lio_timing;
livo_atlas::VioTiming vio_timing;
const auto result = frontend.Process(update, &lio_timing, &vio_timing);
```

每次调用先重置两份结构，只填写成功更新对应的类型；空指针关闭对应采样。
VIO 数据包括 IMU 处理、图像准备、视觉地图检索、状态估计、地图更新与可视化。
`VIOManager::ProcessFrame` 的新计时重载只填写视觉帧内部阶段，IMU 字段保持零；
`Frontend` 在成功处理后填写 IMU 字段。完整系统的开启方式仍为
`diagnostics.stage_timing` / `SystemOptions::stage_timing`。

分发器另外记录三类 `*_admission`，范围是测量回调开始到正常返回，包含返回 false 的
已完成尝试。回调抛异常不会生成完成样本。该阶段包含现有 LiDAR 预处理等子过程，
分析时不要重复累加；ROS 消息转换发生在入队之前。其时间字段为实际返回端点，
VIO 阶段的时间字段则是处理后的记录时刻，阶段归属由更新编号确定。

导出保留原有阶段与迭代计数前缀，并附加单调采样时刻、序号及更新编号。
两套回放工具在 `stage_timing_capture` 中记录完整性，丢失、缺尾标记或损坏的关联
不会生成正常分位数。细节和真实回放结果见
[有界阶段计时验证](superpowers/plans/2026-12-05-buffered-timing.md)。

## 源码组织与 include 迁移

Noetic 与 Humble 的可执行文件都从 `src/app/livo_main.cc` 编译。公共
`cmake/node.cmake` 创建一次 `fastlivo_mapping`；目标私有宏
`LIVO_ATLAS_ROS_VERSION=1|2` 只选择入口里的初始化、适配器、执行器与退出处理。
mode0 提供普通库、离线数据集检查和COLMAP导出工具。`cmake/ros1.cmake` / `cmake/ros2.cmake` 保留各自接入库和包导出。

```text
src/
├── app/livo_main.cc                  # 唯一 ROS 节点入口
├── common/                          # 线程池、任务和内部数学工具
├── core/                            # LivoSystem、配置读取与校验
├── loop_closure/                    # 候选检索、几何配准与回环准入
├── optimization/                    # GTSAM 求解器
├── pose_graph/                      # 异步位姿图、工作队列与结果提交
├── frontend/
│   ├── frontend.cc                   # 估计流程与状态所有权
│   ├── imu/{imu_processor,imu_propagation}.cc
│   └── vision/{vio,frame,image_options}.cc
├── mapping/                         # 体素/视觉地图、着色、关键帧快照与选择
├── sensor/                          # 传感器分发、预处理、同步与外参
├── camera/                          # 相机模型
├── image/                           # 图像基础操作
├── io/                              # 原有导出、关键帧/子地图数据集与离线COLMAP
├── gaussian/                        # Gaussian 地图与渲染
├── ros_common/                      # 共用的节点处理与消息辅助代码
├── ros1/                            # Noetic 订阅、发布与消息转换
└── ros2/                            # Humble 订阅、发布与消息转换
```

每个模块的头文件集中在 `include/livo_atlas/<模块>/`，实现集中在 `src/<模块>/`。例如，异步位姿图的声明位于 `include/livo_atlas/pose_graph/pose_graph.h`，实现位于 `src/pose_graph/pose_graph.cc`。源码构建可以包含全部声明，安装后的 SDK 提供 CMake 清单中的公开头。[目录与命名设计](superpowers/specs/2026-12-02-module-headers-and-loop-names-design.md)

共享状态、数学和终端颜色在
`include/livo_atlas/common/`。`Pose6D` 位于 `frontend/imu/pose6d.h`，点协方差在
`mapping/point_with_covariance.h`。没有 `runtime/`、`internal/` 或 `output/` 兼容目录。

`ros1` 和 `ros2` 各实现共用 `LivoNode` 的订阅、发布和故障通告。参数读取、消息转换、
发布器仍各有源文件和头文件，普通配置由 `core/livo_config` 共用。
visual_point 归 mapping，Frame/Feature 归视觉前端；目录不强制对应单独物理库。

旧 include、类型、目标及配置成员迁移见[命名清单](naming-audit.md)和
[本轮迁移表](p4-naming-validation.md)。六个指定类型名保留，类型归 `livo_atlas`。
SDK 已移除 `include/livo_atlas/backend/`。从旧版本升级时，按下表替换 include、重新编译调用方，并安装到空前缀。CMake 覆盖安装会保留前一版遗留的头文件。各路径相对于 `include/livo_atlas/`。

| 旧头文件 | 新代码使用的头文件 | CMake 链接目标 |
| --- | --- | --- |
| `backend/loop_closure.h` | `loop_closure/loop_search.h`、`loop_closure/loop_registration.h` | `livo_atlas::loop_closure` |
| `backend/loop_admission.h` | `loop_closure/loop_admission.h` | `livo_atlas::loop_admission` |
| `backend/loop_task.h` | 任务数据在 `loop_closure/loop_task.h`，执行入口在 `loop_closure/loop_closure.h` | `livo_atlas::pose_graph` |
| `backend/loop_worker.h`、`pose_graph/loop_worker.h` | 在线回环由系统调度。独立计算可用 `loop_closure/loop_closure.h` 中的 `LoopClosure::Run()` | 在线系统用 `livo_atlas::core`，独立查询用 `livo_atlas::pose_graph` |
| `core/loop_backend.h`、`pose_graph/loop_backend.h` | 通过 `SystemOptions::loop_closure` 配置 `core/livo_system.h` 中的系统，调用 `LivoSystem::Finish()` 收尾 | `livo_atlas::core` |
| `backend/pose_graph.h`、`optimization/pose_graph.h` | `optimization/optimizer.h` 中的 `livo_atlas::Optimizer` | `livo_atlas::optimization` |

`LivoSystem` 持有的异步位姿图定义在 `include/livo_atlas/pose_graph/pose_graph.h`。系统从前端估计结果中选出关键帧后调用 `PoseGraph::AddKeyframe()`。图从 `DispatchLoopQuery()` 调度工作，通过串行队列提交优化结果，再通知系统处理线程。SDK 同步执行一项回环任务时可直接使用 `LoopClosure::Run()`。[异步后端设计](superpowers/specs/2026-12-02-pose-graph-backend-design.md)

共用应用入口把 `ReadLivoConfig(node)` 返回的 `LivoConfig` 传给 `app::LivoNode`，并调用它的
`Spin()` 和 `Finish()`。应用节点直接持有订阅和发布器，并把转换后的测量交给
`LivoSystem::Enqueue()`。系统内部的 `SensorDispatcher` 按入队顺序派发。
处理线程调用 `ProcessSensors()` 推进分发和同步，通过 `HandleBackendReady()` 交付位姿图提交。
退出时应用节点等待 ROS 回调和处理线程结束，排空可同步的输入，最后收尾系统和输出。

从旧的 ROS 参数读取接口迁移时，把 `livo_atlas/ros1/node_options.h` 或 `livo_atlas/ros2/node_options.h` 的文件名改为 `livo_config.h`。在对应的 `livo_atlas::ros1` 或 `livo_atlas::ros2` 命名空间中用 `ReadLivoConfig(node)` 替代 `ReadNodeOptions(node).livo`。例如可以直接读取 `config.imu_topic` 和 `config.system`。外部工程链接相应的 `livo_atlas_ros1_node` 或 `livo_atlas_ros2_node` 库后重新编译。已有 YAML 可继续使用。[Noetic 接口](../include/livo_atlas/ros1/livo_config.h) · [Humble 接口](../include/livo_atlas/ros2/livo_config.h)

两端的参数读取都调用 `LoadLivoConfig()`。外部 C++ 使用者升级时，按下表更新成员、类型及对应头文件，重新编译。YAML 和 ROS 参数键继续沿用原名。

| 功能 | 旧 C++ 接口 | 当前 C++ 接口 | YAML |
| --- | --- | --- | --- |
| 地图坐标系下的位姿、TF、关键帧轨迹和几何地图发布 | `GlobalOutputOptions global_output`、`MapPublicationOptions map_publication` | `MapPublisherOptions map_publisher` | `global_output.*` |
| 高斯渲染预览发布 | `GaussianRenderOutputOptions gaussian_output` | `GaussianRenderOptions gaussian_render` | `gaussian.publish_preview`、`gaussian.preview_frame_id` |

预览的最短发布间隔来自 `gaussian.joint_render_interval_ms`。建图和渲染工作进程的配置位于 `config.gaussian`。[地图发布声明](../include/livo_atlas/core/map_publisher_options.h) · [预览声明](../include/livo_atlas/core/gaussian_render_options.h)

后台构建和分发的旧 C++ 调用方按下表迁移并重新编译。调用地图和轨迹工作线程时，用 `SchedulePendingBuild()` 代替 `Poll()`，回调类型改为 `SnapshotCallback`。高斯分发回调类型为 `PublishCallback`。

| 旧 C++ 类型 | 当前 C++ 类型和头文件 |
| --- | --- |
| `GeometryMapOutput`、`GeometryMapOutputOptions` | `GeometryMapWorker`、`GeometryMapWorkerOptions`。[头文件](../include/livo_atlas/core/geometry_map_worker.h) |
| `TrajectoryOutput`、`TrajectoryOutputOptions` | `KeyframeTrajectoryWorker`、`KeyframeTrajectoryWorkerOptions`。[头文件](../include/livo_atlas/core/keyframe_trajectory_worker.h) |
| `GaussianRenderOutput` | `GaussianRenderDispatcher`。[头文件](../include/livo_atlas/gaussian/gaussian_render_dispatcher.h) |

前端的 C++ 配置字段 `initialization_samples`、`half_map_size_voxels` 和 `slide_distance_m` 分别沿用 YAML 键 `imu.imu_int_frame`、`local_map.half_map_size` 和 `local_map.sliding_thresh`。回环输入字段 `query_submap_id` 对应归档中的 `query_id`，白化残差阈值字段 `max_whitened_residual_norm` 沿用原 `max_factor_residual` 配置键。

旧的 `ros1::LivoNode` 和 `ros2::LivoNode` C++ 构造入口并入共用应用节点。
自定义 ROS 接入可使用已有消息转换、`LivoPublisher` 与独立的 `LivoSystem`。
同步 SDK 调用方按原方式使用 `AddLidar()`、`AddImu()`、`AddImage()` 和 `Update()`。
异步调用方可由多个生产者调用 `Enqueue()`，由唯一处理线程调用 `ProcessSensors()`。
停止生产者后，由调用线程执行 `DrainSensors()` 和 `Finish()`。更新核心后请重新编译其 C++ 消费者。
[在线应用节点](../include/livo_atlas/app/livo_node.h)

`CloudColorizer::Process(result)` 返回 `ColoredCloud::ConstPtr`；空指针表示没有有效云，
非空空云保留原发布节奏。`LivoPublisher` 负责 ROS 消息与 TF；`LivoExporter` 负责文件，
原有在线COLMAP/图像保存仍归LivoExporter；选定位姿版本的研究数据通过ExportColmap离线导出。
跳过发布不影响同步消费与文件导出。
关键帧从普通结果与 I/O 边界接入，后续 GTSAM/3DGS 可消费独立数据集和位姿版本。

在线模式的拥有观测通知、位姿更新及显式检查见[在线子地图说明](online-submap-dataset.md)。
终止错误也阻止位姿提交和非空回调注册；最后成功的位姿快照仍可读取。
三种普通构建、双ROS和完整bag结果见[P6-01记录](p6-01-validation.md)。

`livo_atlas::core` 链接 `livo_atlas::pose_graph`，后者可独立链接。求解器由 `livo_atlas::optimization` 提供，回环准入由 `livo_atlas::loop_admission` 提供。旧 CMake 调用方需要替换链接目标并重编译。

| 旧 CMake 目标 | 当前目标 |
| --- | --- |
| `livo_atlas::backend` | `livo_atlas::optimization` |
| `livo_atlas::loop_backend` | `livo_atlas::loop_admission` |
| `livo_atlas::online_backend` | `livo_atlas::core` |

求解与准入的物理库名分别使用 `liblivo_atlas_optimization` 和 `liblivo_atlas_loop_admission`。升级时使用空安装前缀，catkin 调用方从新前缀重新导入 `${catkin_LIBRARIES}`。
离线接口见[回环准入说明](loop-admission.md)，在线所有权、配置和停止后检查见[在线回环说明](online-loop-backend.md)。

### 2026-12-10 体素构造接口

`VoxelMapManager(options, openmp_threads)` 从空地图开始，通过 `BuildVoxelMap()` /
`UpdateVoxelMap()` 创建所属节点。构造参数中不再接收外部原始节点表。
管理器持有平面编号计数，根节点与子节点借用同一计数，独立实例各从 0 开始。
管理器与节点禁止复制，调用方应在管理器销毁前销毁其节点，前端已负责此生命周期。

独立的 `VoxelOctreeNode` 夹具需要显式传入一个存活时间更长的计数：

```cpp
int next_plane_id = 0;
VoxelOctreeNode node(0, 0, 3, 50, 0.01f, next_plane_id);
```

外部只读残差夹具可以显式填充 `voxel_map_`，并由夹具负责节点及其计数的生命周期。
应用侧建图应使用管理器的建图接口，避免将其他实例的可变节点注入当前实例。

`VIOManager(openmp_threads, lidar_voxel_size)` 接收 LIO 地图的实际体素尺寸，
用于 raycast 平面查询与参考法向更新。前端自动传入
`VoxelMapOptions::max_voxel_size_`。视觉地图自身的 0.5 m 网格保持独立；
直接构造 VIO 时，第二个参数缺省为 0.5 m。
这些 C++ 接口变化要求重新编译消费者，不提供旧二进制 ABI 兼容。
