# Noetic 与 Jazzy 使用说明

同一份源码通过 `LIVO_ATLAS_ROS_VERSION=0|1|2` 选择独立核心、Noetic 或 Jazzy。
默认从已 source 的 `ROS_VERSION` 推断；没有 ROS 环境时默认 1。显式 CMake 缓存参数优先。
目标平台为 Ubuntu 20.04 / Noetic 和 Ubuntu 24.04 / Jazzy。模式 2 同时检查
`ROS_VERSION=2` 与 `ROS_DISTRO=jazzy`。选择全新的工作区，避免复用其他发行版的缓存。
本地 Ubuntu 24.04 容器验证与服务器验收分开记录，见[实施计划](ros2-jazzy-migration-plan.md#本地-jazzy-容器验收)。

算法库、相机、同步器、文件输出和运行调度共用；`src/core` 的公开 `LivoSystem`
统一处理普通测量，`LoadLivoConfig` 统一参数键、默认值、标定装配和校验。
`src/ros1` 与 `src/ros2` 各自处理参数来源、消息转换、订阅与发布。
`include/livo_atlas/ros_common/` 声明两端共用的时间转换、消息构造和输入诊断，处理循环和诊断的实现在 `src/ros_common/`。
核心安装与外部 CMake 消费见 [core-build.md](core-build.md)。

两个版本共用 `src/app/livo_main.cc` 中唯一的 main，按 OpenVINS 的
[统一入口组织方式](https://github.com/rpng/open_vins/blob/master/ov_msckf/src/run_subscribe_msckf.cpp)
选择 ROS 初始化、订阅和执行器。`cmake/node.cmake` 把共用节点实现编入选定的 ROS 节点库，
可执行文件和节点测试链接同一个实现。共用入口创建一个 `app::LivoNode`，通过
`Spin()` 和 `Finish()` 启停。节点直接持有订阅、发布器、`LivoSystem` 及可选的轨迹、几何和高斯输出。
Noetic 使用 `AsyncSpinner`，Jazzy 使用 `MultiThreadedExecutor` 和独立传感器回调组。
消息转换可并行，估计、传播和位姿提交在同一个处理线程串行执行。退出时，应用节点等待
执行器及处理线程结束，再排空输入、封口系统并收尾各输出。
两端默认使用 4 个执行器线程，可在 [backend.yaml](../config/backend.yaml) 中设置 `ros.executor_threads`。
`src/ros1` / `src/ros2` 保存各自的接入实现；源码与头文件的职责目录和 include 迁移表见
[源码组织](core-build.md#源码组织与-include-迁移)。

两端使用同一个 `LivoNode` 声明，在各自的 `livo_node.cc` 处理 ROS API 差异。消息转换后调用
`LivoSystem::Enqueue()`，分发和同步由核心拥有。旧 ROS 接入类的 C++ 调用方式见
[源码组织与 SDK 迁移](core-build.md#源码组织与-include-迁移)。

两端 launch 加载 `config/backend.yaml` 和 `config/gaussian.yaml`，再加载传感器及标定配置。
使用 `backend_config` 或 `gaussian_config` launch 参数可以指定另一份 YAML。

## 传感器模式与输入缓存

`common.lidar_en`、`imu.imu_en` 和 `common.img_en` 共同确定前端模式。

| 模式 | `common.lidar_en` | `imu.imu_en` | `common.img_en` |
| --- | --- | --- | --- |
| LO | `1` | `false` | `0` |
| LIO | `1` | `true` | `0` |
| LIVO | `1` | `true` | `1` |

LiDAR 关闭或相机启用时 IMU 关闭，节点会在创建输出文件前报告配置错误。ROS 参数省略
`imu.imu_en` 时随 `common.img_en` 启用，独立 C++ SDK 的 `SystemOptions` 默认选择 LO。

`sensor_buffer` 设置核心同步队列。默认允许 64 扫 LiDAR、4096 条 IMU、32 帧图像，
每个队列的校正时戳跨度最多 3 秒。IMU 传播队列采用相同的 IMU 数目和跨度上限。
首个有效且时间非负的 LiDAR 到达时交接有界的启动缓存。队首输入达到容量限制时，
系统先尝试接纳已入队且能推进同步的传感器数据。启用 `common.ros_driver_bug_fix` 时，
只有图像可以先行，LiDAR 和 IMU 保持原入队顺序以维持 IMU 整秒校正的锚点。
实际输入超限会记录队列名、占用和时戳并以失败退出。已提交关键帧与位姿仍可读取。
[backend.yaml](../config/backend.yaml)

`imu.acc_cov` 和 `imu.gyr_cov` 控制加速度计和陀螺仪的测量噪声。
`imu.b_acc_cov` 和 `imu.b_gyr_cov` 分别控制两者的零偏过程噪声，默认均为 0.0001，取值必须有限且非负。
每个 IMU 积分步长为 Δt 时，对应零偏的三个轴各自增加 `q × Δt²` 的过程噪声，q 直接取配置值。
`imu.ba_bg_est_en=false` 时，传播会关闭姿态、速度与零偏的耦合，零偏协方差仍按上述规则增长。
旧配置中显式填写的零偏噪声现在会生效，复现此前结果时两项均使用 0.0001。

## LiDAR 时间回拨与设备重启

会话拒绝比最近一次接纳时间更早的有效 LiDAR 扫描，并在两端 `/slam_status` 的
`lidar_rollback_rejections` 中累计次数。处理线程继续处理已有扫描、IMU 和配对图像。
启动后的计数从 0 开始。

```bash
rostopic echo /slam_status
ros2 topic echo /slam_status
```

确认传感器设备重启后，按 Ctrl+C 结束当前节点，等待输入排空和地图封口。再用新的
`output.directory` 启动节点，由新会话建立时间锚点。独立 SDK 对应调用
`DrainSensors()`、`Finish()`，再用新目录创建一个 `LivoSystem`。旧档案仍可通过
`OpenMap()` 打开。[回放及读回验证](regression-tools.md#slam-同步子地图与预算回归)

## 处理耗时和路径发布

前端更新日志中的 `frontend_process_seconds` 记录 `Frontend::Process()` 的耗时。
设置 `diagnostics.stage_timing: true` 可采集分段计时，默认关闭。分段日志包含消息转换、锁等待、
LiDAR 预处理、同步、前端计算、关键帧写入、位姿提交、ROS 消息构造和发布调用。回环结果时延从派发计到
系统取回结果，配准与求解另有计时。启用 IMU 传播时记录相邻输出间隔。正常收尾时输出启动暂存和运行队列的
峰值。运行队列跨度采用校正后的传感器时戳。 [backend.yaml](../config/backend.yaml)

两端回放工具支持 `--stage-timing`，在摘要里输出 `stage_timing_seconds` 和 `sensor_buffer_peaks`。
`timing_seconds` 保留 LIO 与 VIO 的前端耗时，支持历史日志。比较分位数时固定输入、构建类型、CPU 亲和性、
OpenMP 和观测话题。 [Noetic 回放工具](../tools/run_baseline.py) · [Jazzy 回放工具](../tools/run_ros2_baseline.py)

两端的 `/path` 固定保留最近 2000 个已发布位姿，达到上限后按发布顺序淘汰最旧位姿。
轨迹文件和版本化的 `/keyframe_path` 仍按各自的配置输出。回放摘要记录实际路径长度和序列化大小。

## 依赖

核心需要 Eigen3、PCL、OpenCV、glog、GTSAM 4.2 和兼容旧非模板 API 的 Sophus。
自定义安装可用 `GTSAM_DIR`、`glog_DIR` 或 `CMAKE_PREFIX_PATH` 指定。旧版 Sophus
通过 `Sophus_DIR` 提供，要求兼容 `sophus/se3.h` 的非模板 API。
各阶段报告记录相应实验使用的依赖版本。

应用日志统一使用 glog，默认输出到 stderr。Noetic 回放工具将日志收进 `mapping.log`。
Jazzy 回放工具将 stderr 保存到 `node-stderr.log`，并与 `node.log` 一起读取统计记录。

Jazzy 接入需要 rclcpp、sensor_msgs、nav_msgs、geometry_msgs、visualization_msgs、
tf2、tf2_ros、rcl_interfaces、builtin_interfaces、cv_bridge、pcl_conversions、rmw_cyclonedds_cpp，以及官方
[livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2)。先在独立工作区构建并 source
该驱动的 Jazzy 安装环境。这里使用其消息接口；算法库不链接硬件 SDK。

从新机器部署时，先按[开发环境说明](development.md)准备旧 Sophus，并检查系统包和 Livox 消息。
驱动和硬件联调独立于离线 DDS 回放验证。
`rpg_vikit` 不再是任何构建分支的依赖。

## Noetic

Ubuntu 20.04 的 Noetic 工作区可使用系统安装的 GTSAM 4.2.0 和 glog 0.4.0。
Focal 的 glog 开发包通过 `libglog.pc` 提供构建信息，Noetic 的 GTSAM 包链接 TBB。

```bash
sudo apt install ros-noetic-gtsam libgoogle-glog-dev libtbb-dev pkg-config
```

从旧的自定义库迁移时，在工作区根目录清除旧路径，再按下方命令完整重编译本包和消费者。

```bash
source /opt/ros/noetic/setup.bash
cmake -S src -B build -U GTSAM_DIR -U GTSAM_INCLUDE_DIR -U glog_DIR
```

在 Noetic 工作区根目录执行：

```bash
source /opt/ros/noetic/setup.bash
catkin_make --only-pkg-with-deps livo_atlas \
  -DLIVO_ATLAS_ROS_VERSION=1 -DCMAKE_BUILD_TYPE=Release -DSophus_DIR="$Sophus_DIR" -j1
source devel/setup.bash
roslaunch livo_atlas mapping_avia.launch rviz:=false
```

订阅、参数和活动发布话题沿用现有 Noetic 接口。已有 bag 验证流程见
[validation.md](validation.md)。只构建 livo-atlas 不需要重建旁边保留的 vikit 源码。

## Jazzy

将这个包放入 Jazzy 工作区的 `src/livo-atlas`，在工作区根目录执行。
`/path/to/...` 替换为本机实际目录。

```bash
source /opt/ros/jazzy/setup.bash
source /path/to/livox_driver_ws/install/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=1
nice -n 10 colcon build --packages-select livo_atlas --executor sequential \
  --cmake-args -DLIVO_ATLAS_ROS_VERSION=2 -DCMAKE_BUILD_TYPE=Release \
  -DSophus_DIR="$Sophus_DIR" -DBUILD_TESTING=ON -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
```

### 默认中间件

加载工作区后默认使用 Eclipse Cyclone DDS。若安装脚本尚未运行，可用
`sudo apt install ros-jazzy-rmw-cyclonedds-cpp` 安装运行依赖。
在每个启动节点、驱动、ROS CLI 或回放工具的终端加载同一个工作区。
可用以下命令检查实际加载的实现，默认应输出 `rmw_cyclonedds_cpp`。

```bash
python3 -c 'from rclpy.utilities import get_rmw_implementation_identifier as rmw; print(rmw())'
```

[工作区钩子](../cmake/ros2_middleware.sh)会保留已设置的非空 `RMW_IMPLEMENTATION`。
如果终端曾指定其他实现，运行 `unset RMW_IMPLEMENTATION` 后重新加载 `install/setup.bash` 即可恢复默认值。
切换中间件后，重新启动相关进程。如果 ROS CLI 仍在使用原来的守护进程，可运行 `ros2 daemon stop` 再查询。
详见 [ROS 2 Jazzy 的 RMW 选择说明](https://github.com/ros2/ros2_documentation/blob/jazzy/source/How-To-Guides/Working-with-multiple-RMW-implementations.rst)。

### 验证和启动

在独立 CMake 工程中调用已安装的包时，使用 `project(my_node LANGUAGES C CXX)`。
本次 Ubuntu 24.04 的 PCL 1.14 通过 VTK 引用了 `MPI::MPI_C`。仅启用 C++ 时，链接相关目标的工程会在 CMake 生成阶段失败。

运行共用 C++ 测试和 DDS 测试：

```bash
env -u ROS_LOCALHOST_ONLY ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  OMP_THREAD_LIMIT=1 colcon test --packages-select livo_atlas --executor sequential \
    --ctest-args --output-on-failure
colcon test-result --verbose
```

选择本机空闲的 DDS domain。构建和回放串行进行；复现严格数值结果时设
`OMP_THREAD_LIMIT=1`，默认并行配置另外作为运行检查。

启动 Avia：

```bash
ros2 launch livo_atlas mapping_avia.launch.py \
  use_sim_time:=true output_directory:=/path/to/results/retail
```

launch 直接读取既有 `config/avia.yaml` 与 `config/camera_pinhole.yaml`，不维护另一份标定。
`config:=...`、`camera:=...` 可以替换路径。手写 ROS2 参数文件时使用点号名称，例如
`extrin_calib.extrinsic_R`、`vio.patch_size`、`output.directory`。标定数组支持整数或浮点数。
自定义参数在启动后只读；内建 `use_sim_time` 由 rclcpp 管理。

两端配置均由公共清单读取。Noetic保留斜杠键和私有相机参数，Jazzy使用点号键；
整数/浮点标定统一接受。普通配置先校验，话题先解析，随后才创建LivoSystem与输出文件。
Noetic现在也会拒绝非法协方差/地图/预处理配置和非有限IMU；合法数据维持原结果。

两端订阅队列的深度固定为 LiDAR 100、IMU 2000、图像 20。Jazzy 传感器订阅默认使用
`best_effort` 和 `volatile`，可以接收 best-effort 或 reliable 发布器的数据。大图像在传输拥塞时可能丢帧，
回放时可降低播放速率，并用节点的接收计数核对 bag。核心内的排队与同步上限由 `sensor_buffer` 设置。

活动发布话题为 `/cloud_registered`、`/cloud_effected`、`/aft_mapped_to_init`、`/path`、
`/mavros/vision_pose/pose`、`/LIVO2/imu_propagate`、`/planes`、`/rgb_img` 与 TF。
保持旧 frame id 与空云/RGB/BGR8 schema。估计时间来自传感器；常规发布头仍沿用 ROS clock，
后端接入应使用普通 `FrontendResult.timestamp` 的传感器时间契约。

开启 `uav.imu_rate_odom` 后，处理线程在接收传感器数据时推进 IMU 外推。
`/LIVO2/imu_propagate` 的时间戳为该次积分使用的最后一条 IMU 样本时间，
发布频率随实际接收并处理的样本变化。同一批样本合并发布一次。

## 将官方 ROS1 bag 转为 rosbag2

迁移工具需要 Python3.10+ 和 `rosbags==0.10.9`，不属于节点或核心的运行依赖。
可在独立 Python 环境安装；Jazzy 原生回放工具使用系统 ROS Python 环境。

```bash
python3 -m venv .venv-rosbags
.venv-rosbags/bin/pip install rosbags==0.10.9 numpy==1.26.4
.venv-rosbags/bin/python src/livo-atlas/tools/convert_ros1_bag.py \
  Retail_Street.bag Retail_Street.ros2 \
  --livox-msg-dir /path/to/livox_ros_driver2/msg
```

目前工具支持本工程官方 bag 的 Imu、Image、Livox CustomMsg 三类消息。
Livox 类型名变为 `livox_ros_driver2/msg/CustomMsg`，ROS1 Header.seq 移除；
传感器字段、整数时间戳和 bag 记录时间逐消息核验。目录中的 `conversion-summary.json`
记录目标类型库 `ROS2_JAZZY`、输入/输出摘要、固定工具版本和官方消息定义摘要。目标目录必须不存在。

转换工具继续生成 SQLite3。自动回放接受包含 `metadata.yaml` 的 SQLite3 和 MCAP 目录，
预读和播放都通过 rosbag2 选择对应插件。两遍只处理配置启用的 IMU、图像和 Livox 自定义点云话题，
跳过录包里已有的 `/clock`、`/tf` 和建图输出。启用的话题缺失或类型不匹配时，回放器会在启动节点前报错。
已转换数据核对话题类型、输入计数、载荷和时间戳后可复用。
缺少存储插件时先检查 `ros-jazzy-rosbag2-storage-sqlite3` 或 `ros-jazzy-rosbag2-storage-mcap`。

### 同机 Cyclone DDS 回放

无需配置 Fast DDS 的 XML。先加载当前工作区，再从工作区根目录运行自动验收工具。
工具启动节点，并在本次回放生成的参数中仅对启用的输入话题请求 `reliable`，与回放发布器匹配。

```bash
python3 src/livo-atlas/tools/run_ros2_baseline.py \
  --bag Retail_Street.ros2 --output /path/to/new-validation-case \
  --executable install/livo_atlas/lib/livo_atlas/fastlivo_mapping \
  --duration 30 --rate 0.5
```

核对 `summary.json` 中的 `rmw`、`mapper_input_reliability`、`node_input_counts` 和 `input_serialized_payloads_exact`。
原始订阅可能包含 CDR 尾部对齐字节。工具按每条录制消息的实际长度校验载荷，只允许补齐至 4 字节边界的全零后缀。
额外字节数按话题记入 `input_cdr_padding_bytes`。校验保留原始消息末尾已有的零字节。

手动回放时，在另一个已加载工作区的终端运行 `ros2 bag play Retail_Street.ros2 --clock --rate 0.5`。
如果播放器提供可靠传输，可在传给 `backend_config` 的临时 YAML 副本顶层添加以下内容，然后用该副本启动节点。
仅当发布器提供 `reliable` 时使用这些覆盖项，以免无法连接 `best_effort` 传感器。话题名应使用实际的完整名称。

```yaml
qos_overrides./livox/lidar.subscription.reliability: reliable
qos_overrides./livox/imu.subscription.reliability: reliable
qos_overrides./left_camera/image.subscription.reliability: reliable
```

`--save-products` 保存 PCD、图像和 COLMAP；`--default-threads` 检查默认并行配置。
`--save-keyframes` 启用并保存独立关键帧数据集；Noetic 工具支持相同选项。
`--save-submaps` 同时启用关键帧及子地图，退出时归档完整数据集；两端使用方式见[子地图说明](submap-dataset.md)。
两端节点的 `publish.image_queue_size` 默认值均为 1。Jazzy 自动验收工具在没有显式值时使用 32，给大图像重传留出空间。
两个回放工具均可用 `--image-queue-size` 覆盖，摘要记录生效深度。
Jazzy 记录器订阅输出图像的队列深度至少为 20，并随显式发布深度增大。
该历史仍然有界：应用发布返回成功不代表每个观察者都已收到，长时间阻塞仍可能淘汰旧样本。
640×512 BGR的32张原始像素约30MiB，实际内存还包括序列化、接收队列和其他消息。
默认值、两端节点启用方式及重读命令见[关键帧数据集](keyframe-dataset.md)。
工具保留输入字节摘要、观察者与节点接收计数、轨迹、发布摘要、文件摘要及退出状态，
失败返回非零。输出目录必须不存在。默认输出目录仍遵循 ROS_HOME/HOME，显式指定目录
便于迁移和保存运行证据。

### 同机 Fast DDS 回放

仅在需要显式切回 Fast DDS 时使用本节。
在 Jazzy 的 `rmw_fastrtps_cpp` 下回放大图像时，先核对摘要中的 `node_input_counts`。
即使观察端收齐所有消息，节点的 `best_effort` 订阅也可能发生传输丢帧。
若日志中 `sensor_input sensor=image` 的 `transport_lost` 增长，可使用
[回放配置](../config/fastdds_replay.xml)，将每个参与者的共享内存段设置为 32 MiB，并保留 UDPv4。
该配置只在显式加载时生效，不更改 SLAM 参数、订阅 QoS 或系统内核设置。

Docker 验证时使用独立容器和 `--shm-size=1g`。加载 Jazzy、驱动和本工作区后，在同一容器的每个回放终端执行下列命令。
手动播放时，节点和播放器均应在启动前加载。使用自动脚本时，只需在运行脚本的终端加载。

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$(ros2 pkg prefix --share livo_atlas)/config/fastdds_replay.xml"
test -r "$FASTRTPS_DEFAULT_PROFILES_FILE"
```

已有自定义 Fast DDS 配置时，先核对传输设置。结束本次回放后关闭测试终端，即可恢复原有环境。

## 数值复现范围

两种回放工具均支持 `--cpu-affinity 0`，在映射进程首次执行前固定到一个逻辑CPU，
并在摘要记录请求值和实际允许集；未指定时保持系统调度。CPU编号需从本机允许集中选择。
严格参考对照还需使用相同CPU类及缓存条件：本机大小核的Eigen缓存查询会选择不同矩阵分块，
即使限制OpenMP线程，同一二进制也可能出现从约1e-17放大到可见轨迹差异的结果。
P5-04交叉缓存控制和完整bag复现已确认这一原因；工具没有改滤波公式、全局Eigen缓存或节点默认CPU调度。

严格比较需要相同环境与算法接纳顺序。首个 LiDAR 之前的 IMU 和图像默认有界暂存，
`common.buffer_before_first_lidar=false` 时会拒收。比较历史结果时同时检查接收计数和接纳顺序。
[启动暂存](startup-sensor-buffer.md) · [P5-04 报告](p5-04-validation.md)

本次命名整理逐环境对照冻结的P4-convergence结果；
之前Noetic对P3、Humble对同环境P4的关系保存在历史报告中。
不同编译器与 Eigen/PCL/OpenCV 版本之间存在实测数值差异，不能用跨系统逐字节相同
作为隐含前提。P4 用同环境离线 session 与实际接入对照定位差异，同时保留跨环境量化结果；
没有修改估计公式或以新容差掩盖接入差异。

关键帧、子地图和选定位姿版本的离线COLMAP导出已提供。停止采集后调用安装前缀/bin下的
`livo_atlas_export_colmap`，见[离线导出说明](colmap-export.md)。该工具两端共用普通C++实现。
GTSAM 批量位姿图的构建和手动交付方式见[位姿图说明](pose-graph.md)；
[C2a 回环准入工具](loop-admission.md)提供离线试算；[C2b 在线协调层](online-loop-backend.md)
通过同一个 main 接入两个 ROS。`loop_closure.enabled` 和 `pose_graph.enabled` 默认关闭。
启用回环时创建 worker 和回环记录目录。

## LiDAR 点时间契约（2026-12-10）

两端转换器给扫描头统一加 `time_offset.lidar_time_offset`（秒），包括 Livox。
点内时间统一保存为毫秒，预处理出口按时间稳定排序，相同时间保持筛选后的顺序。
扫描结束时间取最后一个保留点，因此不能使用未过滤原始扫描的末点估算覆盖范围。

| 型号／分支 | 字段与原点 | 当前换算到毫秒 | 驱动依据与核验状态 |
| --- | --- | --- | --- |
| Livox | `offset_time`，相对消息头 | `/1e6f`，保留既有异常跳变修复 | [官方标定代码](https://github.com/Livox-SDK/livox_calibration/blob/master/src/livox_repub.cpp) 使用纳秒转秒；无效线号不参与连续性判断，盲区与降采样前的有效原始点参与判断。 |
| Ouster | `t`，相对扫描头 | `/1e6` | [官方说明](https://github.com/ouster-lidar/ouster-ros/discussions/206) 确认为纳秒；需核对部署驱动版本和头时间策略。 |
| Velodyne（有时间） | `time`，沿用输入相对时间 | `/1000.0` | 历史兼容行为，不能据此宣称支持标准驱动的秒字段。[驱动讨论](https://github.com/ros-drivers/velodyne/issues/350) 给出的数值为秒量级，与本转换不一致；必须以实际驱动版本、字段记录及迁移用例单独修复，禁止在现有数据上隐式改变单位。 |
| Velodyne（无时间） | 各线 yaw、首个有效方位为原点 | 角差 `/3.61`，含跨周补偿 | 保留上游推算，不视为传感器实测时间；需实机验证转速假设。 |
| XT32 非特征 | `timestamp`，相对输入首点 | `(timestamp-first.timestamp)*1000.f` | 当前假定秒；未取得本机数据对应驱动版本，待驱动记录验证。排序不改变时间原点。 |
| XT32 特征 | `timestamp`，继承旧分支 | `/1000.0`，缺失时 yaw 推算 | 与非特征分支契约不同，单位尚未证实；待独立迁移验证。 |
| Pandar128 | `timestamp`，相对输入首点 | 差值 `*1000.f` | 当前假定秒；待实际驱动版本与采样记录验证。 |
| Robosense | `timestamp`，相对输入首点 | 差值 `*1000.0` | 当前假定秒；待实际驱动版本与采样记录验证。 |
| 深度点云 | 无点时间 | `0` | 仅使用消息头时间，相同时间保持输入顺序。 |

本轮验证覆盖各布局乱序、等时间、空云、单点及已有缺时间回退。
Retail_Street 和 CBD_Building_01 只能验证其 Livox 输入，不能替代其他型号的驱动单位验证。
