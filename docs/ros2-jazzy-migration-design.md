# ROS 2 Jazzy 迁移设计

设计基线为 `livo-atlas` 的 `76dc855`。本文描述目标行为，执行进度见[实施计划](ros2-jazzy-migration-plan.md)。当前尚未完成 Jazzy 编译或回放验收。

## 1. 迁移目标

让同一份源码可在个人电脑上维护 Noetic，在 Ubuntu 24.04 服务器上用 Jazzy 编译、调试和回放。用户继续从同一个入口运行 SLAM，开发者可以从干净检出复现依赖和构建。

| `LIVO_ATLAS_ROS_VERSION` | 目标环境 | 构建入口 | 验收地点 |
| --- | --- | --- | --- |
| `0` | 独立 C++17 库，不要求 ROS 中间件 | CMake，`BUILD_TESTING=ON` | 第一阶段本机，第二阶段在新工具链复核 |
| `1` | Ubuntu 20.04，ROS 1 Noetic | catkin，`CATKIN_ENABLE_TESTING=ON` | 第一阶段本机 |
| `2` | Ubuntu 24.04，ROS 2 Jazzy | ament_cmake / colcon，`BUILD_TESTING=ON` | 第二阶段服务器 |

**第一阶段只在本地工作。** 服务器部署、安装、传输数据、编译和回放留在第二阶段，待用户明确允许写入后进行。此前的只读检查只能证明部分依赖和头文件存在。仓库不记录服务器地址、账户、凭据或个人绝对路径。

选择直接替换 ROS 2 目标。双发行版兼容需要同时维护两套头文件、测试环境和版本判断，已经超出支持范围。为 Jazzy 复制节点或建立单独分支也会让两个入口的行为逐渐分离。保留既有 ROS 1 / ROS 2 分工，发行版判断只出现在构建和工具入口。

## 2. 架构与兼容边界

| 边界 | 迁移决定 |
| --- | --- |
| 构建 | 保留 CMake 3.16 下限、C++17、`LIVO_ATLAS_USE_OPENMP=AUTO` 和现有 `0/1/2` 缓存选项。只在模式 2 检查 Jazzy。 |
| 节点 | [node.cmake](../cmake/node.cmake) 继续从 [livo_main.cc](../src/app/livo_main.cc) 生成 `fastlivo_mapping`。保留 Noetic 的 `AsyncSpinner` 和 Jazzy 的 `MultiThreadedExecutor`。 |
| 数据通路 | ROS 回调转换消息，经 `LivoSystem` 持有的 `SensorDispatcher` 进入串行前端，`PoseGraph` 异步执行回环与优化。保持所有权、线程边界和关停顺序。 |
| 对外契约 | 保留包名 `livo_atlas`、启动文件名、YAML 合并顺序、话题、坐标系、QoS、消息与服务定义。已有安装消费者重新编译。 |
| 范围外 | 不改传感器时间语义、标定、估计器、回环阈值、后端默认开关或 3DGS 算法。保留 Linux 高斯桥接及消息构建，普通 SLAM 无需 CUDA。现代 Sophus、双卡调度和 CI 独立安排。 |

### 构建入口和错误处理

[CMakeLists.txt](../CMakeLists.txt) 继续用环境中的 `ROS_VERSION` 决定初始默认值，显式选项和已有缓存优先。模式 2 要求 `ROS_VERSION=2` 且 `ROS_DISTRO=jazzy`，在查找 ament 前拒绝 Humble、缺失或矛盾的环境并提示加载 Jazzy。模式 0 可在已加载 ROS 的终端单独选取，模式 1 保留现有 catkin 行为。跨发行版使用独立构建目录，避免缓存旧的头文件和动态库路径。

[package.xml](../package.xml) 仍以 `$ROS_VERSION` 区分依赖。[ros2.cmake](../cmake/ros2.cmake) 为实际使用者声明 `tf2`、`rcl_interfaces` 和 `builtin_interfaces`，工具和测试按使用范围声明 Python 依赖。保留 `rosidl_generate_interfaces`、`rosidl_get_typesupport_target` 和动态类型支持加载。用安装后的轨迹、几何地图消费者和子地图查询服务验证 C++ 导出与运行时类型支持。

### ROS 2 接口变化

| 位置 | 目标 | 保持的行为 |
| --- | --- | --- |
| [livo_node.cc](../src/ros2/livo_node.cc) | `rclcpp/qos_event.hpp` 改为 `rclcpp/event_handler.hpp` | 各传感器独立互斥回调组、`ConstSharedPtr`、丢消息统计及中间件不支持该事件时的回退 |
| [消息转换](../src/ros2/measurement_conversions.cc)、[发布器](../src/ros2/livo_publisher.cc)、[会话测试](../tests/ros2/session_test.cc) | `cv_bridge/cv_bridge.hpp` | 图像编码、内存所有权和时间戳，ROS 1 继续使用原来的头文件 |
| [发布器头](../include/livo_atlas/ros2/livo_publisher.h)及实现 | `tf2_ros/transform_broadcaster.hpp` 和 `tf2/LinearMath/Quaternion.hpp` | 四元数、TF 方向与发布时间 |

前两项是已确认的编译阻塞，TF2 是清理兼容头。依据为 [Jazzy 发行说明](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Releases/Release-Jazzy-Jalisco.rst) 和 [cv_bridge 变更记录](https://github.com/ros-perception/vision_opencv/blob/jazzy/cv_bridge/CHANGELOG.rst)。勿批量替换所有 `.h`，例如保留 `pcl_conversions/pcl_conversions.h`。

## 3. 从干净检出复现依赖

沿用已安装的 ROS 基础环境。第一阶段优先解决旧 Sophus 的可复现性，把数学库 API 升级与 ROS 迁移分开验证。

| 依赖 | 解析与验证 |
| --- | --- |
| Eigen3、PCL、OpenCV、glog | 优先系统开发包，组件清单与 [core.cmake](../cmake/core.cmake) 一致。沿用 [glog_target.cmake](../cmake/glog_target.cmake) 的 CMake 配置和 `libglog.pc` 回退。 |
| GTSAM | 保持 `find_package(GTSAM 4.2 CONFIG REQUIRED)`。先检查现有配置及 `GTSAM_DIR`，再检查发行版软件包候选。独立库也需要该依赖。 |
| 旧 Sophus | 固定提交 `a621ff2e56c56c839a6c40418d42c3c254424b5c`。在单独副本中用 `SO2::SO2() : unit_complex_(1., 0.) {}` 修正构造。验证 `sophus/se3.h`、非模板 `Sophus::SE3` 及实际链接。 |
| Livox | Jazzy 使用独立工作区构建的[官方驱动](https://github.com/Livox-SDK/livox_ros_driver2)并加载其安装环境。模式 2 编译需要 `livox_ros_driver2` 消息，即使用普通点云回放也要满足。核心不链接硬件 SDK。 |
| 测试与工具 | GTest、Python 3.8+ 用于工程测试。转换器单独使用 Python 3.10+、`rosbags==0.10.9` 和 `numpy==1.26.4`。DDS 回放使用 Jazzy 系统 Python。 |

旧 Sophus 的 [CMake 构建](https://github.com/strasdat/Sophus/blob/a621ff2e56c56c839a6c40418d42c3c254424b5c/CMakeLists.txt) 在构建目录生成 `SophusConfig.cmake`，配置引用源码头和构建出的库。将源码和构建目录一起保留在工作区外的用户目录，显式传 `Sophus_DIR`。只复制配置或只执行安装会遗漏路径。验证时关闭 CMake 用户包注册表查找，防止误用另一份构建。用户已有的第三方源码保持原样。

### 两个脚本的职责

- `scripts/check_dependencies.sh` 只读报告系统、工具链、已加载的 ROS 环境和依赖来源。区分已发现、缺失和版本不符。普通检查只读元数据与文件，编译、链接和 DDS 可用性由后续验收确认。
- `scripts/install_dependencies.sh` 复用检查结果，按发行版安装缺少的系统开发包。提供 `--dry-run` 预览，重复执行时跳过已满足项。无安装权限或无软件包候选时列出缺项和用户前缀接入方式。旧 Sophus、Livox 工作区和 Python 转换环境采用独立步骤，避免自动覆盖现有安装。
- 两者以已加载的 Noetic 或 Jazzy 为目标，先核对系统与 ROS 版本。成功退出码为 `0`，缺依赖或安装失败为 `1`，环境不匹配或参数错误为 `2`。预览成功只代表生成了清单。脚本不修改 shell 启动文件，不切换 ROS 环境，不自动升级系统或安装 CUDA。模式 0 保持直接 CMake 构建。

## 4. 数据与工具

1. [统一回归入口](../tools/run_regression.py) 对编译和回放共用版本映射。ROS 1 对应 Noetic，ROS 2 对应 Jazzy。环境不匹配沿用 `unavailable` 和退出码 `2`，禁止把缺失环境计为成功。
2. [转换工具](../tools/convert_ros1_bag.py) 保留 `Stores.ROS1_NOETIC`，目标改用 `Stores.ROS2_JAZZY`。沿用官方 `CustomPoint.msg` 与 `CustomMsg.msg`。只移除 ROS 1 的 `Header.seq` 并映射 Livox 包名，逐话题核对写回后的记录时间、消息数和载荷。保留现有 writer 元数据版本和 SQLite3 输出。[rosbags 版本记录](https://ternaris.gitlab.io/rosbags/changes.html)
3. [DDS 回放](../tools/run_ros2_baseline.py) 接受带 `metadata.yaml` 的 rosbag2 目录。预读和播放使用相同的 `storage_id=''`，交给 [Jazzy SequentialReader](https://github.com/ros2/rosbag2/blob/jazzy/rosbag2_cpp/src/rosbag2_cpp/readers/sequential_reader.cpp#L92-L94) 解析存储格式。覆盖 SQLite3 与 MCAP，缺元数据或插件要在启动节点前报出目录和原因。维持 Imu、Image、Livox CustomMsg 的输入范围。已有目录先验证复用，无需批量重转。
4. 轨迹内部序列名统一为 `ros2_baseline`，写入与复制使用同一个值，对外仍为 `trajectory.tum`。保留 `summary.json`、分离的 stdout 与 glog 日志、退出码和输入摘要。
5. 仅对本地 DDS 测试和回放进程设置 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`，清除其环境中继承的 `ROS_LOCALHOST_ONLY`，保留独立 `ROS_DOMAIN_ID`。正常启动遵循部署环境的发现策略。[Jazzy 发现配置](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Advanced/Improved-Dynamic-Discovery.rst)

## 5. 验收与回退

| 阶段 | 足以判定通过的证据 |
| --- | --- |
| 本地源码迁移 | 模式 0 的 CTest、公共头编译和安装消费者，模式 1 的构建、测试、关停与隔离快照回放通过。脚本和工具正反例通过。缺少的独立 Python 环境单列待验。 |
| Jazzy 实机 | 同一提交在干净工作区完成构建、安装消费者、DDS 测试和 Launch 启动。分别记录 SQLite3 与 MCAP 的真实读取结果。在两份数据上核验传感器计数、载荷、有限轨迹、TF、子地图查询、回环归档和正常关停。 |

优先用 `Retail_Street.bag` 做短回放，再用它和 `CBD_Building_01.bag` 分别完成全程验证。显式启用回环和位姿图优化，区分发起查询、接受回环和提交位姿版本。没有接受回环的回放只证明运行路径，优化提交须有其他实测或确定性测试覆盖。不同 CPU 和库版本允许数值差异，记录输入、配置、轨迹差异与原因，不以逐位相等或固定回环数判定。

按职责分开提交。故障定位先核对提交、加载的环境、依赖前缀与消息定义，再检查节点行为。需要回退时在独立目录重新构建上一已验证提交，保留原始 bag、失败日志和历史报告。仅本地验证完成时，文档明确写明 Jazzy 实机待验。
