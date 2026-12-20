# livo-atlas 开发环境

使用独立的 C++17 核心、Ubuntu 20.04 / Noetic 或 Ubuntu 24.04 / Jazzy。ROS 1 和 ROS 2 分别使用自己的工作区，跨机器只同步源码和需要的数据。不要复制 CMake 缓存、安装目录或 Python 虚拟环境。

## 第三方库

以下命令从包根目录执行。先加载目标 ROS 环境，再为该平台准备依赖。常规依赖优先使用系统开发包，包含 Eigen3、PCL、OpenCV、glog、GTSAM 4.2 和测试用的 GTest。

- glog 可由 CMake 配置或 `pkg-config` 的 `libglog` 提供。
- GTSAM 的非系统安装用 `-DGTSAM_DIR=/path/to/lib/cmake/GTSAM` 指向配置目录。独立核心也需要它。可以只为提供数学库加载相应前缀，然后显式选取模式 0。
- 其他用户安装前缀可以加入 `CMAKE_PREFIX_PATH`。显式选择时把对应的 `-D<包名>_DIR` 传给 CMake 或 colcon 的 `--cmake-args`。SDK 消费者也需要访问这些依赖。

Ubuntu 24.04 / Jazzy 在本地容器验证时使用 `ros-jazzy-gtsam`。本次测试过的 Ubuntu
`libgtsam-dev 4.2.0+dfsg-1build1` 导出了缺少 `libCppUnitLite.a` 的 CMake 目标。
若配置时出现该错误，先检查 CMake 缓存中的 `GTSAM_DIR`。已安装 ROS 版本时，在干净构建目录显式传入
`-DGTSAM_DIR=/opt/ros/jazzy/lib/cmake/GTSAM`。

### 复现旧 Sophus

视觉前端使用 `sophus/se3.h` 和非模板 `Sophus::SE3`。已有兼容版本时，直接导出其 `Sophus_DIR`。新机器可在工作区外创建独立副本。下面的补丁只修正旧构造函数向复数实部和虚部赋值的编译错误。

```bash
PKG="$PWD"
SOPHUS_SRC="$HOME/.local/src/livo-sophus-a621ff2e"
mkdir -p "$HOME/.local/src"
git clone https://github.com/strasdat/Sophus.git "$SOPHUS_SRC"
git -C "$SOPHUS_SRC" checkout --detach a621ff2e56c56c839a6c40418d42c3c254424b5c
git -C "$SOPHUS_SRC" apply --check "$PKG/scripts/patches/sophus-a621ff2e.patch"
git -C "$SOPHUS_SRC" apply "$PKG/scripts/patches/sophus-a621ff2e.patch"
export Sophus_DIR="$SOPHUS_SRC/build"
cmake -S "$SOPHUS_SRC" -B "$Sophus_DIR" -DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=ON
cmake --build "$Sophus_DIR" --target Sophus --parallel 1
```

新终端需重新导出 `Sophus_DIR`。旧版在构建目录生成 `SophusConfig.cmake`，其中引用源码目录下的头文件和构建目录下的 `libSophus.so`。保留这两个目录，配置工程时传入 `-DSophus_DIR="$Sophus_DIR"`。修补已完成时不重复应用补丁。

### Livox 和回放工具

Jazzy 默认使用 Cyclone DDS，依赖脚本包含 `ros-jazzy-rmw-cyclonedds-cpp`。
编译后加载当前工作区即可选用默认实现，详见[中间件选择与检查](ros-builds.md#默认中间件)。

Jazzy 接入需要 `livox_ros_driver2` 消息，即使传感器配置选择普通点云。按[官方驱动说明](https://github.com/Livox-SDK/livox_ros_driver2)在独立工作区构建 Jazzy 版本。先加载 `/opt/ros/jazzy/setup.bash`，再加载驱动工作区的 `install/setup.bash`。独立核心无需驱动。

ROS 1 bag 转换使用独立的 Python 3.10+ 环境，固定 `rosbags==0.10.9`、`numpy==1.26.4`。输入为官方 Livox 消息目录与原始 bag。DDS 回放从加载过 Jazzy 和工作区的终端调用系统 Python，避免转换环境覆盖 ROS Python 包。见[转换和回放](ros-builds.md#将官方-ros1-bag-转为-rosbag2)。

## 检查与安装

在已经安装目标 ROS 基础环境的 Ubuntu 上，从包根目录运行。为免串用前缀，每个新终端仅加载一个 ROS 版本。Noetic 使用 `source /opt/ros/noetic/setup.bash`。Jazzy 使用以下示例。

```bash
source /opt/ros/jazzy/setup.bash
source /path/to/livox_driver_ws/install/setup.bash
export Sophus_DIR="$HOME/.local/src/livo-sophus-a621ff2e/build"
bash scripts/check_dependencies.sh
bash scripts/install_dependencies.sh --dry-run
```

检查脚本读取系统包状态、GTSAM 配置、旧 Sophus 路径和 Jazzy 的 Livox 消息目录。版本和文件检查只能用于预检。编译、链接和 DDS 回放分别验收，见[构建说明](ros-builds.md)。

安装预览只列出缺项和可安装的包。准备好修改本机系统包时，执行 `bash scripts/install_dependencies.sh`。安装脚本仅在有缺失软件包且存在候选版本时调用 `apt-get install`。它不更新系统软件源，也不会下载 Sophus、构建硬件驱动或安装 CUDA。

| 退出码 | 含义 |
| --- | --- |
| 0 | 检查通过、安装并复检通过，或成功生成预览 |
| 1 | 仍有缺项、版本不符或安装失败 |
| 2 | 参数错误，或当前系统与 ROS 版本不匹配 |

首次部署若缺少 Eigen 等基础开发包，可先安装系统包，再按本文准备 Sophus 与 Livox，最后复检。共享机器没有安装权限时可让管理员准备系统包，或将用户构建的依赖前缀加入 `CMAKE_PREFIX_PATH`。检查脚本按 Ubuntu 软件包名检查通用依赖，手动安装时还需通过 CMake 配置确认实际解析结果。

## 跨电脑开发

1. 在目标机器创建单独工作区，把同一 Git 提交检出到 `src/livo-atlas`。用 `git rev-parse HEAD` 核对版本。仅在本地提交的修改不会随远程克隆自动出现。
2. 使用 VSCode Remote SSH 打开服务器上的工作区根目录。从集成终端加载 Jazzy、Livox 和依赖路径，再编译工程。开发调试建议使用 `RelWithDebInfo`，内存紧张时限制构建并发。
3. C/C++ 扩展的 `compileCommands` 指向工作区内的 `build/livo_atlas/compile_commands.json`。使用 clangd 时传入对应的 `--compile-commands-dir`。本地与远程各自使用本机生成的数据库。
4. 数据集与结果放在源码树外。每次启动指定新的 `output_directory`，回归工具的 `--output` 同样需要新目录。保留提交号、构建元数据、输入摘要与 `summary.json` 便于跨机对照。

从 Jazzy 工作区根目录执行以下开发构建。切换编译器或发行版时使用新构建目录。

```bash
export CMAKE_BUILD_PARALLEL_LEVEL=1
colcon build --packages-select livo_atlas --cmake-args \
  -DLIVO_ATLAS_ROS_VERSION=2 -DSophus_DIR="$Sophus_DIR" \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DBUILD_TESTING=ON
source install/setup.bash
ros2 launch livo_atlas mapping_avia.launch.py use_sim_time:=true
```

独立核心选择 `-DLIVO_ATLAS_ROS_VERSION=0`，参见[普通 CMake 工程](core-build.md#普通-cmake-工程)。
Noetic 使用[单独的 catkin 工作区](ros-builds.md#noetic)。Jazzy 当前为源码迁移版本，实机状态以[实施计划](ros2-jazzy-migration-plan.md)为准。
