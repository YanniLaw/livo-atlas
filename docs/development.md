# livo-atlas 开发环境

使用独立的 C++17 核心、Ubuntu 20.04 / Noetic 或 Ubuntu 24.04 / Jazzy。ROS 1 和 ROS 2 分别使用自己的工作区，跨机器只同步源码和需要的数据。不要复制 CMake 缓存、安装目录或 Python 虚拟环境。

## 第三方库

以下命令从包根目录执行。先加载目标 ROS 环境，再为该平台准备依赖。常规依赖优先使用系统开发包，包含 Eigen3、PCL、OpenCV、glog、GTSAM 4.2 和测试用的 GTest。

- glog 可由 CMake 配置或 `pkg-config` 的 `libglog` 提供。
- GTSAM 的非系统安装用 `-DGTSAM_DIR=/path/to/lib/cmake/GTSAM` 指向配置目录。独立核心也需要它。可以只为提供数学库加载相应前缀，然后显式选取模式 0。
- 其他用户安装前缀可以加入 `CMAKE_PREFIX_PATH`。显式选择时把对应的 `-D<包名>_DIR` 传给 CMake 或 colcon 的 `--cmake-args`。SDK 消费者也需要访问这些依赖。

### 复现旧 Sophus

视觉前端使用 `sophus/se3.h` 和非模板 `Sophus::SE3`。已有兼容版本时，直接导出其 `Sophus_DIR`。新机器可在工作区外创建独立副本。下面的补丁只修正旧构造函数向复数实部和虚部赋值的编译错误。

```bash
PKG="$PWD"
SOPHUS_SRC="$HOME/.local/src/livo-sophus-a621ff2e"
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

Jazzy 接入需要 `livox_ros_driver2` 消息，即使传感器配置选择普通点云。按[官方驱动说明](https://github.com/Livox-SDK/livox_ros_driver2)在独立工作区构建 Jazzy 版本。先加载 `/opt/ros/jazzy/setup.bash`，再加载驱动工作区的 `install/setup.bash`。独立核心无需驱动。

ROS 1 bag 转换使用独立的 Python 3.10+ 环境，固定 `rosbags==0.10.9`、`numpy==1.26.4`。输入为官方 Livox 消息目录与原始 bag。DDS 回放从加载过 Jazzy 和工作区的终端调用系统 Python，避免转换环境覆盖 ROS Python 包。见[转换和回放](ros-builds.md#将官方-ros1-bag-转为-rosbag2)。
