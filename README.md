# FAST-LIVO2

本工程以 `livo-atlas` 为包目录开展重构。[重构文档](docs/README.md)包含目标架构、阶段验收、跨电脑验证步骤及 C++ 编码约定。

跨电脑的构建、CTest、安装消费和可选 bag 回归入口见 [工程回归工具](docs/regression-tools.md)。

当前源码面向独立 C++17 核心库、ROS1 Noetic 和 ROS2 Jazzy。两个 ROS 版本共用
`src/app/livo_main.cc` 入口、`LivoSystem` 处理流程和参数清单，接入层只负责
各自的 ROS API。构建操作见
[双版本说明](docs/ros-builds.md)，职责目录和旧头路径迁移见
[源码组织](docs/core-build.md#源码组织与-include-迁移)。
当前命名迁移、职责边界与验证见 [整理记录](docs/p4-naming-validation.md)。
关键帧选择、独立快照与位姿版本存储见[数据集说明](docs/keyframe-dataset.md)，
两端默认关闭，启用方式和跨电脑读取命令均在该文档中。
子地图成员索引与按位姿版本重建见[子地图说明](docs/submap-dataset.md)。
离线导出选定位姿版本的图像、相机与 LiDAR 初始化种子见[COLMAP 研究数据导出](docs/colmap-export.md)。
在线回环检测和位姿图优化通过启动参数启用，默认关闭。配置、停止及只读检查见
[在线回环说明](docs/online-loop-backend.md)。
当前全局位姿与 `map -> camera_init` TF 默认关闭，配置和时间语义见
[全局输出说明](docs/global-pose-output.md)，阶段证据见[验证报告](docs/p6-02c3a-validation.md)。

## FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry

### 📢 News

- 🔓 **2025-01-23**: Code released!  
- 🎉 **2024-10-01**: Accepted by **T-RO '24**!  
- 🚀 **2024-07-02**: Conditionally accepted.

### 📬 Contact

For further inquiries or assistance, please contact [zhengcr@connect.hku.hk](mailto:zhengcr@connect.hku.hk).

## 1. Introduction

FAST-LIVO2 is an efficient and accurate LiDAR-inertial-visual fusion localization and mapping system, demonstrating significant potential for real-time 3D reconstruction and onboard robotic localization in severely degraded environments.

**Developer**: [Chunran Zheng 郑纯然](https://github.com/xuankuzcr)

<div align="center">
    <img src="pics/Framework.png" width = 100% >
</div>

### 1.1 Related video

Our accompanying video is now available on [**Bilibili**](https://www.bilibili.com/video/BV1Ezxge7EEi) and [**YouTube**](https://youtu.be/6dF2DzgbtlY).

### 1.2 Related paper

[FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry](https://arxiv.org/pdf/2408.14035)  

[FAST-LIVO2 on Resource-Constrained Platforms](https://arxiv.org/pdf/2501.13876)  

[FAST-LIVO: Fast and Tightly-coupled Sparse-Direct LiDAR-Inertial-Visual Odometry](https://arxiv.org/pdf/2203.00893)

[FAST-Calib: LiDAR-Camera Extrinsic Calibration in One Second](https://www.arxiv.org/pdf/2507.17210)

### 1.3 Our hard-synchronized equipment

We open-source our handheld device, including CAD files, synchronization scheme, STM32 source code, wiring instructions, and sensor ROS driver. Access these resources at this repository: [**LIV_handhold**](https://github.com/xuankuzcr/LIV_handhold).

### 1.4 Our associate dataset: FAST-LIVO2-Dataset
Our associate dataset [**FAST-LIVO2-Dataset**](https://connecthkuhk-my.sharepoint.com/:f:/g/personal/zhengcr_connect_hku_hk/ErdFNQtjMxZOorYKDTtK4ugBkogXfq1OfDm90GECouuIQA?e=KngY9Z) used for evaluation is also available online.

### 1.5 Our LiDAR-camera calibration method
The [**FAST-Calib**](https://github.com/hku-mars/FAST-Calib) toolkit is recommended. Its output extrinsic parameters can be directly filled into the YAML file. 

## 2. Prerequisited

### 2.1 Ubuntu and ROS

开发平台为 Ubuntu 20.04 / ROS1 Noetic 与 Ubuntu 24.04 / ROS2 Jazzy。ROS2 仅接受 Jazzy。
Jazzy 默认使用 [Cyclone DDS](docs/ros-builds.md#默认中间件)，运行依赖为 `ros-jazzy-rmw-cyclonedds-cpp`。加载工作区后即可[同机回放](docs/ros-builds.md#同机-cyclone-dds-回放)，详见[容器验收记录](docs/ros2-jazzy-migration-plan.md#jazzy-默认使用-cyclone-dds)。
新机器请先看[依赖检查与安装](docs/development.md)及[双版本构建](docs/ros-builds.md)。

### 2.2 PCL && Eigen && OpenCV

PCL>=1.8, Follow [PCL Installation](https://pointclouds.org/). 

Eigen>=3.3.4, Follow [Eigen Installation](https://eigen.tuxfamily.org/index.php?title=Main_Page).

OpenCV>=4.2, Follow [Opencv Installation](http://opencv.org/).

### 2.3 Sophus

Use the [pinned non-template Sophus build](docs/development.md#复现旧-sophus).
Keep its build tree available and export `Sophus_DIR` before configuring.

### 2.4 livo-atlas core

livo-atlas provides its own camera models and image operations. Vikit is no
longer required. See [standalone C++ / Noetic build instructions](docs/core-build.md)
for the current build entry points and supported dependencies.

## 3. Build

Build from the workspace containing `src/livo-atlas`. Use separate workspaces for
[Noetic](docs/ros-builds.md#noetic) and [Jazzy](docs/ros-builds.md#jazzy).
For [standalone C++](docs/core-build.md), select `-DLIVO_ATLAS_ROS_VERSION=0`.

```bash
# ROS 1
source /opt/ros/noetic/setup.bash
catkin_make --only-pkg-with-deps livo_atlas -j1 -DSophus_DIR="$Sophus_DIR"
source devel/setup.bash
```

```bash
# ROS 2, after building livox_ros_driver2 in its own workspace
source /opt/ros/jazzy/setup.bash
source /path/to/livox_driver_ws/install/setup.bash
colcon build --packages-select livo_atlas --cmake-args -DSophus_DIR="$Sophus_DIR"
source install/setup.bash
```

## 4. Run our examples

Download FAST-LIVO2-Dataset from [Global-LVBA](https://github.com/xuankuzcr/Global-LVBA) Section IV.

Launch the node and play the dataset in separate terminals with the same workspace sourced.

```bash
# ROS 1
roslaunch livo_atlas mapping_avia.launch
rosbag play YOUR_DOWNLOADED.bag
```

```bash
# ROS 2, after converting the ROS 1 bag
ros2 launch livo_atlas mapping_avia.launch.py use_sim_time:=true
ros2 bag play Retail_Street.ros2 --clock --rate 0.5
```

See [bag conversion and replay](docs/ros-builds.md#将官方-ros1-bag-转为-rosbag2).


## 5. License

The source code of this package is released under the [**GPLv2**](http://www.gnu.org/licenses/) license. For commercial use, please contact me at <zhengcr@connect.hku.hk> and Prof. Fu Zhang at <fuzhang@hku.hk> to discuss an alternative license.

空间 Gaussian 联合预览通过 `gaussian.joint_render_policy: spatial` 启用；
回放工具对应 `--joint-render-policy spatial`，要求启用 Gaussian 持久化和联合渲染。
默认仍为时间相邻策略，配置、资源边界与验证方式见 [在线 Gaussian](docs/online-gaussian.md)。
