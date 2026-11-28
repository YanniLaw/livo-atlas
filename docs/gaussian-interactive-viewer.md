# 高斯自由相机查看器

Qt5 查看窗口通过已有的 `gaussian_view/request` 和 `gaussian_view` 与在线 SLAM 节点通信。
窗口显示真实 RGB、地图序列、位姿版本、请求号及等待状态。[在线自由相机配置](gaussian-online-free-camera.md)

## 启动

按在线配置启动节点和 CUDA worker，并在启动参数中开启自由相机与全局关键帧轨迹。
轨迹要求启用全局输出、关键帧和 online 子地图。窗口读取 `keyframes/dataset.yml`，
使用与当前传感器标定一致的 Pinhole 导出文件。可复用同一标定下先前导出的文件，在
建图开始前启动窗口。[Gaussian 启动参数](gaussian-online-free-camera.md#参数与消息) ·
[轨迹启动参数](keyframe-trajectory.md#配置与构建)

Noetic 与 Humble 使用同一入口。先加载对应 ROS 和工程环境。查看器与在线节点在
同一主机运行，Python 需要对应的 `rospy` 或 `rclpy`、生成的 `livo_atlas.msg`、
PyQt5、NumPy 和 PyYAML。Ubuntu 提供 `python3-pyqt5` 软件包。

```bash
# Noetic
source /opt/ros/noetic/setup.bash
source /path/to/livo-atlas_ws/devel/setup.bash
```

```bash
# Humble
source /opt/ros/humble/setup.bash
source /path/to/livo-atlas_ros2_ws/install/setup.bash
```

在包根目录运行下列命令。入口按环境的 `ROS_VERSION` 选择传输。

```bash
/usr/bin/python3 -m tools.gaussian_viewer \
  --calibration /path/to/slam/keyframes/dataset.yml
```

`--focus-distance` 默认为 4 m，`--interval-ms` 默认为 250 ms。若节点采用更长的相机
派发间隔，可相应提高客户端间隔。同一在线会话使用一个交互相机请求流。
Humble 的 `/keyframe_trajectory` 使用 reliable、transient local，查看器晚启动时
可收到节点留存的最新轨迹。两个相机话题使用 reliable、volatile。三者的深度均为 1。

| 操作 | 相机动作 |
| --- | --- |
| 左键拖动 | 绕观察点旋转 |
| 中键或右键拖动 | 沿画面轴平移相机和观察点 |
| 滚轮 | 沿观察方向拉近或拉远 |
| R 或 Reset | 锚定当前最新关键帧，并恢复初始距离和相对姿态 |

鼠标移动更新本地相机状态，松手后最终位姿在下一次允许发送时提交。静止时按 1 s
间隔刷新。每次回环后以同一关键帧的新位姿重算相机世界位姿。等新请求出图时，窗口会
标识当前所显示图像的版本以及等待版本。结果按发出的请求和当前轨迹版本校验。
轨迹超预算或报错时暂停相机请求，状态栏标注旧图所属的版本。收到同一生产者更新的有效
轨迹后沿用相机锚点。轨迹生产者重启时清空旧图，在新轨迹中重新选锚点。

## 测试入口

从包根目录运行单元测试和离屏 Qt 事件测试。

```bash
QT_QPA_PLATFORM=offscreen /usr/bin/python3 -m unittest discover -s tests/gaussian_viewer
```

Noetic 使用实际生成的消息注入了轨迹超限、有效轨迹恢复和生产者重启，核对显示状态
及相机请求。证据位于工作区 `validation/gaussian-interactive-viewer-20261128/`。
共用入口在 Noetic 下还验证了晚启动接收留存轨迹、话题重映射、匹配的 RGB 图像显示
及 SIGINT 退出，见 `validation/gaussian-humble-viewer-20261128/noetic-parity/`。

## 整包回放方法

使用 `QT_QPA_PLATFORM=offscreen` 运行实际 Qt 窗口，通过 Qt 事件执行绕转、平移和缩放，
节点与 CUDA worker 处理 1× bag 输入。Noetic 使用独立 master，Humble 使用独立
DDS domain。手势回执将窗口实际显示的
RGB 与 ROS 请求号配对。松手延迟从事件送到 Qt 开始计时，包含请求限频、训练作业间的
调度、worker 渲染、ROS 传输及窗口更新。非空图像计数截至保守的 bag 输入截止时间，
回环前后用相对变换核对相机是否保持在同一锚点上。

## Noetic 实测

以下整包数据基于提交 `990f938`。Retail Street 与 CBD Building 01 均完整接收输入，
正常结束并封口。两包均由 Qt 显示了 640×512 的 RGB，回环后的首张图像在回放结束前到达。
绕转和平移都保留了松手点，在限频允许后发出最终请求。回环前后的相机相对锚点变换
误差小于 `1e-8`。

| 数据集 | 在线非空图像（按位姿版本） | 绕转、平移、缩放至出图 | 请求至出图 P50 / P95 |
| --- | ---: | ---: | ---: |
| Retail Street | 109（102 / 6 / 1） | 600 / 273 / 45 ms | 89.6 / 548.3 ms |
| CBD Building 01 | 107（104 / 3） | 465 / 288 / 75 ms | 85.0 / 589.0 ms |

图像计数从位姿版本 0 开始排列。手势延迟分别取三次操作各自的首张有效图像。窗口呈现
当前稀疏高斯地图的真实输出，遮挡处和覆盖不足区域仍可见空洞。

| 数据集 | Mapper 内 worker 之外 P95 | Worker 往返 P95 | ROS 与窗口余量 P95 | 同步光栅化 P95 |
| --- | ---: | ---: | ---: | ---: |
| Retail Street | 491.8 ms | 27.6 ms | 66.7 ms | 3.3 ms |
| CBD Building 01 | 535.0 ms | 28.4 ms | 65.5 ms | 3.2 ms |

Mapper 内部的余量包含训练、地图同步等调度等待。worker 往返包含 socket 收发及
渲染作业。从客户端请求到实际出图的总时间还含 ROS、Qt 和观测开销。各阶段分位数独立
统计。已显示图像中两包各触发 2 次 checkpoint 加载，最长分别为 206.0 ms 和
169.1 ms，包含校验、解压和复制。

## Humble 实测

使用实际生成消息验证了三个话题的重映射。测试节点在窗口启动前只发布一次轨迹，收到
窗口请求后按请求号发送 640×512 RGB。窗口正常退出。Retail 前 18 秒短回放中，窗口在
晚启动约 33 ms 后收到此前已发布的同一轨迹修订，显示 20 张非空图像，三种鼠标操作的
最终位姿均有图像回执。

Retail Street 以 1× 播放完整的 135.470 s 输入。节点收到 27,447 条 IMU、1,355 帧
LiDAR 和 1,355 帧图像，回放工具核对了序列化输入。窗口在两次回环前后都沿用同一个
关键帧锚点，相对变换最大元素误差为 `8.9e-16`。版本 2 的第一张图像在输入截止前
3.426 s 显示。节点及 CUDA worker 正常退出，13 块成功封口。

| 数据集 | 在线非空图像（按位姿版本） | 绕转、平移、缩放至出图 | 请求至出图 P50 / P95 |
| --- | ---: | ---: | ---: |
| Retail Street | 109（100 / 7 / 2） | 89.4 / 270.0 / 75.0 ms | 129.8 / 746.3 ms |

Mapper 内 worker 之外、worker 往返、ROS 与窗口余量、同步光栅化的 P95 分别为
692.9、33.0、78.6 和 3.3 ms，沿用 Noetic 的分段计时口径。

## 相机调度对照

Noetic Retail 的诊断基线中，最慢七帧的 Mapper 内 worker 之外耗时共 5.54 s。其中
4.46 s 与训练、激活及确认作业重叠，约占 80%。其中 1.96 s 的作业在相机请求到达后
才进入邮箱。部分松手后的首个请求遇到地图更新，回执过期后由查看器的下一次刷新重发。

交互式自由相机在单独启用时，每完成一轮内容作业即可获得一次派发机会。派发前校验已
同步的地图版本，持久化和封口按既有依赖处理。同时启用联合渲染或在线留出评价时，
共用的调度计数仍按两轮内容作业分配机会。受控 worker 测试覆盖地图确认、请求合并、
训练轮转和回环后的旧回执。

每个版本以 1× 播放完整 Retail，在 bag 第 10 至 95 秒以 5 秒间隔触发 18 次 Qt
操作。松手或滚轮事件至对应最终位姿首张图像包含限频、回执丢弃和重发。请求到出图
以实际显示的全部非空图像为样本，两项指标各自统计。

| 平台 | 松手至出图 P95 | 请求至出图 P95 | 过期回执 | 前端 P95 | 在线有效训练步数 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Noetic | 2012 → 745 ms | 631 → 663 ms | 14 → 4 | 46.66 → 46.00 ms | 4220 → 4440 |
| Humble | 1240 → 1312 ms | 916 → 637 ms | 9 → 11 | 52.84 → 53.12 ms | 4820 → 4740 |

各平台两轮的 `trajectory.tum` 和 `mat_out.txt` 分别逐字节一致，四轮均在位姿版本 2
封口 13/13 块。Noetic 实际显示图像从 121 张增至 135 张，需等后续刷新才能出图的
鼠标操作从 4 次降至 0 次。Humble 实际显示图像从 118 张增至 129 张，请求到出图
P95 缩短，松手到出图 P95 略升，需等后续刷新才出图的操作从 1 次增至 2 次。
每个平台每个版本回放一次，分位数按本次实际采样统计。

## 复验材料

工作区的验证目录保存运行命令、请求与出图时序、截图及最终回执。各目录的 `README.md`
有复跑和校验命令。

- Noetic 整包回放在 `validation/gaussian-interactive-view-20261128/`，回执位于
  `final/retail/receipt.json` 和 `final/cbd/receipt.json`。
- Humble 回放在 `validation/gaussian-humble-view-20261128/`，回执位于
  `smoke-verified/receipt.json` 和 `retail/receipt.json`。
- 调度配对回放在 `validation/gaussian-camera-scheduling-20261128/`，含逐请求诊断、
  复跑命令、比较结果和原生测试回执。

验证生成的大型训练状态和关键帧数据已记录文件摘要后清理，复跑使用原始输入。
