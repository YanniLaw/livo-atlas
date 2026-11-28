# Noetic 高斯自由相机查看器

Qt5 查看窗口通过已有的 `gaussian_view/request` 和 `gaussian_view` 与在线 SLAM 节点通信。
窗口显示真实 RGB、地图序列、位姿版本、请求号及等待状态。[在线自由相机配置](gaussian-online-free-camera.md)

## 启动

按在线配置启动节点和 CUDA worker，并在启动参数中开启自由相机与全局关键帧轨迹。
轨迹要求启用全局输出、关键帧和 online 子地图。窗口读取 `keyframes/dataset.yml`，
使用与当前传感器标定一致的 Pinhole 导出文件。可复用同一标定下先前导出的文件，在
建图开始前启动窗口。[Gaussian 启动参数](gaussian-online-free-camera.md#参数与消息) ·
[轨迹启动参数](keyframe-trajectory.md#配置与构建)

加载 Noetic 及工程的 devel 环境，在包根目录用可导入 `rospy`、`tf`、生成的
`livo_atlas.msg`、PyQt5、NumPy 和 PyYAML 的 Python 启动窗口。Ubuntu 20.04
提供 `python3-pyqt5` 软件包。查看器与在线节点在同一主机上运行。

```bash
source /opt/ros/noetic/setup.bash
source /path/to/livo-atlas_ws/devel/setup.bash
/usr/bin/python3 -m tools.gaussian_viewer \
  --calibration /path/to/slam/keyframes/dataset.yml
```

`--focus-distance` 默认为 4 m，`--interval-ms` 默认为 250 ms。若节点采用更长的相机
派发间隔，可相应提高客户端间隔。同一在线会话使用一个交互相机请求流。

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

本次也用 Noetic 实际生成的消息注入了轨迹超限、有效轨迹恢复和生产者重启，核对显示状态
及相机请求。证据位于工作区 `validation/gaussian-interactive-viewer-20261128/`。

## 整包回放方法

使用 `QT_QPA_PLATFORM=offscreen` 运行实际 Qt 窗口，通过 Qt 事件执行绕转、平移和缩放，
节点与 CUDA worker 在独立 Noetic master 下接收 1× bag 回放。手势回执将窗口实际显示的
RGB 与 ROS 请求号配对。松手延迟从事件送到 Qt 开始计时，包含请求限频、训练作业间的
调度、worker 渲染、ROS 传输及窗口更新。非空图像计数截至保守的 bag 输入截止时间，
回环前后用相对变换核对相机是否保持在同一锚点上。

## Noetic 实测

Retail Street 与 CBD Building 01 均完整接收输入，正常结束并封口。两包均由 Qt
显示了 640×512 的 RGB，回环后的首张图像在回放结束前到达。绕转和平移都保留了松手点，
在限频允许后发出最终请求。回环前后的相机相对锚点变换误差小于 `1e-8`。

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

## 复验材料

完整日志、请求与出图时序、截图及复现脚本留在工作区
`validation/gaussian-interactive-view-20261128/`。两包最终回执分别位于
`final/retail/receipt.json` 和 `final/cbd/receipt.json`，证据校验命令见验证目录的
`README.md`。验证过程生成的大型训练状态和关键帧数据已记录文件摘要后清理，重跑仍使用
原始 bag。
