# 在线高斯自由相机

虚拟相机可在 SLAM 回放期间查询当前高斯地图。冻结地图上的两块互补选取和此前的选块质量
对照见[两块覆盖对照](gaussian-pair-coverage.md)。
Noetic 和 Humble 共用鼠标交互查看器，可旋转、平移和缩放虚拟相机。[交互查看器](gaussian-interactive-viewer.md)

## 参数与消息

已有在线 Gaussian 持久化会话中，在 `config/gaussian.yaml` 启用如下选项。

```yaml
gaussian:
  enabled: true
  persist_submaps: true
  free_camera_enabled: true
  free_camera_interval_ms: 250
```

派发间隔在 100 至 60,000 ms 之间。单次 worker 等待沿用 `joint_render_timeout_ms`。
默认关闭。持久化和 worker 的启动方式沿用[在线 Gaussian 配置](online-gaussian.md)。

向 `gaussian_view/request` 发送 `livo_atlas/GaussianViewRequest`。使用递增且非零的
`request_id`，填写针孔图像的宽高和按行展开的 `k`。内参以原始整数像素为中心。
`parent_frame` 写 `odom` 或 `map`，`parent_from_camera` 给出相机光学坐标系在该父
坐标系中的米制位姿。适配层将其转换为渲染所用的父坐标到相机变换。

`gaussian_view` 上的 `livo_atlas/GaussianView` 用一条消息携带请求号、地图序列、位姿版本、
选中的子地图、覆盖像素、耗时和 RGB8 图像。图像光学坐标系为 `gaussian_view_optical`。
空视野保留结果元数据，图像为空。图像尺寸至多 1,000,000 像素，每次渲染最多两块和
20,000 个高斯。

`gaussian_view/expired` 上的 `livo_atlas/GaussianViewExpiry` 携带 `request_id` 和
`pose_version`。Noetic 发布队列深度为 1，Humble 使用 reliable、volatile、深度为 1。

`latency_seconds` 从 mapper 接收请求计至接受回执，`worker_seconds` 还包含该作业的
socket 收发。`render_seconds` 包含选中参数的读取、光栅化和 RGB 打包。显存字段为
worker 的 PyTorch 分配峰值。

## 调度和版本

ROS 回调只交付最新待处理请求，映射 owner 在派发时绑定已同步的地图。训练、持久化、
修复和渲染使用同一个 worker 邮箱。多个相机请求积压时合并，位姿或地图序列已过期的
回执被拒绝。回环从 `odom` 切到 `map` 后，使用当前坐标系提交新请求。

Mapper 在最新请求的渲染结果仅因地图序列变化过期时，发布对应请求号和位姿版本。
通知通过单槽交接，新请求、停止或位姿版本更新会使尚未发布的旧通知失效。
查看器可用匹配的通知提前重试一次，仍遵守发送间隔。没有匹配通知时使用 500 ms
超时触发重试。[查看器重试行为](gaussian-interactive-viewer.md)

worker 在内容确认后预建局部高斯摘要，位姿变化时直接用新绑定投影。资产被裁剪时回收
关联摘要和参数缓存。每次只渲染按互补覆盖选中的资产，最近两份校验过的磁盘参数可复用。
持久块首次进入相机缓存时，worker 核对已确认的资产身份和清单摘要，只读取高斯参数载荷。
训练恢复及需要保留观测的联合渲染使用完整状态接口。
一次相机的投影或渲染计算失败会返回对应错误，并由 mapper 计入预览统计。

单独启用自由相机时，若同步确认期间同一位姿版本的地图序列继续前进，Mapper 可在下一轮
内容作业前补同步一次。成功追上当前地图后派发相机，补同步仍落后且有待处理内容时
照常让行。新请求合并时沿用该次调度的同步次数。

单独启用自由相机时，符合条件的相机请求可在尚未入队的普通训练预览保存前派发一次。
此机会按待保存的预览作业计数。请求合并后共用该机会，地图同步达到上限或相机出图后
安排预览保存，PNG 和 JSON 都写好后发布对应路径。

需要分解请求等待时，在节点环境用 `GLOG_vmodule=free_camera_scheduler=1` 启用诊断。
`livo_atlas camera trace` 日志用单调时钟微秒和请求号对应进入、派发、覆盖及回执，并
记录 Mapper 邮箱的作业起止。`map_sync` 事件包含当前及已确认的地图序列、位姿版本和
同步次数，标出同步入队和让行。作业区间可与请求等待区间求交，区分训练、保存和地图同步。

## Noetic 验收口径

Retail Street 和 CBD Building 01 均以 1 倍速完整回放，按场景做开关配对，核对 bag、
编译产物、有效配置和输入计数。相机脚本从实时关键帧轨迹取得与当前地图同坐标系的位姿，
加入确定偏移并保持若干请求。脚本在两侧都运行，端到端延迟从发送请求计至 ROS 收到结果。
在线图像计数截止于根据输入时间线推导的保守截止时刻。

地图恢复时间从脚本观测到新位姿版本开始计时。每个回执以其实际派发版本为准，旧版本
丢弃另由 mapper 计数和受控延迟回执的原生回归核验。颜色变化统计使用相同请求位姿和
位姿版本的样本，并记录地图序列是否变化。

## 实测

四次回放均完整接收输入并正常封口。两包的开关对照具有相同输入计数，同场景的
`trajectory.tum` 和前端 `mat_out.txt` 逐字节一致。Retail 最终位姿版本为 2，封口
13 块。CBD 最终位姿版本为 1，封口 10 块。

| 场景 | 在线非空图像（按位姿版本） | 覆盖中位数 | 端到端 P95 | 选块 P95 | 过期回执 / 自由相机失败 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Retail Street | 232（224 / 6 / 2） | 93.48% | 357.67 ms | 7.93 ms | 20 / 0 |
| CBD Building 01 | 279（276 / 3） | 78.33% | 333.01 ms | 7.77 ms | 12 / 0 |

脚本看到地图更新后，Retail 版本 1 和 2 分别在 3.184 s 和 0.244 s 收到首张相应图像，
CBD 版本 1 在 2.225 s 收到首张图像。末段分别有两张和三张最终版本图像。

| 场景 | 前端阶段 P95 关闭 → 开启 | 训练调用 P95 关闭 → 开启 | 训练调用数 | PyTorch 预留峰值 |
| --- | ---: | ---: | ---: | ---: |
| Retail Street | 46.06 → 46.35 ms | 195.62 → 191.64 ms | 339 → 328 | 112 → 116 MiB |
| CBD Building 01 | 57.82 → 59.21 ms | 194.92 → 191.83 ms | 152 → 152 | 112 → 114 MiB |

每个场景做了一组开关配对。Retail 关闭预览的回放期间，短时原生测试固定在不同物理核上。
PyTorch 分配峰值均约 96.5 MiB。选中参数读取、光栅化和打包的合计 P95 分别为
17.97 ms 和 129.88 ms。同相机且位姿版本相同的换块样本中，
Retail 4 次，CBD 2 次，RGB MAE 最大为 0.190 和 0.157。这些样本的地图序列均有变化，
数值包含训练内容变化与换块的共同影响。

后续用 CBD 1× 配对回放测了持久块轻量加载。两轮均启用相机，缓存未命中 P95 从
171.13 ms 降至 10.55 ms，非空图像端到端 P95 从 315.29 ms 降至 276.66 ms。
[轻量加载对照](superpowers/plans/2026-11-30-gaussian-online-camera-loading.md)

## 复现与证据

工作区复现目录为 `validation/gaussian-online-view-20261128/`。在数据与 Noetic 构建
目录可用时，把 `run_replay.py`、`observe.py` 和 `verify_replay.py` 放进新的验证目录，
用项目 GPU 环境执行 `run_replay.py`，再用 `verify_replay.py` 核验回执和源文件摘要。
脚本的 `--devel`、`--worker-python` 可指定构建和 worker Python。

`comparison.json` 汇总开关配对，`verification-retained.json` 记录留存复验。为节省空间，
验证目录内的重放观测和状态数组已按 `compaction-manifest.json` 记录摘要后清理。回执、
运行配置、封口元数据、轨迹及相机样图留在验证目录。原始 bag 用于复跑。
在验证目录执行 `sha256sum -c study-files.sha256` 可核对留存的关键证据。
编译、四个原生测试目标和 488 项 Python/CUDA 回归日志位于
`validation/gaussian-online-free-camera-20261128/`。
