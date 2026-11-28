# Noetic 在线高斯自由相机

虚拟相机可在 SLAM 回放期间查询当前高斯地图。冻结地图上的两块互补选取和此前的选块质量
对照见[两块覆盖对照](gaussian-pair-coverage.md)。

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

`latency_seconds` 从 mapper 接收请求计至接受回执，`worker_seconds` 还包含该作业的
socket 收发。`render_seconds` 包含选中参数的读取、光栅化和 RGB 打包。显存字段为
worker 的 PyTorch 分配峰值。

## 调度和版本

ROS 回调只交付最新待处理请求，映射 owner 在派发时绑定已同步的地图。训练、持久化、
修复和渲染使用同一个 worker 邮箱。多个相机请求积压时合并，位姿或地图序列已过期的
回执被拒绝。回环从 `odom` 切到 `map` 后，使用当前坐标系提交新请求。

worker 在内容确认后预建局部高斯摘要，位姿变化时直接用新绑定投影。资产被裁剪时回收
关联摘要和参数缓存。每次只渲染按互补覆盖选中的资产，最近两份校验过的磁盘参数可复用。
一次相机的投影或渲染计算失败会返回对应错误，并由 mapper 计入预览统计。
