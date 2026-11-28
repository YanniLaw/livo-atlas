# Humble 在线高斯查看器

ROS1 Noetic 和 ROS2 Humble 从同一入口 `python3 -m tools.gaussian_viewer` 启动。加载对应
ROS 环境后，入口读取 `ROS_VERSION` 选择传输适配。窗口、标定、相机操作、关键帧锚点和
回执过滤共用一份逻辑。位姿转换使用 NumPy，在两个环境中采用相同的 xyzw 四元数约定。

| 话题 | Noetic | Humble |
| --- | --- | --- |
| `/keyframe_trajectory` | 订阅 latched 轨迹，队列 1 | Reliable、transient local，深度 1 |
| `gaussian_view/request`、`gaussian_view` | 队列 1 | Reliable、volatile，深度 1 |

相机话题沿用相对名称并支持 ROS remap。Qt 墙钟定时器处理接收邮箱、更新窗口和发出请求。
Noetic 由 rospy 回调交付消息，Humble 每次定时器触发时用单线程 executor 做一次非阻塞
轮询。两边共用有界邮箱。Qt 接管窗口关闭和进程信号，退出时释放适配器及订阅。

鼠标操作和位姿版本按既有 Noetic 的口径验收。用实际 Humble 消息测试晚加入，在查看器
创建订阅前只发布一次轨迹，并检查收到首个请求。之后用现有 Humble 容器、宿主 CUDA
worker 和 Retail Street ROS2 bag 做短回放及完整 1× 回放。检查松手后最终位姿出图、
回环后沿用原锚点、版本单调及正常退出，记录与 Noetic 同口径的延迟和分段时间。
完整回放使用 Retail，留存回执、日志和窗口截图。
