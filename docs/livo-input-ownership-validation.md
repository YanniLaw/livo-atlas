# 节点接入与核心输入边界验证

行为基线为 `f838348`，候选为 `ccce207`。ROS1、ROS2 的运行节点直接持有订阅和发布器。
消息转换结果通过 `LivoSystem::Enqueue()` 进入系统内部的 FIFO，共用处理线程调用
`ProcessSensors()`，位姿图继续异步推进。高斯、轨迹及几何输出接收同一已提交增量。
[方案](superpowers/specs/2026-12-02-livo-input-ownership-design.md) ·
[实施计划与复现入口](superpowers/plans/2026-12-02-livo-input-ownership.md)

## 接口变化

- 共用应用头为 `include/livo_atlas/app/livo_node.h`，两套 ROS 接入分别在 `src/ros1/livo_node.cc`
  和 `src/ros2/livo_node.cc`。自定义 ROS 接入可组合已安装的消息转换、发布器和核心 API。
- 异步生产者使用 `Enqueue()` 或 `FailInput()`，系统所有者执行处理、后端交付和排空。
  已安装 SDK 的同步输入继续通过 `AddLidar()`、`AddImu()` 和 `AddImage()`。
  新的核心对象布局需要重新编译使用方。
- 测试覆盖入队与同步输入等价、封口时的入队拒绝、已派发尾部、多个入口的首个故障，
  以及已记录输入故障优先于常规 `Update()` 中的后端交付。

## 构建与退出

独立 SDK 83 项 CTest 和安装后的外部消费者通过。安装的核心库依赖检查中 ROS 库计数为 0。
外部消费者的 LO 场景经 `Enqueue()` 和 `ProcessSensors()` 运行，其余场景继续验证同步 API。

Noetic 91 项 CTest 和 46 项原生 `rostest` 通过。后者包含 LiDAR 回调 41 项、全局输出时钟
4 项和关键帧轨迹退出 1 项。高斯启动和收尾三项受控 worker 用例通过，覆盖已有输出路径、
暂停时钟时的渲染发布与持久化，以及报告写入失败。实际程序集成测试均使用共享节点实现。

输入故障先于常规后端交付的用例在补丁前的核心二进制上失败。在同一测试使用
`ccce207` 时通过。

Humble 95 项 CTest 和同样三项高斯 smoke 通过。两端的默认 GTest 各有 11 项按环境跳过，
分别需要独立 CUDA worker 或受控调度测试。已执行的测试包含两种入口的首错检查和后端交付顺序回归。

## 真实 GPU 收尾

Noetic 用 `ccce207` 回放 Retail Street 前 20 秒，GPU 为 RTX 4060 Laptop。
使用 Torch 2.3.0+cu121、gsplat 1.5.3 和独立 Python worker。17 个关键帧产生一个持久化
高斯资产，worker 正常停止。高斯报告、`map.json` 和 SLAM 归档的最终位姿版本均为 0。

## Noetic 数据回放

候选在 Release 下固定 CPU 0、`OMP_THREAD_LIMIT=1`，以 1 倍速顺序回放。基线采用
相同实现版本与参数的已验证回放产物。进程加载记录核对了候选节点和各项目库的实际路径。
Retail Street 与 CBD Building 01 的 10 秒冒烟均产生 98 条相同的局部位姿和 16 个
哈希一致的原始关键帧文件。子地图封口，输入丢失和拒绝计数均为 0，ROS 输出摘要一致。

| 整包数据 | LiDAR / IMU / 图像 | 相同局部位姿 | 相同原始关键帧文件 | 封口子地图 | 回环查询 / 接纳 / 最终位姿版本 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Retail Street | 1355 / 27447 / 1355 | 1352 | 517 | 13 | 13 / 2 / 2 |
| CBD Building 01 | 1187 / 23988 / 1187 | 1184 | 292 | 10 | 10 / 1 / 1 |

两份整包均回放至 EOF，局部轨迹逐值相同，子地图及环路归档一致并封口。
两轮的 `/cloud_registered` 和 `/rgb_img` 语义摘要完全一致。输入传输丢失、转换拒绝、
系统拒绝和溢出均为 0。

随后以同一亲和性和线程配置在本机补跑了两个基线，对照结果仍逐项一致。
下表为候选相对新跑基线的 P95 / P99 变化，单位为毫秒。

| 阶段 | Retail Street | CBD Building 01 |
| --- | ---: | ---: |
| LiDAR 队列驻留 | −1.15 / +5.58 | +1.28 / +2.22 |
| IMU 队列驻留 | −0.27 / −1.32 | +0.45 / +2.18 |
| 图像队列驻留 | −0.35 / −0.54 | +2.84 / +3.01 |
| 前端计算 | −0.18 / −2.01 | −0.17 / −0.49 |
| 归档发布至确认 | −2.90 / −0.83 | −7.16 / +4.62 |

Retail 的 LiDAR 队列驻留 P99 由 14.48 ms 增至 20.06 ms，超过 20 ms 的样本由
8 增至 14，总样本为 1355。候选与保留基线相比，CBD 的 LiDAR 和 IMU P95 曾高出约
6 至 8 ms，换用新跑基线后差值收窄到 1.28 ms 和 0.45 ms。本轮每袋各有一次候选整包回放，
分位数记录反映本次运行。

本机执行记录位于工作区 `validation/livo-transport-20261202/`。
`sdk-final/` 保存独立 SDK 报告，`ros-verification.json` 汇总双 ROS 测试，
`noetic/replay/matrix-audit-final.json` 记录六组对照及归档核验。
真实 CUDA 命令与位姿版本核验见 `gpu-commands.json` 和 `gpu-version-check.json`。
