# 共用 LivoNode 验证

行为基线为 `a838945`，实现为 `8983c23`。在线节点接管分发器、系统及可选输出，
原有 ROS1、ROS2 接入类继续服务自定义调度。运行期与退出时的输入接纳、后端提交和输出顺序
均按设计验证。[方案](superpowers/specs/2026-12-02-livo-node-ownership-design.md) ·
[实施与复现命令](superpowers/plans/2026-12-02-livo-node-ownership.md)

## SDK 与双 ROS

- 独立 SDK 83 项 CTest 及安装后的外部消费者通过。结果使用 `8983c23` 的干净源码。
- Noetic 91 项 CTest 通过。对基线和候选分别执行高斯无效输出路径用例，已有目录和标记保持，
  系统输出目录尚未创建。候选的空闲退出、暂停时钟时的渲染发布与持久化收尾、收尾报告写入失败用例通过。
- Noetic 显式运行的三个 `rostest` 套件通过。`lidar_callbacks` 41 项、`global_output_clock`
  4 项、`keyframe_trajectory_shutdown` 1 项。`catkin_make run_tests_livo_atlas` 和结果汇总均成功。
- Humble 95 项 CTest 及三项高斯 smoke 通过。默认套件跳过 8 项需要真实 CUDA worker
  的用例和 3 项需要独立控制调度的用例，详细记录在 `humble/final/verification.json`。
- 受控高斯 worker 的进程测试覆盖启停协议。SDK 非空夹具
  `FinalPoseIncludesBackendTail` 和 `IncrementalObservationsPreserveFinalization`
  验证后端尾部和增量位姿版本，定向两项均通过。

## Noetic 配对回放

用独立的基线与候选运行目录，解析实际加载的二进制和库。两侧的 19 个项目共享库 SHA256 相同，
各自加载对应运行目录内的文件。按照相同 Release、标定、参数、CPU 0 亲和性、
`OMP_THREAD_LIMIT=1` 和 1 倍速顺序执行。先分别回放 Retail 10 秒，两侧局部轨迹的
98 行和原始关键帧哈希完全一致，归档均封口，接入诊断的丢失与拒绝为 0。

| 整包数据 | LiDAR / IMU / 图像 | 局部轨迹相同行数 | 原始关键帧文件相同数 | 封口子地图 | 回环派发 / 接纳 / 位姿版本 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Retail Street | 1355 / 27447 / 1355 | 1352 | 517 | 13 | 13 / 2 / 2 |
| CBD Building 01 | 1187 / 23988 / 1187 | 1184 | 292 | 10 | 10 / 1 / 1 |

两份 bag 都覆盖到 EOF。两侧局部轨迹逐值相同，末条估计时刻分别为
`946685572.899796` 和 `1661398750.014263`。归档检查一致，后端与子地图均正常封口。
接入诊断的传输丢失、转换拒绝、系统拒绝和队列溢出均为 0。`/cloud_registered` 及
`/rgb_img` 的语义输出摘要也一致。

Retail 交换运行顺序后，轨迹、原始关键帧、封口子地图和语义输出再次一致。
下表为候选减基线的 P95 / P99，单位为毫秒。

| 计时阶段 | Retail 首轮 | Retail 反序 | CBD |
| --- | ---: | ---: | ---: |
| LiDAR 队列驻留 | 0.00 / +2.37 | +0.04 / −1.34 | −0.46 / −3.04 |
| IMU 队列驻留 | −0.87 / −0.21 | +1.59 / +1.60 | −1.10 / −2.56 |
| 图像队列驻留 | −2.15 / −0.38 | +0.60 / +1.13 | −2.94 / −1.85 |
| 前端计算 | +0.25 / +2.33 | +0.21 / −0.51 | −0.35 / +0.04 |
| 归档发布至确认 | −2.96 / −4.81 | −3.68 / +3.15 | −6.24 / −3.41 |

Retail 的 LiDAR 和前端 P99 在反序时变为下降。前端 P95 两轮小幅增加约 0.2 ms。
CBD 的三路队列驻留和归档确认 P95/P99 均下降，前端 P99 相差约 0.04 ms。

## 真实 GPU 收尾

Noetic 候选使用现有 RTX 4060 Laptop、Torch 2.3.0+cu121 和 gsplat 1.5.3，
以 1 倍速回放 `Retail_Street.bag` 前 20 秒，启用在线回环和持久化 3DGS。
197 条局部轨迹、17 个关键帧和 1 个高斯资产写出。节点与 worker 均正常退出。
最终高斯报告为 `succeeded`，当前和可保存子地图均为 1，worker 已停止且快照持久化。
高斯报告、`map.json` 和环路检查报告的最终位姿版本均为 0。
这段序列提交了 1 次回环查询，接纳数为 0。位姿版本推进由上一节的 SDK 定向夹具验证。

本机证据在工作区的 `validation/livo-node-20261202/` 下。SDK 和双 ROS 报告位于
`sdk/`、`noetic/candidate-tests/` 和 `humble/final/`。配对命令、校验和及
各阶段原始分位数位于 `noetic/replay/`。GPU 命令及核对结果见
`gpu-commands.json`、`gpu-version-check.json`，回放日志及产物在 `gpu-retail/`。
