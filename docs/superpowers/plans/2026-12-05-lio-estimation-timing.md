# LIO 状态估计分段计时实施计划

## 设计

沿用 `diagnostics.stage_timing`。`VoxelMapManager::EstimateState()` 通过可选的 `LioEstimationTiming` 记录同一帧的估计耗时和实际迭代次数。`Frontend` 把它交给已有的 `LioTiming`，`LivoSystem` 在采完前端与整步总耗时后用 glog 汇总。普通估计入口仍可直接调用，开关关闭时分段计时器保持禁用。

| 阶段 | 测量范围 |
| --- | --- |
| `lio_estimation_setup` | 每帧一次，准备机体系点协方差、反对称矩阵和工作区。 |
| `lio_residual_preparation` | 各次迭代累计，将点变换到世界系并准备匹配用协方差。 |
| `lio_residual_search` | 各次迭代累计，查找体素内及相邻体素的点面对应，筛选并汇集残差。 |
| `lio_jacobian` | 各次迭代累计，构建雅可比、观测权重和残差向量。 |
| `lio_ekf_update` | 各次迭代累计，求解状态增量、判断收敛，并在终止轮更新协方差。 |

五段均属于既有 `lio_state_estimation`。回放工具通过原有 `stage_timing_seconds` 汇总时间，迭代次数用 `livo_atlas lio_estimation iterations=N` 单独记录。首次建图所在帧的样本用 `lio_first_*`。计时读取位于迭代的各段边界，日志按帧输出。

## 实施

- [x] 扩展 `tests/core/livo_system_test.cc` 的诊断开关测试，覆盖首次建图、常规更新及最终迭代计数。
- [x] 在 `frontend/diagnostics.h` 定义 `LioEstimationTiming`，在 `mapping/voxel_map` 增加计时入口，在 `Frontend` 与 `LivoSystem` 接通计时数据和 glog。
- [x] 构建并测试 Noetic 和 Humble。以 `f5ec2f4` 为 Noetic 基线，对照完整 Retail 和 CBD 前 119 秒，逐帧核对各段样本、迭代数和总耗时，再检查轨迹、关键帧、回环及最终位姿。输出各段分位数、累计占比及最慢帧的耗时组成。

## 复现

沿用上一轮的 LIO 回放命令和平台参数。两版 Noetic 都用 0.8 倍速和相同的 CPU 亲和性 `0,2,4,6`，OpenMP 限制为单线程，开启位姿图、回环和关键帧轨迹。Retail 请求回放 136 秒以覆盖整包，CBD 回放前 119 秒。`summary.json` 提供各段 P50、P95、P99，结合 `mapping.log` 可查看同帧的阶段耗时和迭代数。[回放命令](2026-12-05-lio-stage-timing.md#回放)

## 验证结果

Noetic 通过 7 组 CTest。两份数据的基线和当前版本各自收齐相同的输入，LIO/VIO 更新顺序和时间一致。轨迹、状态记录和最终优化位姿逐字节一致，关键帧文件的 SHA-256 全部匹配。Retail 接纳 2 次回环，CBD 接纳 1 次，独立归档检查均返回 `consistent`。

下表单位为毫秒。Retail 有 1,351 帧常规 LIO，CBD 有 1,183 帧，首次建图各单独采样一帧。逐帧检查确认五段耗时之和均落在该帧的 `lio_state_estimation` 内。

| 阶段 | Retail P50 / P95 / P99 | CBD P50 / P95 / P99 |
| --- | ---: | ---: |
| 每帧准备 | 0.76 / 1.67 / 1.91 | 0.96 / 1.72 / 2.28 |
| 残差准备 | 1.70 / 2.50 / 2.78 | 2.09 / 2.97 / 3.41 |
| 点面残差搜索 | 8.84 / 12.10 / 14.75 | 10.95 / 15.57 / 18.76 |
| 雅可比与观测权重 | 2.81 / 3.63 / 3.91 | 3.17 / 4.31 / 4.77 |
| EKF 求解与更新 | 0.52 / 0.67 / 0.73 | 0.58 / 0.78 / 0.89 |

按 Retail、CBD 的顺序，`BuildResidualListOMP()` 分别占常规状态估计累计耗时的 58.8% 和 59.8%，在各自最慢约 1% 的估计帧中占 63.7% 和 68.2%。EKF 求解与更新占常规累计耗时的 3.5% 和 3.2%。Retail 的 1,267 帧和 CBD 的 601 帧执行了 5 轮迭代，两份数据各自最慢的 14 帧和 12 帧也都执行了 5 轮。

Humble 通过 6 组 CTest。用 Fast DDS 共享内存、0.5 倍速回放 Retail 前 15 秒，两版接收的序列化输入一致，各完成 147 次 LIO 和 147 次 VIO。新计时记录一帧首次建图和 146 帧常规 LIO。轨迹逐字节一致，301 个导出文件的 SHA-256 全部匹配。

回放日志、逐帧检查脚本、分位数和输出对照位于工作区 `validation/lio-estimation-timing/`。核对后保留归档元数据和关键帧文件摘要。
