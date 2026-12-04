# LIO 分段计时实施计划

## 设计

沿用 `diagnostics.stage_timing`。`Frontend` 用 `TicToc` 采集一次 LiDAR 更新的局部计时，`LivoSystem` 在前端总耗时和整步总耗时采样后写入 glog。日志沿用 `livo_atlas timing stage=NAME seconds=VALUE`，两端回放工具自动汇总到 `summary.json` 的 `stage_timing_seconds`。

| 阶段 | 测量范围 |
| --- | --- |
| `lio_imu_deskew` | IMU 传播和点云去畸变。LO 模式记录其去畸变路径。 |
| `lio_cloud_preparation` | 降采样、匹配前的坐标变换和最后的世界系输出点云生成。 |
| `lio_state_estimation` | 点面匹配、迭代状态估计及本段结果交接。 |
| `lio_map_update` | 匹配后的地图输入及协方差准备、体素地图更新和滑窗裁剪。 |
| `lio_map_build` | 首次构建局部体素地图。 |

首次建图所在更新的四段归入 `lio_first_*`。常规 LiDAR 更新使用 `lio_*`。分段数据来自实际产生估计的 LiDAR 更新。分段计时器随开关启用，`Frontend::Process` 的现有签名和回调耗时字段继续可用。

## 实施

- [x] 扩展 `tests/core/livo_system_test.cc` 的实际 LiDAR 输入测试，检查开关、首次建图和后续更新。
- [x] 在 `frontend/diagnostics.h` 加入 `LioTiming`，在 `Frontend` 的单次更新入口采集四段和首次建图。`LivoSystem` 负责按事件打印已有格式的日志。
- [x] 构建并运行 Noetic 和 Humble 相关测试。用两份 Noetic bag 对照 `de77868` 的基线，按同一参数核对输入、事件时间、轨迹、关键帧和回环。汇总四段 P50、P95、P99，并核对每个采样点所属的更新。

## 回放

依照[双 ROS 构建说明](../../ros-builds.md)准备独立源码和构建快照。Noetic 回放完整 Retail 和 CBD 前 119 秒，使用相同的 CPU 亲和性和 OpenMP 预算。

```bash
OMP_THREAD_LIMIT=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  python3 tools/run_baseline.py --workspace "$snapshot_ws" --bag "$bag" \
  --output "$run_dir" --duration "$duration" --rate 0.8 \
  --stage-timing --loop-closure --keyframe-trajectory

"$loop_checker" "$run_dir/keyframes" "$inspection_dir"
```

## 验证结果

Noetic 通过 7 组 CTest，Humble 通过 6 组。Noetic 实际回放完整 Retail 和 CBD 前 119 秒，速率为 0.8 倍，OpenMP 限制为单线程，开启位姿图和回环。基线和当前版本接收了相同的全部输入，LIO/VIO 更新顺序和传感器时间一致。轨迹、估计日志、关键帧和最终优化位姿文件逐字节一致。Retail 与 CBD 分别接纳 2 次和 1 次回环，独立归档检查均返回 `consistent`。

以下单位为毫秒。常规 LIO 的每段都有独立样本，Retail 共 1,351 帧，CBD 共 1,183 帧。每帧的分段耗时之和均落在该帧的 `frontend_process` 内。

| 阶段 | Retail P50 / P95 / P99 | CBD P50 / P95 / P99 |
| --- | ---: | ---: |
| IMU 传播与去畸变 | 0.91 / 1.14 / 1.25 | 0.94 / 1.04 / 1.15 |
| 点云准备 | 1.31 / 1.65 / 1.75 | 1.38 / 1.54 / 1.78 |
| 点面匹配与状态估计 | 16.20 / 20.89 / 23.15 | 20.27 / 27.62 / 31.38 |
| 体素地图更新 | 1.48 / 2.36 / 3.15 | 2.08 / 3.00 / 3.55 |

首次建图单独采样，Retail 的 `BuildVoxelMap()` 为 7.62 ms，CBD 为 5.24 ms。状态估计占两份数据常规 LIO 总计算时间的 81.0% 和 81.9%，在最慢约 1% 的 LIO 更新中分别占 81.7% 和 84.6%。后续优先细分 `EstimateState()` 内的点面残差构建与求解耗时。

Humble 用 Fast DDS 共享内存配置回放 Retail 前 15 秒，速率为 0.5 倍。三轮收齐输入，各完成 147 次 LIO 和 147 次 VIO。两次打开计时的回放各记录一帧首次建图和 146 帧常规 LIO。首次打开计时的轨迹相对上一版最大位置差为 1.44 mm，6 个派生产品的摘要有差异。再次打开计时和关闭计时的输出均与上一版轨迹、估计日志和 301 个产品文件逐字节一致。

构建日志、逐帧验证脚本和回放摘要位于工作区 `validation/lio-stage-timing/`。核对后保留归档元数据和逐帧文件摘要。
