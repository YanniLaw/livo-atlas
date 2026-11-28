# 高斯深度损失中间权重对照

0.025 在 CBD 保留了大部分深度收益，联合共同深度 RMSE 平均比 0.05 高 2.2 mm。在 Retail，
对应差值为 45.6 mm。两个场景的图像覆盖和 PSNR 均改善。四个配对中三组达到预先定义的
折中口径，Retail seed 1 的联合 SSIM 下降 0.000053。0.05 继续作为几何优先的比较基准。

## 冻结条件与评分

复用 [端点消融](gaussian-depth-loss-ablation.md) 的八份 0.05 和 0.0 归档，使用同一套
`11e2627` 历史训练入口、CUDA 环境、原生准备和选块工具。候选 YAML 只将深度损失权重设为
0.025。两袋各用 seed 0、1，训练采用同一数据、固定相机与位姿、coverage / replace 25%
初始化规则和每观测 20 步。实际核验训练和回看帧、相机、选块及有效配置。新增四次训练，
470 次调用、9,400 步。alpha 改变对后续种子的反馈包含在对照结果中。

联合视角为 Retail 19 个、CBD 10 个。先逐视角复现两档端点、两个种子的共同掩码摘要，再加入
两份 0.025 的 alpha 覆盖。三权重的深度 L1/RMSE 都使用这个六份交集，alpha
阈值为 0.05。Retail 由 237,255 缩至 235,294 / 254,967 个标签，CBD 由 95,955 缩至
93,646 / 136,346。PSNR、SSIM 和覆盖使用原始有效图像掩码。

## 联合留出结果

| 场景与权重 | 共同深度 L1 (m) | 共同深度 RMSE (m) | 图像覆盖率 | PSNR (dB) | SSIM |
| --- | ---: | ---: | ---: | ---: | ---: |
| Retail 0.05 | 0.23533 | 0.92363 | 92.4956% | 12.0214 | 0.290627 |
| Retail 0.025 | 0.25445 | 0.96919 | 92.6398% | 12.0541 | 0.291207 |
| Retail 0.0 | 0.30052 | 1.06159 | 92.7933% | 12.0704 | 0.291959 |
| CBD 0.05 | 0.21511 | 0.92306 | 71.5047% | 8.9916 | 0.159862 |
| CBD 0.025 | 0.22030 | 0.92521 | 71.8882% | 9.0029 | 0.161472 |
| CBD 0.0 | 0.26736 | 1.01931 | 72.6677% | 9.0198 | 0.163296 |

表为两种子的描述性均值。每次按共有 LiDAR 像素汇总深度误差。PSNR 由合计 RGB MSE 转换，
SSIM 按有效窗口合计。0.025 相对 0.05 的覆盖平均增加 0.144 和 0.384 个百分点。

| 场景与种子 | L1 差 (mm) | RMSE 差 (mm) | 保留 L1 收益 | 保留 RMSE 收益 | 追回覆盖增量 | SSIM 差 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Retail 0 | +18.19 | +41.97 | 71.8% | 68.9% | 49.6% | +0.001213 |
| Retail 1 | +20.05 | +49.14 | 69.6% | 65.1% | 47.3% | −0.000053 |
| CBD 0 | +4.85 | +8.73 | 90.4% | 91.1% | 33.7% | +0.001538 |
| CBD 1 | +5.51 | −4.41 | 89.7% | 104.7% | 32.2% | +0.001683 |

差值为 0.025 减 0.05。深度收益比例为 `(误差_0.0 − 误差_0.025) / (误差_0.0 − 误差_0.05)`。
超过 100% 表示该种子的中间权重误差低于 0.05。覆盖和 RGB 收益为中间档相对 0.05 的增量
除以 0.0 相对 0.05 的增量。`midpoint-tradeoff.png` 记录五项逐种子比例。

相对 0.05，Retail seed 0/1 的图像覆盖新增 116,800 / 116,973 个，丢失 107,710 / 108,309 个。
CBD 分别新增 148,451 / 148,557 个，丢失 135,637 / 136,517 个。各视角周转及单块结果在
`audit.json`。折中口径要求每对的 L1 和 RMSE 都保留超过一半的端点收益，覆盖、PSNR、SSIM
均改善。深度和覆盖均达到该口径，Retail seed 1 的 SSIM 使跨场景全指标条件未满足。

## 复验与产物

本机归档位于 `validation/gaussian-depth-midpoint-20261128/`，约 1.20 GiB。`protocol.json`
绑定旧归档、训练源码、配置与原生工具，`execution.jsonl` 记录候选运行。`audit.json` 保存
逐视角的六份共同掩码摘要、周转、分数及逐种子折中比例。两次 CPU 审计从全部浮点样本复算，
另从原始 NPZ 复算联合深度误差和掩码计数。`study-files.sha256` 校验脚本、收据和结果。

跨机复查需带上 [端点归档](gaussian-depth-loss-ablation.md) 及其已核验的历史训练入口。
从相同登记路径复验已有归档。更换路径或原生工具时，可在目标环境成对重建端点和中间组。

```bash
cd /path/to/livo-atlas_ws
phase=validation/gaussian-depth-midpoint-20261128
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OMP_THREAD_LIMIT=1
CUDA_VISIBLE_DEVICES='' python "$phase/audit_midpoint.py" --verify
cd "$phase"
sha256sum -c study-files.sha256
```

用原 CUDA Python 环境运行 `run_midpoint.py` 生成候选或复验已存在的完整候选。新增归档后用
`audit_midpoint.py` 生成评分，用安装 Matplotlib 的 Python 运行 `plot_midpoint.py` 可作图。

[设计](superpowers/specs/2026-11-28-gaussian-depth-midpoint-design.md) ·
[实施计划](superpowers/plans/2026-11-28-gaussian-depth-midpoint.md)
