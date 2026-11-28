# 高斯观测深度损失消融

将观测深度 L1 的权重由 0.05 设为 0.0 后，Retail 和 CBD 的联合共同深度 RMSE 分别平均增加
139.0 mm 和 97.9 mm。两场景的图像覆盖、PSNR 和 SSIM 均小幅上升。四个配对的变化方向一致，
这组结果支持把 0.05 作为当前几何优先的深度损失比较基准。

## 冻结配置

沿用 [均值与尺度冻结试验](gaussian-optimization-ablation.md) 的四份 0.05 归档，逐文件从
`11e2627` 导出原训练代码。候选 YAML 只有 `gaussian.worker.depth_loss_weight` 的有效值由
0.05 变为 0.0。两侧都使用原始图像和 LiDAR 观测、同一采样规则及冻结的 SLAM 位姿。
训练用 coverage / replace 25%、同组 Adam 参数及每观测 20 步。用 0.0 将有效像素上的深度
L1 梯度乘零。权重会影响 alpha，因此结果也包含后续种子选择的反馈。

核验了历史代码摘要、四份基准归档、有效配置、实际 CUDA 软件、原生准备器、选块器及逐帧输入。
CUDA 环境为 RTX 4060 Laptop、PyTorch 2.3.0+cu121、gsplat 1.5.3 和 NumPy 1.26.4。
场景各使用 seed 0、1。新增四次候选，共 470 次训练调用、9,400 步，覆盖两袋冻结前缀的全部
训练观测。归档输入直接提供相机、子地图位姿及本帧观测。训练和回看 ID 按留出划分复验。

## 留出结果

联合评分使用 Retail 的 19 个、CBD 的 10 个视角。每个场景先固定两权重、两种子四次都覆盖的
LiDAR 标签，alpha 阈值为 0.05。Retail 的共同覆盖为 237,255 / 254,967，CBD 为 95,955 /
136,346。每次使用原始有效图像掩码统计覆盖、PSNR 和 SSIM，画质分母包含空洞像素。

| 场景与权重 | 共同深度 L1 (m) | 共同深度 RMSE (m) | 图像覆盖率 | PSNR (dB) | SSIM |
| --- | ---: | ---: | ---: | ---: | ---: |
| Retail 0.05 | 0.23587 | 0.92798 | 92.4956% | 12.0214 | 0.29063 |
| Retail 0.0 | 0.30139 | 1.06695 | 92.7933% | 12.0704 | 0.29196 |
| CBD 0.05 | 0.21815 | 0.93919 | 71.5047% | 8.9916 | 0.15986 |
| CBD 0.0 | 0.27125 | 1.03708 | 72.6677% | 9.0198 | 0.16330 |

表为种子 0、1 的描述性均值。各次先按共同像素汇总深度误差后计算 L1 和 RMSE，RGB MSE
汇总后转 PSNR，SSIM 按有效 11×11 窗口数汇总。

| 场景与种子 | L1 差 (mm) | RMSE 差 (mm) | 覆盖差 (百分点) | PSNR 差 (dB) | SSIM 差 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Retail 0 | +64.71 | +135.99 | +0.298 | +0.05169 | +0.00171 |
| Retail 1 | +66.32 | +141.94 | +0.298 | +0.04624 | +0.00095 |
| CBD 0 | +51.96 | +101.21 | +1.173 | +0.03109 | +0.00320 |
| CBD 1 | +54.24 | +94.57 | +1.153 | +0.02514 | +0.00367 |

差值为 0.0 减 0.05。联合图像覆盖净增约 18,300 像素（Retail）和 37,000 至 38,000 像素
（CBD）。作为覆盖周转的例子，seed 0 的 Retail 新增 127,189、丢失 108,854 个图像像素，
CBD 新增 175,537、丢失 137,523 个。单块视角方向一致，关闭深度损失后的共同 RMSE 平均
增加 136.7 mm 和 130.9 mm。

0.05 权重提高了该训练设置下对固定 LiDAR 深度的拟合。该组实验记录了与之相伴的小幅覆盖及
RGB 代价，后续调整权重应同时检查这些指标。结果的适用范围为上述冻结前缀和训练配置。
随后加入 [0.025 中间权重](gaussian-depth-midpoint.md) 并将三档重算到同一分母。

## 复验与产物

本机阶段为 `validation/gaussian-depth-loss-20261128/`，新增约 1.20 GiB。`protocol.json`
保存基准及源指纹，`execution.jsonl` 记录四次训练，`audit.json` 绑定每份通过复核的报告，
并保存逐留出视角、种子、覆盖周转和共同掩码摘要。重复 CPU 审计从八份归档复算浮点评分。
另以原始 NPZ 的数组运算核对联合共同像素、绝对误差、平方误差和覆盖迁移。图像由
`plot_depth_loss.py` 从 `audit.json` 生成。

使用 [旧基准归档](gaussian-optimization-ablation.md) 的原登记路径和软件环境可复查已有结果。
跨机复验需带上本阶段脚本、原工具、四份基准及对应源收据。原生工具或环境摘要变化时，可在
目标环境成对重建两权重的归档，作为该平台的配对结果。

```bash
cd /path/to/livo-atlas_ws
phase=validation/gaussian-depth-loss-20261128
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OMP_THREAD_LIMIT=1
CUDA_VISIBLE_DEVICES='' python "$phase/audit_depth_loss.py" --verify
cd "$phase"
sha256sum -c study-files.sha256
```

生成新候选时，将 `11e2627` 中的 `tools/3dgs_probe` 导出到本阶段的 `source/`，用阶段指定的历史
环境运行 `run_depth_loss.py`。脚本会核对并复用本阶段已有的完整候选。新生成的评分使用同一
`audit_depth_loss.py` 并省略 `--verify`。

[设计](superpowers/specs/2026-11-28-gaussian-depth-loss-design.md) ·
[实施计划](superpowers/plans/2026-11-28-gaussian-depth-loss.md)
