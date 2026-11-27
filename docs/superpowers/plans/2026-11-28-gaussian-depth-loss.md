# 高斯深度损失权重消融实施计划

[设计](../specs/2026-11-28-gaussian-depth-loss-design.md)

## 训练准备与执行

- [x] 在工作区 `validation/gaussian-depth-loss-20261128/` 导出 `11e2627` 的 `tools/3dgs_probe`。
  使用 `run_depth_loss.py` 核对已存基准、训练工具、CUDA 软件、输入和原生查询计划。写入候选
  YAML 和 `protocol.json`，确认唯一有效差异为 `depth_loss_weight=0.0`。
- [x] 用历史训练入口按场景、种子完成四次候选。保留输出、原始日志和 `execution.jsonl`，
  核对 470 次调用、9,400 步及固定留出数据。已有完整候选可逐份核验后复用。

## 评分与复验

- [x] 使用 `audit_depth_loss.py` 验证两侧训练调度、留出隔离、样本和评分。计算图像覆盖与
  周转率、PSNR、SSIM、共同深度 L1/RMSE 及逐视角和逐种子结果，输出 `audit.json`。
- [x] 用 `--verify` 从原始样本重算报告，核对归档摘要和磁盘预算，更新路线图和跨机复现说明。

[结果和复验说明](../../gaussian-depth-loss-ablation.md)
