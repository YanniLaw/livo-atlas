# 高斯深度损失中间权重实施计划

[设计](../specs/2026-11-28-gaussian-depth-midpoint-design.md)

## 候选训练

- [x] 在 `validation/gaussian-depth-midpoint-20261128/` 复用原训代码、CUDA 与原生工具的验收
  入口，核对八份端点、冻结 0.025 YAML 和 `protocol.json`。
- [x] 编写并运行 `run_midpoint.py`，完成两袋各两次候选，验证训练帧和实际步数，保存原始运行
  归档和日志。

## 评分和复验

- [x] 用 `audit_midpoint.py` 从十二份归档重算图像评分、覆盖周转和场景六次共同深度误差。
  保存逐种子折中比例及 `audit.json`。
- [x] 运行 `--verify` 重算并核对 SHA-256，归档量化结果及复现入口，更新路线图并本地提交。

[结果与复验说明](../../gaussian-depth-midpoint.md)
