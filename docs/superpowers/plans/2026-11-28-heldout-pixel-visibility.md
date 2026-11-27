# 留出视角像素级遮挡复验实施计划

[设计](../specs/2026-11-28-heldout-pixel-visibility-design.md)

## 冻结与复算

- [x] 在 `validation/heldout-pixel-visibility-20261128/evaluate_visibility.py` 校验两袋的封口模型、
  评分样本、相机、帧角色和点云时间。用 `protocol.json` 冻结 23 个主视角、1 个序列末尾旁证、
  两组帧及输入摘要。
- [x] 复用 `depth_support` 的最近点投影和 4 px 票数。在相同标签顺序下生成两个不重叠帧组的
  同像素票数，归档到 `votes.npz`。原 4 px 组计数与上一轮评分逐视角对账。

## 比较与记录

- [x] 在每个视角和场景汇总前景标记、可复核数、冲突、命中和可信标签保留。共同覆盖深度指标
  使用固定掩码，序列末尾旁证单独记录。输出 `report.json`。
- [x] 运行 `--verify` 重算所有投影、票数和结果。核对分母与文件 SHA-256，记录两袋的实际结果、
  训练判断与跨机复现方式，提交报告与路线图。

[结果和复验说明](../../heldout-pixel-visibility.md)
