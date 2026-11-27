# 同层三角补投影实施计划

[设计](../specs/2026-11-28-triangle-depth-visibility-design.md)

## 投影与遮点

- [x] 在工作区 `validation/triangle-depth-visibility-20261128/` 先验证已知三角形内、三角形外、
  边过长、深度跃迁及实测像素的行为，再实现 `triangle_support.py` 的 `project_samples` 和
  `fill_targets`。对真实帧核对未补点投影与原有最近点投影逐元素一致。
- [x] 在 `evaluate_triangles.py` 冻结两袋、视角、八帧和固定遮点选择，先计算 16 个投影视图的
  遮点误差。保留被遮坐标、实测与补深度，以及原始投影深度边界标记。

## 留出复验与报告

- [x] 对 23 个主视角和一个旁证分别补两组邻帧。核对原始票数和固定标签，记录补点票数、
  复核来源、交叉计数和可信标签保留率。
- [x] 执行 `--verify` 从冻结资产重算两阶段，核对 NPZ、数据分母和 SHA-256，记录实测误差与
  可复核范围的变化后提交报告与路线图。

[实验结果与复验](../../triangle-depth-visibility.md)
