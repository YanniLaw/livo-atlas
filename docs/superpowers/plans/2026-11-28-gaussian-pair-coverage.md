# 固定两块预算的高斯覆盖实施计划

[设计](../specs/2026-11-28-gaussian-pair-coverage-design.md)

- [x] 在 `gaussian_coverage_selection.py` 实现抽样、低分辨率投影和互补选块。用合成相机及
  覆盖掩码验证越界、遮挡外视野、并列顺序和互补性。
- [x] 在 `gaussian_pair_oracle.py` 复用现有光栅化，流式测量真实对子覆盖。在
  `compare_gaussian_pair_coverage.py` 串接输入检查、基线、实验、上限、切换诊断及报告。
- [x] 复用两袋已验证的自由相机轨迹。核对基线身份、覆盖和每次预算，运行真实图像对照，
  检查摘要和重复性。保留紧凑的数值与图像。
- [x] 记录结果、偏差、在线接入判断及复现方式，执行相关回归并本地提交。
