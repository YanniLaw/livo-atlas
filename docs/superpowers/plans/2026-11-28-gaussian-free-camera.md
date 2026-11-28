# 封口高斯地图自由相机实现计划

沿用工作分支和现有 SDK 构建目录。通过 C++ 空间投影和 Python gsplat 入口，以现有封口快照
验证自由相机。[设计](../specs/2026-11-28-gaussian-free-camera-design.md)

- [ ] 为原生选块添加全部候选、确定排序、重复 ID、空视锥的回归。实现 `RankVisibleGaussianSubmaps`，
  在原有选择器中添加 schema 2 并保留 schema 1。构建选择器和 `gaussian_projection_test`。
- [ ] 为 Python 增加相机格式及版本、空视野、选中块绑定和发布行为的回归。
  实现 `render_gaussian_view.py`，共享封口、范围提取、来源验证和已有最小渲染入口。
- [ ] 在 Retail 和 CBD 的实际归档上验证固定相机及跨块相机轨迹。对照同块 PLY 渲染、
  既有归档相机与全量 PLY 覆盖，记录外包投影和实际覆盖的差异以及延迟、显存和文件摘要。
- [ ] 执行原生和 Python 回归，更新使用说明、路线图及本计划，并在当前分支本地提交。
