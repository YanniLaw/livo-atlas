# 封口高斯地图 PLY 导出实施计划

[设计](../specs/2026-11-28-gaussian-ply-export-design.md)

- [x] 在 `tests/3dgs_probe/test_export_gaussian_map.py` 验证字段、最终坐标、数据摘要及导出拒绝路径。
- [x] 在 `joint_renderer.py` 提取通用封口校验和资产读取，实现 CPU `export_gaussian_map.py`。
- [x] 用现有 Retail、CBD 快照实际导出，执行同相机 PLY 读回对照和查看器验收，保留数值及截图。
- [x] 执行相关测试，记录命令、可复现的验证归档和已知边界，更新路线图并本地提交。
