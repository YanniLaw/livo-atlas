# 自由相机地图补同步实施计划

[设计](../specs/2026-11-28-gaussian-camera-map-sync-design.md)

- [x] 用 `online_gaussian_render_test` 和受控 worker 复现同一位姿版本的地图确认过期，记录旧调度提前进入训练的断言。
- [x] 在 `free_camera_scheduler.cc` 实现受预算限制的补同步，记录调度序列。验证相机优先、连续推进时训练让行及合并请求沿用预算。
- [x] 构建 Noetic 和 Humble，完成 Retail 同查看器配对，复核调度时序、出图、训练、轨迹和封口。
- [x] 记录实测与复跑口径，清理本轮可重建载荷并本地提交。
