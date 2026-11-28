# 封口高斯地图 PLY 导出

提供 CPU 命令 `tools/3dgs_probe/export_gaussian_map.py`，接收封口地图及其关键帧目录，写到
一个新目录。与固定相机渲染共享封口、版本、子地图成员和文件身份校验。导出使用最终
`map.json` 的子地图绑定，按子地图 ID 顺序写出当前训练资产。报告给出父坐标系、位姿版本、
每块的顶点范围、资产摘要和 PLY 摘要。

输出 `point_cloud.ply` 为二进制小端 SH0。中心和高斯四元数使用最终父坐标系，三个对数尺度和
不透明度 logit 写入各自字段。恒定 RGB 由颜色 logit 激活后转换为球谐 DC 系数。PLY 使用
[原版 3DGS 的属性布局](https://github.com/graphdeco-inria/gaussian-splatting/blob/main/scene/gaussian_model.py#L206-L234)。
落盘前复查源文件，完成报告最后发布。已存在的输出路径及源路径内的输出均拒绝。

验收使用 Retail 13 块 105,000 个高斯和 CBD 10 块 75,000 个高斯的最终归档。独立读回顶点和
清单，比较相同相机、相同子地图选择的 RGB、alpha 和深度。实际查看器打开完整 PLY 并改变
视角，检查地图朝向、尺度及跨块接合。
