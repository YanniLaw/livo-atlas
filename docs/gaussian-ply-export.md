# 高斯地图 PLY 导出

`tools/3dgs_probe/export_gaussian_map.py` 将已封口的高斯地图导出为一个可自由浏览的 SH0 PLY。
它读取最终 `map.json` 及对应关键帧目录，按子地图 ID 顺序将当前训练资产放入同一个父坐标系。
已有优化位姿的快照使用 `map`，零版本使用 `odom`。输出以米为单位。

## 导出

在包根目录运行。`LIVO_PYTHON` 指向装有 NumPy 和 PyYAML 的 Python 3.10 环境，导出可在
纯 CPU 环境执行。本机使用 `validation/P6-03b-20261116/env/bin/python`。

```bash
"$LIVO_PYTHON" tools/3dgs_probe/export_gaussian_map.py \
  --map-directory /path/to/run/gaussian \
  --keyframes /path/to/run/slam/keyframes \
  --output /path/to/new-gaussian-export
```

输入目录须来自同一个已完成 Finalize 的快照，相关文件在整个调用期间保持不变。
校验覆盖最终位姿、子地图成员、当前资产及其摘要。输出父目录须已存在，导出目录由命令创建，
并与两个输入目录分开。每次写入一个子地图的顶点，沿用封口地图的 32 个资产、单块 10,000 个
高斯上限。

| 文件 | 内容 |
| --- | --- |
| `point_cloud.ply` | 二进制小端 PLY，每个高斯记录含 17 个 float32 字段。 |
| `report.json` | 最后发布的完成报告。包含坐标系、位姿版本、总数、来源摘要、未产出内容的子地图 ID，以及各资产的起始顶点、数量和清单摘要。 |

`xyz` 和 `rot_0..3` 由最终子地图位姿变换到父坐标系，四元数顺序为 `wxyz`。
`scale_0..2` 保留对数尺度，`opacity` 保留 logit，法线 `nx/ny/nz` 置零。
颜色先对训练参数取 sigmoid 得到 RGB，再以 `f_dc = (rgb - 0.5) / 0.28209479177387814`
转换为球谐 DC 系数。[原版 3DGS 属性布局](https://github.com/graphdeco-inria/gaussian-splatting/blob/main/scene/gaussian_model.py#L206-L234) ·
[球谐系数约定](https://github.com/graphdeco-inria/gaussian-splatting/blob/main/utils/sh_utils.py#L105-L109)

PLY 是面向查看器的静态快照。跨块重叠的高斯保留原样。续建需要保留原始资产与观测。

## 实测

复用两次 Noetic 回放的最终资产。重复导出时，两份 PLY 和各自的报告均逐字节一致。
CPU 独立读回全部顶点，核对 23 个资产的顶点范围和清单摘要。对数尺度与不透明度 logit
逐位一致，SH0 解码 RGB 的通道最大绝对差为 `4.65e-8`。

| 快照 | 最终位姿版本 | 子地图与高斯数 | PLY 大小 |
| --- | ---: | ---: | ---: |
| Retail Street | 2 | 13 块 · 105,000 | 6.81 MiB |
| CBD Building 01 | 1 | 10 块 · 75,000 | 4.86 MiB |

同相机 CUDA 对照用归档留出相机及当时选中的两个子地图，直接渲染 PLY 中已转换到 `map`
的参数。重新渲染的来源资产与既有评分归档逐位一致。RGB 与 alpha 误差在全图计算，
深度误差在两个渲染都达到 `alpha ≥ 0.05` 的有效像素上计算，深度为相机 z 的期望值。

| 快照 | 留出帧 / 子地图 | RGB MAE | Alpha MAE | 深度 MAE / P99 | 覆盖变化 |
| --- | --- | ---: | ---: | ---: | ---: |
| Retail Street | 65 / 3、4 | `2.09e-6` | `3.18e-6` | 7.15 µm / 87.7 µm | 0 像素 |
| CBD Building 01 | 73 / 0、7 | `1.35e-6` | `2.39e-6` | 3.79 µm / 49.6 µm | 0 像素 |

Retail 的 308,245 个共同覆盖像素中有 2 个深度差超过 1 cm，最大 2.85 cm。
CBD 的 305,662 个共同覆盖像素的最大深度差为 6.74 mm。

浏览器验收用 SuperSplat Viewer 1.44.0 直接加载两份完整 PLY，查看器报告的高斯数与导出一致。
初始视角取归档相机的位置和光轴，查看器按 Y-up 显示并调平滚转。实际拖动鼠标绕转后，
两份地图的相机位置及画面均发生变化。全景可辨认 Retail 的连续店面和 CBD 的楼体结构，
两份地图的低覆盖区域可见空洞。
[SuperSplat Viewer 文档](https://developer.playcanvas.com/user-manual/supersplat/developers/embedding/)

本机验证目录为工作区的 `validation/gaussian-ply-export-20261128/`。来源是
`validation/noetic-additions-20261127/flat-1` 和 `validation/cbd-noetic-additions-20261127/flat`。
`retail/`、`cbd/` 下是可直接打开的导出文件，`roundtrip/` 下是完整数值、验证脚本、渲染图
和 float32 对照数组，`viewer/` 下是浏览器实测截图及复现说明。进入 `viewer/` 执行
`node verify.mjs --serve`，即可用浏览器打开命令给出的本机地址，自由旋转和缩放。
在验证目录执行 `sha256sum -c study-files.sha256` 可核对保留文件的摘要。

使用工程内置渲染器查询任意针孔相机时，见[封口地图自由相机](gaussian-free-camera.md)。
