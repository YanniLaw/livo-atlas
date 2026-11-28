# 封口高斯地图自由相机渲染

`render_gaussian_view.py` 用独立相机查询封口高斯地图。相机可以位于任意位置，输入与档案
中的训练或留出关键帧无关。工具投影当前资产的保守范围，按图像包围面积降序、相机到范围的
距离升序、子地图 ID 升序排名，每帧取至多两块并进行联合光栅化。

## 使用

在包根目录运行。使用现有 Linux SDK 的 `livo_atlas_select_gaussian_neighbor` 目标和
gsplat GPU 环境。[SDK 构建](core-build.md) · [GPU 环境](p6-03b-gpu-probe.md)

```bash
"$LIVO_PYTHON" tools/3dgs_probe/render_gaussian_view.py \
  --map-directory /path/to/run/gaussian \
  --keyframes /path/to/run/slam/keyframes \
  --camera /path/to/camera.json \
  --selector-executable /path/to/sdk/bin/livo_atlas_select_gaussian_neighbor \
  --output /path/to/new-view
```

`camera.json` 使用如下格式，内参和变换矩阵按行展开。下例相机位于父坐标原点。

```json
{
  "schema": 1,
  "width": 640,
  "height": 512,
  "K": [647, 0, 319.5, 0, 647, 255.5, 0, 0, 1],
  "camera_from_parent": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
  "parent_frame": "map",
  "pose_version": "2"
}
```

`camera_from_parent` 将父坐标系的点变换到相机光学坐标，正 z 朝前，平移单位为米。
使用以整数为像素中心的针孔内参，向 gsplat 交付时转换一次。`parent_frame` 和字符串
`pose_version` 须与最终 `map.json` 一致。输入是只读快照，输出目录由工具创建。
相机旋转应由刚体位姿生成并保留数值精度，复合旋转超出刚体校验容差时会报错。

每次最多选择两块、20,000 个高斯，图像最多 1,000,000 像素。`report.json` 记录地图和
相机身份、候选排名、选中资产、实际覆盖、耗时与峰值显存。`render.png` 为 RGB 预览，
`render.npz` 包含 float32 `rgb`、`alpha`、`depth_m` 和 uint8 `valid_mask`。
深度是相机 z 的期望值，覆盖取 `alpha ≥ 0.05`。视锥没有候选时仅输出报告，状态为
`no_candidates`，此路径只用 CPU。

保守投影面积用于选块，实际遮挡和覆盖以同相机联合渲染为准。需要浏览全量静态地图时可以
打开完整 PLY。[PLY 导出与外部浏览](gaussian-ply-export.md)

## 归档实测

复用 Retail Street 和 CBD Building 01 已封口的资产。两份地图各渲染 1 个固定视角、7 个
轨迹采样和 1 个背向空视角。每条轨迹含 3 个非关键帧位姿，平移在父坐标系取中点，旋转
取 SO(3) 中点。Retail 和 CBD 的轨迹分别选到 7 组和 3 组不同的子地图组合。

| 场景 | 固定留出帧及子地图 | 与归档 RGB、alpha、深度 | 同块 PLY 最大逐视角 RGB MAE | 同块 PLY 最大逐视角深度 MAE |
| --- | --- | --- | ---: | ---: |
| Retail Street | 153 · 3、11 | 逐位一致 | `4.04e-6` | 6.75 µm |
| CBD Building 01 | 33 · 0、3 | 逐位一致 | `1.07e-6` | 4.21 µm |

同块 PLY 使用相同相机对照，覆盖最多相差 3 个像素。Retail 的 49→65 中点有 2 个像素
深度差超过 1 cm，最大 15.04 cm。CBD 最大深度差为 1.06 cm。两份背向视角均报告无候选。
两包固定视角和空视角也通过了实际命令行验收。

完整 PLY 对照显示两块预算下存在覆盖缺口。Retail 的 49→65 中点在整幅图上少覆盖
24.39 个百分点。CBD 第 57 帧只覆盖 61,249 个像素，完整地图覆盖 316,381 个，相差
77.86 个百分点。同一快照和相机的旧评分选了块 5、6，覆盖 263,089 个像素，即 80.29%，
说明相同预算下有明显的选块改进空间。所有非空视角排序首位的投影范围都覆盖整个画布，
面积排序会频繁依赖距离破除平局。

本机选块耗时 10.5–12.4 ms，包含独立选择器进程启动与快照检查。预热后光栅化约
1.0–1.8 ms，首帧为 284 ms，所选资产的离线读入另耗 83–326 ms。单次渲染 PyTorch
分配峰值约 18 MiB。以上为离线计时。

验证目录为工作区的 `validation/gaussian-free-camera-20261128/`，其中
`results/report.json` 给出逐视角数据，`results/{retail,cbd}/contact.png` 并排显示两块结果与
完整 PLY。目录内保留相机输入、固定视角输出和 `validate_views.py` 复现脚本。
脚本接收 `--selector-executable` 和一个尚未创建的 `--output`。
`cbd-existing-pair-coverage.json` 记录同相机旧选块的覆盖及源文件摘要。
在验证目录执行 `sha256sum -c study-files.sha256` 可核对保留文件。

[两块覆盖对照](gaussian-pair-coverage.md)记录了相同轨迹上的互补选块结果和真实覆盖上限。
