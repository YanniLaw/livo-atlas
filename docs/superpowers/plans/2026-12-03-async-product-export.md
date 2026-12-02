# 可选产品异步导出实施计划

## 设计

`LivoExporter` 保持估计日志与 TUM 轨迹的同步写入。图像、COLMAP、PCD 和调试图像共用一套产品写入逻辑。仓库的 `backend.yaml` 通过 `output.async_products` 启用单线程异步导出。直接构造 `ExportOptions` 或读取未配置该键的历史 YAML 时使用同步模式。用相同参数切换该开关即可配对回放。

前端确定本次应写入的产品及图像采样间隔。异步提交先计算数据字节数，再复制需要的图像与点云。单线程按原顺序写入，预算包含正在写的任务和队列中的任务。缺省预算为 64 MiB，可通过 `output.max_pending_product_mib` 配置。原有的整段 PCD 累积由导出器持有，单独于任务队列预算。

超预算时停止接收新的产品任务，已有任务继续写完。写盘异常时停止写产品，并记录因失败未完成的任务。两种情况都有错误日志和终态 `product_export.yml`，可选产品的错误不向估计线程抛出。正常 `Finish()` 排空任务、完成到期的 PCD 收尾、关闭流并报告产品状态。异常析构等待当前任务结束，释放尚未执行的任务。PoseGraph 继续独立提交关键帧和回环归档。

## 实施

1. 在配置与 C++ 选项中接入运行模式、字节预算和参数校验。用现有 `diagnostics.stage_timing` 分别测量 COLMAP、相机图像、PCD 和调试图像。
2. 拆开诊断写入、产品选择与单线程产品写入。在预算检查通过后才复制数据。产品写入失败由导出器处理，并在收尾交付统计和状态。
3. 增加回归用例覆盖同步/异步文件一致、输入缓冲复用、单任务超限、队列中含正在写的任务、可选路径失败后继续写轨迹以及退出排空。使用阻塞的文件管道模拟慢写入。
4. 构建 Noetic、Humble 并运行现有导出、核心、配置及退出测试。用同一二进制切换参数配对回放，检查前端耗时、输入和回环、产品文件、队列高水位与退出表现。

## 复现

按[双 ROS 构建说明](../../ros-builds.md)准备构建环境。每种 ROS 使用同一个 `fastlivo_mapping` 二进制。Noetic 使用两个独立回放工作区，在各自源码快照的 `config/backend.yaml` 设置 `output.async_products` 为 `false` 或 `true`。Humble 在 `--config` 指定的 `avia.yaml` 副本中加相同的 `output` 项，覆盖仓库默认值。每次使用新输出目录。

```bash
python3 tools/run_baseline.py --workspace "$snapshot_ws" --bag "$ros1_bag" \
  --output "$run_dir" --duration 15 --rate 0.8 --stage-timing --save-products

python3 tools/run_ros2_baseline.py --executable "$humble_build/fastlivo_mapping" \
  --bag "$rosbag2_dir" --config "$avia_config" --output "$run_dir" \
  --duration 15 --rate 0.5 --image-queue-size 32 --stage-timing --save-products
```

比较 `summary.json` 中的输入计数和 `stage_timing_seconds`。检查 `trajectory.tum`、估计日志和 `products/` 中的文件名及 SHA-256。异步组还应检查节点输出目录内的 `product_export.yml`。

## 验证记录

配对回放使用各 bag 的前 15 秒，开启图像、PCD 和 COLMAP。Noetic 用 0.8 倍速。Humble 用 0.5 倍速及本次验证的 Fast DDS 共享内存配置，初次试跑出现的图像接收缺口消失。每组节点接收量、LIO/VIO 更新数相同，轨迹、预测、估计和 IMU 日志逐字节相同，301 个产品文件的名称和 SHA-256 全部相同。Humble 两轮还核对了回放的 DDS 序列化载荷。

| 平台与数据 | `frontend_export` P99 同步 / 异步 | `frontend_update_total` P99 同步 / 异步 | 异步队列峰值 | 写完任务 |
| --- | ---: | ---: | ---: | ---: |
| Noetic · Retail Street | 24.28 / 0.31 ms | 37.12 / 28.07 ms | 2.71 MiB | 294 / 294 |
| Noetic · CBD Building 01 | 27.79 / 0.33 ms | 38.02 / 30.17 ms | 1.38 MiB | 295 / 295 |
| Humble · Retail Street | 31.28 / 0.25 ms | 38.10 / 22.84 ms | 2.72 MiB | 294 / 294 |

Linux FIFO 用例让导出线程卡在写入，验证前端仍可提交下一帧，当前写入和排队的两个快照一起计入预算。第三个任务超限后原有两个写完，排队任务使用提交时的相机图像、调试图像和着色点云。另验证单任务超限、路径创建失败、调试图像编码失败和结束时累计点云写入失败。Noetic 节点以 1 MiB 预算回放 Retail 前 12 秒，产品状态为 `incomplete`，保留已经接收的导出任务。节点接收量与 bag 一致，写出 117 行轨迹并正常退出。

Noetic 以 0.8 倍速回放完整 `Retail_Street.bag`，开启回环和位姿图，图像按每十帧采样，PCD 按十次 LiDAR 更新分段。节点接收 27,447 条 IMU、1,355 帧点云和 1,355 帧图像，与 bag 一致。异步导出写完 2,703 个任务，生成 135 张图像、135 个 PCD 文件，并以 `complete` 收尾。位姿图归档包含 172 个关键帧，13 次回环查询中接纳 2 次。独立检查返回 `consistent`，最终位姿版本为 2，没有待提交回环。

审查后重新构建。Noetic 和 Humble 各通过 5 组 CTest，Noetic 通过另外 42 个 ROS 测试。独立导出器构建和测试通过，6 个异步导出用例连续通过 30 轮。累计点云收尾失败的回归用例确认其他产品文件仍会关闭并完成缓冲写入。

构建、回放日志、状态文件、配对产品摘要和 Humble 回放用的 `humble-local-dds.xml` 保存在工作区 `validation/async-product-export/`。逐帧图像和点云在核对后清理，保留文件摘要供比对。
