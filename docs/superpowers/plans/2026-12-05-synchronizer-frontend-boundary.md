# 同步器与前端边界实施计划

## 设计

`LivoSystem` 按现有流程接纳测量并管理有界输入队列。`SensorSynchronizer` 持有首次 LiDAR 时间锚、待交付视觉更新阶段和跨图像保留的点云。等待 VIO 时，图像仍占用原有图像队列的容量。同步成功时生成一份 `SynchronizedUpdate`，内容是本次更新种类、时间、点云、IMU 和图像。等待时维持原来的输入消耗规则。

`Frontend::Process(const SynchronizedUpdate&)` 读取单次更新。IMU 处理返回本次估计实际推进到的时间，`Frontend` 持有这个时间并通过 `estimate_time()` 提供给下一次同步。IMU 初始化期间沿用输入时间锚，LO 的时间仍来自去畸变使用的最后一点。VIO 预处理在局部图像头上进行，输入图像可供调用方复用。已安装 SDK 的 `SynchronizedMeasurements` 和现有入口继续可用，适配层和新路径共用同步与估计算法。

| 边界 | 验收行为 |
| --- | --- |
| LO | 单点有效，按原方式确定扫描时间，运行前端时按照点内时间去畸变。 |
| LIO | 至少两点，IMU 未舍入的覆盖时间到达扫描末尾后交付，末尾时刻的 IMU 计入本次更新。 |
| LIVO | 图像曝光时刻之前的点进入本次 LIO，切分点及其后的点保留到下一次 LIO。IMU 区间为上次估计时间开区间、曝光时刻闭区间。 |
| 待交付 VIO | 继续要求 LiDAR、IMU 和图像队列具备输入。后续测量不足时，停机结束于最后一个已经就绪的更新。 |
| 已交付更新 | 调用方可在后续同步和估计期间继续读取这次更新的点云和图像。 |

## 实施

- [x] 在 `frontend/synchronized_measurements.h` 定义 `SynchronizedUpdate`。修改 `sensor/synchronizer.h` 和 `src/sensor/synchronizer.cc`，加入接收估计时间的新入口，共用原有输入检查、点云切分与 IMU 选择。用同步用例核对初始化时间、反复等待、边界点、待交付 VIO 和跨帧观测所有权。
- [x] 在 `Frontend` 和 `ImuProcessor` 加入本次更新的只读入口。IMU 初始化、传播和 LO 去畸变显式交回时间。在 `LivoSystem::Update()` 接通新路径，移除系统持有的旧同步工作区。用现有前端、IMU 和系统用例验证两种入口，再检查 C++ 安装消费。
- [x] 构建 Noetic 与 Humble。用 `87fe7b0` 做 Noetic 基线，配对回放 `Retail_Street.bag` 和 `CBD_Building_01.bag`。以同机参数核对输入、LIO/VIO 顺序和更新时间、轨迹、关键帧、回环及停机末次更新。独立检查两份归档并保留轻量验证证据。

## 复现回放

按[双 ROS 构建说明](../../ros-builds.md)准备环境。Noetic 的 `$snapshot_ws` 分别指向基线和当前代码的构建与源码快照。Retail 传入 136 秒，CBD 传入 119 秒。两侧选用相同的 CPU 亲和性、OpenMP 预算和传感器配置，使用独立结果目录。

```bash
OMP_THREAD_LIMIT=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  python3 tools/run_baseline.py --workspace "$snapshot_ws" --bag "$bag" \
  --output "$run_dir" --duration "$duration" --rate 0.8 \
  --stage-timing --loop-closure --keyframe-trajectory

"$loop_checker" "$run_dir/keyframes" "$inspection_dir"
```

从 `mapping.log` 提取更新种类，逐行与 `mat_out.txt` 的相对测量时间配对。用 `trajectory.tum` 核对 LiDAR 估计的绝对传感器时间和轨迹，用关键帧文件摘要、回环查询记录和独立检查结果核对后端。

## 验证记录

- Noetic 通过 8 组 CTest 和 42 项 ROS 测试。Humble 通过 7 组 CTest。普通 CMake SDK 构建和安装完成，外部消费者从安装前缀重新编译并执行连续 LO、LIO 和 VIO。
- 定向测试验证等待 IMU 时保留本次输入和上次输出，待交付 VIO 继续经过原队列检查，以及之后的切分可以与已经交付的点云和图像共存。审查后补测启动完成后的负估计时间。前端初始化使用正确的首次 LiDAR 时间锚，推进后交付实际估计时间，视觉处理保留输入 BGR 像素。
- Humble 使用 Retail 前 15 秒和 0.5 倍速，采用已有的 Fast DDS 共享内存验证配置。实际接收 3,037 条 IMU、150 帧 LiDAR、150 帧图像，得到 147 次 LIO 和 147 次 VIO。与上一轮同参数回放相比，轨迹、估计日志和 301 个导出文件逐字节一致。

Noetic 的两组基线与候选均接收全部输入，LIO/VIO 顺序及每次更新时间一致。轨迹、预测、估计和 IMU 日志逐字节一致，关键帧文件摘要全部相同。两侧均正常退出，两份归档的独立检查均返回 `consistent`。

| 数据与区间 | LIO / VIO | 关键帧 / 文件 | 回环查询 / 接纳 | 最终位姿版本 |
| --- | ---: | ---: | ---: | ---: |
| Retail 全段 | 1,352 / 1,351 | 172 / 516 | 13 / 2 | 2 |
| CBD 前 119 秒 | 1,184 / 1,183 | 97 / 291 | 10 / 1 | 1 |

回放期间采到的同步计算 P99 在 Retail 为 0.34 / 0.36 ms，在 CBD 为 0.33 / 0.31 ms，顺序为基线、候选。停机末次局部轨迹传感器时刻分别为 `946685572.899796` 和 `1661398750.014263`，两侧吻合。

完整构建日志、回放对照、归档检查和关键帧摘要见工作区 `validation/synchronizer-frontend-boundary/`。逐帧验证数据在核对后清理。
