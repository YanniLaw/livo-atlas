# 在线 Gaussian 子地图

独立 GPU 进程接收拥有数据的重建观测，训练有界 Gaussian 工作集，并输出版本化预览。
默认 `gaussian.persist_submaps=false` 保留 [C1 单活动模型](p6-03c1-validation.md)；设为
`true` 后启用 C2b 的历史资产、刚性重用、组内重建和持久目录，见
[阶段验证记录](p6-03c2b-validation.md)。普通 C++ 核心保持与 ROS、torch、CUDA 分离。

两个模式均使用同一个 `src/app/livo_main.cc` 和同一个 Python worker 入口。ROS1 Noetic
与 ROS2 Jazzy 的区别仍在接入和参数表示；分别使用 `/` 和 `.` 分隔参数。旧版的 GPU 和 DDS 实测范围见各阶段记录。Jazzy 运行验证待完成。

共享入口用 `SetOnlineSubmapDeltaCallback` 将观测交给 `OnlineGaussianMapper::ObserveDelta`。
追加传入新关键帧的修正位姿和本轮成员修订，封存传入最后一次成员修订。派发训练或联合渲染时
取得与任务一致的只读位姿快照。位姿优化提交携带新版本的完整快照，索引据此更新各块绑定，并
用训练时及归档时的相对位姿判断是否需要重建。SDK 也可通过 `Observe` 接收完整通知。

这里保存的是每块最近至多 10 个视图的稀疏工作集。Gaussian 不向前端或后端反馈定位测量，
在线联合渲染读取已确认的最多两块；densification、跨块联合训练和整套 SLAM session 恢复属于后续工作。

可选的[留出数据隔离](gaussian-holdout-isolation.md)先冻结划分，再禁止 heldout 参与
训练、重建和状态恢复，并保存完整训练 lineage。
[最终快照评分](gaussian-heldout-scoring.md)读取已封口权重进行只读留出评估；在线评分调度仍待接入。

## 环境与构建

先按[核心构建](core-build.md)准备编译依赖，再按[离线 Gaussian 实验](p6-03b-gpu-probe.md)
创建独立 Python/CUDA 环境并预编译 `gsplat.csrc`。现有环境需补装 pip 清单中的 PyYAML。
worker 默认使用 `cuda:0`，要求至少 4 GiB 空闲显存，并将 PyTorch 的进程分配比例限制为显存总量的
40%。该限制适用于 PyTorch 分配。worker 检查 CUDA 和预编译扩展后才会接受训练。

以下示例假设当前目录是工作空间根目录，运行数据放在包外。按实际电脑替换路径。
自定义 GTSAM 安装可通过 `GTSAM_DIR` 指定。ROS 参数见[在线回环设置](online-loop-backend.md)。

```bash
source /opt/ros/noetic/setup.bash
catkin_make -j1 -DLIVO_ATLAS_ROS_VERSION=1 \
  -DSophus_DIR=/path/to/Sophus/build
source devel/setup.bash
```

ROS2 Jazzy 使用现有工作空间和 `livox_ros_driver2` 环境，例如：

```bash
source /opt/ros/jazzy/setup.bash
source /path/to/livox_driver_ws/install/setup.bash
colcon build --packages-select livo_atlas --parallel-workers 1 --cmake-args \
  -DLIVO_ATLAS_ROS_VERSION=2 \
  -DSophus_DIR=/path/to/Sophus/build
source install/setup.bash
```

Linux 目标包含 C++ 桥接层。节点每次启动读取 `gaussian.enabled`，默认 `false`。
`GaussianMapping` 组织建图器、预览发布和封存，`LIVO_ATLAS_HAS_LINUX_GAUSSIAN_BRIDGE`
由目标平台提供的桥接库决定。
在 Linux 上可用同一二进制切换纯 LIVO 和在线 Gaussian。其他目标收到启用请求时，
节点会在创建输出目录前报告平台要求。
编译桥接层使用现有 C++ 依赖，Python/CUDA 环境在启动独立 worker 时使用。
[节点装配](../src/app/gaussian_mapping.cc)

## 启动 worker

在单独终端启动 worker，它只接收一个会话。socket 的父目录必须由当前用户拥有且
只对该用户开放，socket 路径不得已存在。下面的预览目录也必须不存在，且不得包含关键帧
数据集或位于其中。预览目录的父目录必须已经存在。Linux Unix socket 的绝对路径最多 107 字节，
路径太长时可把运行目录放在较短的位置。

worker 默认读取仓库的 `config/gaussian.yaml`，`--config` 可选择其他文件。节点与 worker 共用
`gaussian.socket_path` 和每条消息的 `gaussian.transfer_timeout_ms`。请使用绝对 socket 路径，以便两个进程从不同目录启动时仍找到同一个 socket。`gaussian.worker` 下可设置
`seed_policy`、设备、显存预算、深度损失权重及 Adam 学习率。`device` 使用
`CUDA_VISIBLE_DEVICES` 映射后的设备编号。`coverage` 需要启用持久子地图。
`--socket` 和 `--seed-policy` 可覆盖对应的 YAML 值。

以下示例从仓库默认配置生成本次运行的 YAML。

```bash
export LIVO_REPO="$PWD/src/livo-atlas"
export LIVO_PYTHON=/path/to/3dgs-env/bin/python
export LIVO_RUN=/path/to/new-run-directory
mkdir -m 700 "$LIVO_RUN"
export LIVO_BACKEND_CONFIG="$LIVO_RUN/backend.yaml"
export LIVO_GAUSSIAN_CONFIG="$LIVO_RUN/gaussian.yaml"
export LIVO_DATASET_OUTPUT="$LIVO_RUN/node-output"
export LIVO_GAUSSIAN_SOCKET="$LIVO_RUN/worker.sock"
export LIVO_GAUSSIAN_OUTPUT="$LIVO_RUN/gaussian"

"$LIVO_PYTHON" - <<'PY'
import os
from pathlib import Path
import yaml

config = Path(os.environ['LIVO_REPO']) / 'config'
backend = yaml.safe_load((config / 'backend.yaml').read_text())
backend['keyframes']['enabled'] = True
backend['submaps'].update(enabled=True, mode='online')
backend['output'] = {'directory': os.environ['LIVO_DATASET_OUTPUT']}
Path(os.environ['LIVO_BACKEND_CONFIG']).write_text(yaml.safe_dump(backend))

gaussian = yaml.safe_load((config / 'gaussian.yaml').read_text())
gaussian['gaussian'].update(
    enabled=True,
    persist_submaps=True,
    shutdown_timeout_ms=30000,
    socket_path=os.environ['LIVO_GAUSSIAN_SOCKET'],
    output_directory=os.environ['LIVO_GAUSSIAN_OUTPUT'],
)
Path(os.environ['LIVO_GAUSSIAN_CONFIG']).write_text(yaml.safe_dump(gaussian))
PY

env -u PYTHONPATH PYTHONNOUSERSITE=1 \
  OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  "$LIVO_PYTHON" "$LIVO_REPO/tools/3dgs_probe/online_worker.py" \
  --config "$LIVO_GAUSSIAN_CONFIG"
```

将上述两个配置文件路径也设置到节点终端。正常停止节点会结束 worker；socket、GPU、协议或 worker
错误会使 Gaussian 停止并关闭连接，前端继续运行。当前没有自动重连；要重新运行请启动新 worker，
并选择新的预览目录。worker 的错误与节点最终的 `livo_atlas gaussian:` 统计应一起检查。

## ROS1 Noetic

使用仓库提供的 Avia 标定启动。更换设备时使用对应的传感器参数和实际标定。

```bash
roslaunch livo_atlas mapping_avia.launch rviz:=false \
  backend_config:="$LIVO_BACKEND_CONFIG" gaussian_config:="$LIVO_GAUSSIAN_CONFIG"
```

使用 bag 时，在启动节点前设置 `/use_sim_time`，再在另一个终端使用 `rosbag play --clock`。
程序在仿真时间暂停时仍使用墙钟轮询 worker。节点结束时先完成后端及其最后的位姿通知，
再停止 Gaussian。

## ROS2 Jazzy

```bash
ros2 launch livo_atlas mapping_avia.launch.py \
  backend_config:="$LIVO_BACKEND_CONFIG" gaussian_config:="$LIVO_GAUSSIAN_CONFIG"
```

对仿真时间输入，添加 `use_sim_time:=true`。ROS2 的处理定时器使用墙钟。
两端的可选回环、全局轨迹和几何输出仍按各自已有参数启用，无需增加第二个节点入口。

## 使用 ROS1 bag 做成对检查

`tools/run_baseline.py` 要求一个与开发目录分开的、已构建的 catkin 源码副本，避免节点运行
产物进入开发源码。下面使用 Linux 常规构建，当前目录为包根目录。
bag 和各输出路径按实际机器修改。比较工具使用 NumPy、PyYAML 和 Pillow。

```bash
export LIVO_WS_COPY=/path/to/isolated-catkin-workspace
export LIVO_BAG=/path/to/Retail_Street.bag
export LIVO_CHECK=/path/to/existing-validation-directory
source /opt/ros/noetic/setup.bash
source "$LIVO_WS_COPY/devel/setup.bash"

OMP_NUM_THREADS=1 OMP_THREAD_LIMIT=1 OPENBLAS_NUM_THREADS=1 \
python3 tools/run_baseline.py --workspace "$LIVO_WS_COPY" --bag "$LIVO_BAG" \
  --output "$LIVO_CHECK/off" --port 11341 --cpu-affinity 0 \
  --submap-mode online --loop-closure --semantic-output --image-queue-size 32 \
  --rate 1 --duration 10

# 此时按前文启动 worker；socket 和预览目录均使用此前不存在的路径。
OMP_NUM_THREADS=1 OMP_THREAD_LIMIT=1 OPENBLAS_NUM_THREADS=1 \
python3 tools/run_baseline.py --workspace "$LIVO_WS_COPY" --bag "$LIVO_BAG" \
  --output "$LIVO_CHECK/on" --port 11342 --cpu-affinity 0 \
  --submap-mode online --loop-closure --semantic-output --image-queue-size 32 \
  --rate 1 --duration 10 --gaussian-socket "$LIVO_GAUSSIAN_SOCKET" \
  --gaussian-output "$LIVO_GAUSSIAN_OUTPUT" --gaussian-persist-submaps

python3 tools/compare_gaussian_replays.py --off "$LIVO_CHECK/off" \
  --on "$LIVO_CHECK/on" --previews "$LIVO_GAUSSIAN_OUTPUT"
```

`--cpu-affinity 0` 只是示例，两次应选用本机允许的相同 CPU。比较工具要求输入、共享参数、
二进制、四组前端数组、发布图像/点云语义及原始关键帧文件完全一致，并检查回环最终结果、
有界统计和播放期间真实训练确认的完整预览。关闭组和开启组必须使用不同目录，预览目录、
会话及图像尺寸须与开启组配置和元数据一致；差异会原样报告，不自动调整数值容差。确认短段
后可使用新的输出路径按相同方式回放完整 bag。结果不包含真值评价，也不能替代长距离或
长期连续运行测试。

## 模式、目录和停止

`gaussian.persist_submaps` 是严格 boolean，默认 `false`，必须与 `gaussian.enabled=true`
一起使用。`gaussian.shutdown_timeout_ms` 是正整数，默认 3000。上述持久化示例和 runner
显式设置 30000。回放工具读取 YAML 中的模式，`--gaussian-persist-submaps` 可开启持久模式。
模式在会话建立前确定。

| 行为 | C1 默认模式 | C2b 持久模式 |
| --- | --- | --- |
| IPC | schema 1 | schema 2，worker 从 hello 选择模式 |
| 切换主分组 | 清空原模型 | 先保存并提交引用，再释放、加载/初始化 |
| 纯刚性修正 | 失效并重置 | 外部绑定更新，reuse 0 步，参数/资产不改写 |
| 任一来源 primary 局部位姿改变 | 重置 | 立即 needs_rebuild，保留视图各训练 20 步，最多 200 步 |
| 候选拒绝 | 清空模型 | 释放候选 GPU 张量，恢复原驻留确认；按最新绝对位姿判定可用性 |
| 新增同版本前沿 | 允许旧覆盖继续使用 | 允许旧覆盖继续使用，实际覆盖单独记录 |

持久模式输出示例：

```text
gaussian/
├── map.json                   # 带会话、序号、目标版本和覆盖的异步目录
├── status.json                # 当前预览的异步采样
├── preview-<job>.png/.json     # 最近 8 对确认预览
└── states/
    └── <asset_id>/
        ├── manifest.json
        ├── gaussians.npz
        └── observations.npz
```

内容身份 `session_id/submap_id/source_generation/content_job_id` 只在 view/rebuild 确认后改变；
`binding_job_id` 也记录接受的 reuse。目录分别描述最近确认内容和旧持久资产，`volatile=1`
表示更新仍仅在内存。逻辑 primary、来源完整 primary、最近保留的训练帧是三个不同范围。
被 coalesce 跳过或容量不足的分组明确为 missing，文件不会声称补齐未训练帧。

所有者用完整绝对位姿比较原 canonical primary；不会只检查最近窗口或累积回环增量。
整块刚性变换只修改父坐标绑定。即使变化成员已从窗口淘汰，也触发重建；重建只用保留视图。
CPU 确认快照在候选原地修改期间保持，跨块拒绝恢复原驻留块；恢复成功本身不保证它仍 current。

保存顺序为：三文件资产同步成功、C++ 持久提交 map.json、worker 确认完整持久引用集合，
再删除被替换的旧资产。第一次保存也必须确认引用集合。rename 后同步不确定会停止 Gaussian
并保留旧、新资产，前端继续。目录和 status 都是带时间、会话、版本的异步快照；在线消费者
使用所有者线程上的 `GetMapSnapshot()` 读取最新内存状态。

正常 Finish 优先拒绝未决候选、保存 dirty 确认、提交目录并清理替换资产。超时或失败明确
输出 `incomplete=1` 和未保存身份；中断可能丢失最近 volatile 更新。已有历史文件可独立
按[资产说明](gaussian-state.md)检查/恢复，在线 worker 不自动接管旧会话，也不恢复前端和位姿图。

高斯处理发生终止故障时，后台在最后一次普通状态写入之后原子更新 `status.json`，记录
`status=failed` 和首个故障原因，清空 `preview` 并置 `ready=0`。`last_confirmed_map_sequence`
和 `last_confirmed_pose_version` 来自同一次已校验的 worker 回执。序号 0 表示还没有确认目录。
文件系统写入失败时通过 GLOG 报告；状态发布沿用高斯后台，SLAM 前端继续处理输入。

启用封口时，SLAM 结束后会为高斯终止故障写出 `finalization.json`。失败报告中的地图身份和
资产引用对应最后确认的历史前沿，`target_valid=0` 表明本次最终目标没有完成。现有历史地图
和资产由原有持久化流程保留。成功地图的导出和评分继续要求封口报告、最终位姿和资产一致。

### 历史子地图读取

在包根目录运行下列命令，传入已结束会话的高斯目录及对应的 SLAM 关键帧目录。默认列出
可按需读取的子地图，添加 `--submap-id` 可冷读并校验指定资产。输出是 JSON 摘要。

```bash
python3 tools/3dgs_probe/gaussian_catalog.py \
  --map-directory /path/to/gaussian \
  --keyframes /path/to/slam/keyframes \
  --submap-id 0
```

目录只检查元数据和资产清单，选中时才读取该块的数组。成功会话使用封口报告，终止故障
会话使用报告与 `status.json` 共同确认的历史前沿。历史前沿读取指定的原始帧前缀、位姿
版本和成员修订。地图序列、位姿版本或故障报告所列资产与已确认前沿不一致时返回错误。
故障会话中未被确认地图引用的半写入资产目录会跳过，读盘过程保留原档案。

Python 调用 `open_catalog()` 后，可用 `load_submap(catalog, id)` 获取不可变的子地图绑定
和拥有数组的 `GaussianState`。`source_pose_version` 是资产捕获版本，`parent_from_submap`
是目录所记录位姿版本的 4×4 变换。打开与加载期间采用停止写入的档案，加载时复查三个
目录头文件和选中资产摘要。[设计和 CBD 复验](superpowers/plans/2026-11-29-gaussian-catalog.md)

### 重绑到较新的归档位姿

对同一 SLAM 档案添加 `--target-pose-version 1`，或在 Python 中传入
`open_catalog(..., target_pose_version=1)`，可评估严格晚于原目录的已归档位姿版本。JSON 的
`recorded_pose_version` 和 `recorded_frame_count` 保留原地图前沿。`pose_version`、`parent_frame`
及 `parent_from_submap` 使用目标坐标，`frame_count` 为目标记录与原目录帧数的较大值。需要
补齐位姿尾部时沿用该版本记录的锚点规则。读取器检查从原版本到目标版本的连续性，以及
归档帧数和优化前缀是否回退。地图序列及会话仍取原目录。

读取器按资产的完整捕获成员比较相对位姿，包括已退出训练窗口的帧。几何关系保持时，仍可
按需读取原资产并使用新的 `parent_from_submap`。块内发生变化时，该块 ID 出现在
`needs_rebuild`，选中它会在打开 NPZ 之前报错。返回的 `GaussianState` 保留捕获坐标和来源，
使用目标坐标时应用同次返回的绑定。目标位姿与用到的原始位姿摘要在加载前后复查。
[重绑验证](superpowers/plans/2026-11-29-gaussian-rebinding.md)

## 资源和统计

- 位姿前沿、逻辑目录最多 512 帧/项；拥有确认内容的分组最多 32 块。达到容量后新组保持
  missing/resource_limit，已有块继续维护。
- 一个 GPU 模型、一个稳定 CPU 确认；跨块决策期间最多额外一个有界 CPU 加载状态。
  单块最多 10 视图、每视图 1M 像素和 100,000 输入云点、每来源 1,000 个高斯、总 10,000 个。
  保留视图数及高斯数量上限由 IPC 和资产格式约定。
- map.json ≤512 KiB；每资产清单/参数/观测分别 ≤512 KiB/1 MiB/192 MiB。
  最多 32 个引用资产和 1 个替换中资产，逻辑文件总量 ≤33×193.5 MiB，写入前保留至少
  1 GiB 加一个最大资产空间。实际 RSS、文件系统块数和第三方 GPU 分配另行测量。
- pending/in-flight 各 1；最多两次前台尝试后尝试一个历史 repair，循环选择历史块。
  激活前置操作即使过期也消耗尝试预算；成功激活及其后续 view 只计一次。
  有工作时两次任务之间最多一次目录/状态发布，目标更新合并到最新绝对状态。
- PNG 是该确认时刻的 RGB 渲染。元数据区分 view 20 步、reuse 0 步、rebuild 20×视图数。
  比较工具不把 0 步重绑计作训练；最近 PNG 全为重用时，还需校验持久资产和此前的
  `effective_training` 累计计数。该计数只包含已确认、有深度监督、非零梯度及参数变化的训练，
  不以 accepted 减 rebinds 推断有效训练。
- 退出输出 checkpoint/load/rebind/rebuild/prune、map_sequence、missing/needs_rebuild/dirty、
  逻辑资产字节及 incomplete，原延迟分桶保持。view latency 从观测入桥计时，独立 reuse/rebuild
  从调度选中计时，均到确认并包含任务前置保存、准备和通信；worker 时间仅覆盖该命令的准备
  与 GPU 等待，不能等同 kernel 时间或画质。

文件系统/GPU 长期阻塞时无法保证硬实时退出。CPU/GPU 测试、短 bag 和重复输入不能替代
长距离数据、长期耐久或真值精度评价；当前资源上限也不代表完整覆盖或高质量稠密重建。

## 可选的最终位姿收敛

`gaussian.finalize_on_shutdown` 默认 `false`，保留原先的在线调度和普通 `Finish()`。
需要最终交付时将它设为 `true`，并同时开启 Gaussian 与 `persist_submaps`。
共用 main 先完成回环后端和 `LivoSystem`，再修复已有确认内容、保存最后一个驻留模型、
提交目录及停止 worker。整个步骤使用 steady clock，不依赖 ROS 时钟继续前进。

在本次运行的 `gaussian.yaml` 中设置 `gaussian.finalize_on_shutdown` 为 `true`，并指定
整数 `gaussian.finalize_timeout_ms`，默认 60000，范围为 1..600000 ms。正式持久运行仍建议
设置 `gaussian.shutdown_timeout_ms` 为 30000。

SDK 使用 `GaussianFinalizationResult OnlineGaussianMapper::Finalize(milliseconds) noexcept`。
调用者先成功完成自己的 backend/system，`LivoSystem::IsFinished()` 才能放行；
单独 `SealInput()` 不够。前置条件失败不改变 mapper，可修正顺序后重试；一次被接纳的
调用就是终端操作，随后重复调用返回缓存结果，普通 `Finish()` 和析构仍然幂等。

最终位姿包含后端优化前缀和投影尾部。排空之前已发出的 accept 回执后，固定至多 32 块
已有确认内容为 E，只修复 E 的历史几何状态。未确认候选被拒绝，missing 组不会补训练。
纯刚性修正重用数组；组内变化仍只使用该块保存的至多 10 个视图，每视图 20 步重建。
因此 succeeded 表示已有内容与最终位姿一致，不表示所有关键帧已训练或稠密地图完整。

`finalize_timeout_ms` 覆盖排空、修复及中途切块保存。到期停止派发/接纳修复，再执行原有
shutdown 预算内的持久收尾。正常修复完成后的最后一次保存、目录确认和 stop 单独计时，
可跨过修复截止时间；晚到修复结果不能将 timed_out 改为 succeeded。
在途 GPU、文件同步和 join 无法硬抢占，实际退出耗时可能更长。

显式请求才新增至多 16 KiB 的 `finalization.json`，不改变 map.json 或资产 schema。
报告记录目标、冻结的 E、引用资产、current/needs_rebuild/missing/dirty、durable、
worker_stopped、阶段耗时及 before/after 计数。文件的 elapsed_seconds 到报告发布前为止；
节点日志/返回 DTO 的 total_seconds 还包含报告发布。before/after 区分 Finalize 入口前与终端阶段计数；入口前也可能含 EOF 排空，
不能单独当作纯回放吞吐。原有 Gaussian 总计数和延迟桶累计到停止为止。

报告文件描述地图事实，不能自证它本身的 fsync。节点日志另有 report_persisted，只有
status=succeeded 且 report_persisted=1 才返回成功；报告发布失败仍完成轨迹/几何消费者的
收尾。rename 后目录同步失败保留可见报告并返回 commit_uncertain，不再次写盘或回滚。

回放工具增加 `--gaussian-finalize-on-shutdown` 与
`--gaussian-finalize-timeout-ms 60000`，要求 `--gaussian-persist-submaps` 和 worker 路径。
启用后 SIGINT 等待为修复预算加 90 秒，另写 shutdown-resources.csv，summary 记录实际
退出时间和 forced_termination；原 resources.csv 仍只描述在线回放。
严格比较工具会逐资产核验 SHA、数组及完整 canonical primary，再核对最终报告、节点日志
和正常退出。单独查看一个可见 JSON 不能证明原进程完成了持久发布。

<a id="在线联合渲染c3c1"></a>

## 在线联合渲染（C3c1 / C3c2a）

开启后，同一个 worker 在安全的串行边界读取已确认内容，生成独立文件预览。
查询为所有已确认内容中最新的 retained 训练帧；选择其所属组及紧邻的前一逻辑组。
若查询组尚待重建，则等待；邻组不可用时明确记录单块及原因。
默认 `temporal` 按时间相邻选择；`spatial` 根据已确认的优化后范围和查询相机选择历史块。
有版本的双ROS图像发布已在[C3c2b](p6-03c3c2b-ros-preview.md)独立接入；
默认关闭，使用同一main和共享转换。实际结果见[验证记录](p6-03c3c2b-validation.md)。

| 参数 | 默认值 | 开启时范围/依赖 |
| --- | --- | --- |
| `gaussian.joint_render_enabled` | `false` | 必须启用 Gaussian 和 `persist_submaps` |
| `gaussian.joint_render_policy` | `temporal` | `temporal` / `spatial`；空间策略还要求开启联合渲染 |
| `gaussian.joint_render_interval_ms` | `1000` | `100..60000` 毫秒 |
| `gaussian.joint_render_timeout_ms` | `5000` | `1..60000` 毫秒 |

两端 launch 读取同一份 `gaussian.yaml`。在现有 `gaussian` 段设置以下值。

```yaml
gaussian:
  enabled: true
  persist_submaps: true
  joint_render_enabled: true
  joint_render_interval_ms: 1000
  joint_render_timeout_ms: 5000
```

两个回放工具在创建输出前同时检查工作关键帧目录和最终导出目录；预览目录须与它们互不包含。
未提供的旧持久化/Finalize CLI开关不会覆盖已加载的YAML配置。联合验收模式要求两侧显式开启Finalize，
分别核对最终报告，并要求实际保留文件对数等于 `min(4, saved)`。

两端仍使用同一 C++ main 和 Python worker。新能力通过 schema2 的
`joint_render_v1` 显式协商；worker 版本不支持时会报告 Gaussian 会话失败。
空间策略额外协商 `joint_render_spatial_v1`，仅在候选回复中附加有界的
`GaussianRenderMetadata`；owner 收到 accept 的 commit 确认后才将它与 content 一起记录。
范围来自优化后参数的来源帧分组，每组保留原始 K、相机外参和最新 retained 采集时间。
刚体复用保持同一内容的元数据，重建产生新内容，checkpoint/prune 沿原资产生命周期管理。
元数据不写入现有 asset/map schema，不表示进程重启后能恢复完整会话。
独立核心的 `SelectGaussianRender` 空间重载使用 retained 查询相机及同一版绑定，
允许选择非相邻历史块。最多取一个邻块，按保守投影面积、盒距离、ID排序；没有候选时
使用 `no_spatial_candidate` 单块结果。投影面积是候选上界，包含 scale 和数值余量，
不表示实际可见像素或遮挡结论。默认重载仍按前一逻辑组选择。空间请求携带选中块的确切元数据与选择摘要，
worker 在推理前核对已确认内容；返回时 owner 再按当前地图校验。

空间投影的 CUDA 对照可以独立复现。先按本文准备预编译 gsplat 环境，再从工作空间根目录运行；
将 `Sophus_DIR` 与 `LIVO_PYTHON` 换成本机路径：

```bash
export OMP_NUM_THREADS=1 OMP_THREAD_LIMIT=1 OPENBLAS_NUM_THREADS=1
cmake -S src/livo-atlas -B build/spatial-check -DLIVO_ATLAS_ROS_VERSION=0 \
  -DBUILD_TESTING=ON \
  -DSophus_DIR=/path/to/Sophus/build
cmake --build build/spatial-check --target gaussian_projection_probe -j1
export LIVO_PROJECTION_PROBE="$PWD/build/spatial-check/gaussian_projection_probe"
cd src/livo-atlas
PYTHONPATH=tools/3dgs_probe:tests/3dgs_probe "$LIVO_PYTHON" -m unittest \
  discover -s tests/3dgs_probe -p test_spatial_projection.py -v
```

测试使用真实 C++ 投影实现与固定种子的实际 gsplat 中心、半径及 alpha 像素，要求可用 CUDA，
缺少 probe 或 GPU 时会失败。普通核心及头文件检查本身仍不需要 CUDA。

SDK 的 `WriteGaussianRender(directory, render)` 要求每个输出目录只有一个发布者，
该目录的写入和保留清理操作全部串行执行。直接从多个线程或进程使用 SDK 时也须遵守；
内置 mapper 的单 I/O 线程已经满足此约束。

worker 只读取 CPU 确认或与当前确认完全对应的持久资产，单次至多两块、20,000 个
Gaussian 和 1,000,000 像素。驻留训练模型可以是未选中的第三块。
推理临时缓冲独立于模型参数、Adam 和梯度；会话代数作为 fence，每块绑定代数独立。
候选丢弃后恢复旧确认，也可以继续只读渲染。训练、持久化、剪枝和渲染共享单任务通道。
两次完整内容尝试后给到期渲染一次机会，随后继续原训练/修复选择。若先同步map时确认已过期，
本次机会到此结束，保留需求并归还原训练/修复选择，避免持续输入导致同步重试饿死内容工作。
邮箱锁短暂被 worker 占用时，尚未入队的渲染或其地图同步保留本次派发机会，下一次
owner 轮询重试，不提前预留内容任务；未入队的同步不算一次已执行同步。
空激活不算驻留内容；无可执行内容工作时，空闲预览不等待不存在的重绑定。

owner 使用同一 map/poses 捕获请求，返回时严格核对 `map_sequence`、位姿前沿、查询和选块来源。
过期结果计入 `stale`。`GetLatestRender()` 返回只读拥有结果；索引、位姿、内容或终端状态变化时失效，
查询不读文件。`GetRenderStats()` 独立记录渲染提交、接纳、过期、保存及失败，不增加训练计数。
`pending_storage` 表示尚未完成写入的拥有结果；明确失败或 I/O 线程 join 后与当前在途计数清零，
累计计数和峰值保留。`wait_reason` 与 `wait_map_sequence` 区分未确认、最新查询不可用、
同步、训练配额和间隔等待；`wait_changes` 只在该二元状态变化时递增，节点据此去重打印。

预览目录最多保留四对 `joint-render-<job>.png/.json`，分别限制为 4 MiB 和 64 KiB。
JSON 最后发布，`as_of` 固定接纳时的 session、map sequence、前沿、绑定、内容和资产引用；
相机、原始 K、采集/接纳时刻、指标与资源数据一并记录。后续地图前进时，文件仍是原版本的历史记录。
当前有效性应查询 owner，文件存在本身不表示当前有效；历史资产沿现有策略剪枝。
接纳日志的 `source_identity` 是完整请求头的有界十六进制编码。较长的编码分段写入 glog，
检查器按任务 ID、偏移和总长度收齐后，逐字段核对文件 `as_of`，并验证原请求类型和 PNG 格式。
检查器也可读取包含完整单行 `source_identity` 的历史日志。

`single` 是查询所属块基准，`joint` 是选中块共同进行深度排序的结果。
`changed_pixels` 比较二者量化后的 RGB 像素；深度误差使用相机 z 和有效稀疏标签。
无有效样本的指标写 `null`；完美 RGB 使用 `rgb_perfect=true`，PSNR 写 `null`。
GPU peak 字段为 worker 累计值，current 字段为当前分配/保留量；在线推理保留 allocator 历史与缓存。
CUDA OOM 或预览写入失败会停用本会话联合预览，训练及持久链继续。
来源、协议、设备或超时错误沿用 Gaussian 会话失败策略，前端继续运行。

两个运行工具共享以下参数：

```text
--gaussian-socket /path/to/worker.sock --gaussian-output /path/to/new-preview-dir
--gaussian-persist-submaps --gaussian-finalize-on-shutdown
--gaussian-joint-render --gaussian-joint-render-interval-ms 1000
--gaussian-joint-render-timeout-ms 5000
--joint-render-policy spatial
```

`--joint-render-policy` 默认 `temporal`，上例显式开启 `spatial`。两者使用同一主入口、
owner、worker 和资源预算。报告将接纳日志的 policy、选中 ID、候选数、候选投影面积、
不确定标记和 CPU 选择耗时与原始请求逐项核对，并统计输入截止前的非相邻选择及实际 RGB 贡献。
候选面积是保守上界，不保证可见、无遮挡或更好的图像质量。

`run_baseline.py` 接收 ROS1 bag，`run_ros2_baseline.py` 接收已转换的 rosbag2。
Noetic记录启动播放器前的稳态时刻和实际选中输入的首末bag时间，以固定速率时间线给出
最终发布的保守下界，再减去10ms余量；启动等待和进程退出耗时均不计入在线窗口。
播放器禁用交互输入，未使用immediate/skip模式；发现wall/steady时钟偏差超过10ms时拒绝时序证明。
该下界依据[Noetic player](https://github.com/ros/ros_comm/blob/noetic-devel/tools/rosbag/src/player.cpp)
与[时间平移实现](https://github.com/ros/ros_comm/blob/noetic-devel/tools/rosbag/src/time_translator.cpp)推导。
Humble在实际输入publish之前记录稳态时刻。检查器独立重算Noetic下界，
播放器仍存活或文件存在本身均不能证明在线。该保守策略会漏计部分有效的末段预览。例：

```bash
python3 tools/compare_gaussian_replays.py \
  --off /path/to/render-off --on /path/to/render-on \
  --previews /path/to/render-on-gaussian --joint-render-comparison \
  --min-joint-dual 6 --min-joint-query-groups 3
```

这对运行均需开启持久训练和 Finalize。比较器检查原始前端数值、观测文件、最终资产及接纳时序；
异步训练次数可以不同。具体实测范围及源码身份见 [空间候选验证记录](p6-03c3c2a-validation.md)与
[C3c1 验证记录](p6-03c3c1-validation.md)。

## 在线自由相机

虚拟相机通过 `gaussian_view/request` 提交位姿和内参，`gaussian_view` 返回实际派发
地图版本和 RGB。启用参数、调度规则和 Noetic 配对回放见[在线自由相机](gaussian-online-free-camera.md)。

## 最终快照联合渲染

`tools/3dgs_probe/render_gaussian_map.py` 只读消费已停止且 Finalize 成功的目录，
将显式选中的一至两块 Gaussian 放在同一次光栅化中处理遮挡。查询相机来自某个
已经保留的训练观测，使用完整最终位姿，包括优化前缀之后的投影尾部。
查询所属块可以不在选择集合内；它仅用于额外的单块参考图，不会自动加入联合输入。

在包根目录运行，路径和 ID 换成实际快照中的值：

```bash
env -u PYTHONPATH PYTHONNOUSERSITE=1 CUDA_VISIBLE_DEVICES=0 \
  "$LIVO_PYTHON" tools/3dgs_probe/render_gaussian_map.py \
  --map-directory /path/to/final-gaussian \
  --keyframes /path/to/keyframes \
  --keyframe-id 17 --submap-ids 0 1 \
  --output /path/to/new-render
```

使用[已固定的 GPU 环境](p6-03b-gpu-probe.md)，其 pip 清单包含 PyYAML 6.0.2。
本机验证复用已有隔离前缀。工具直接读取已保存的地图和观测。
CUDA0 至少有 4 GiB 可用，沿用 PyTorch 40% 分配比例及预编译 gsplat 1.5.3。

输入必须在整个调用中保持不变。工具完整检查目录、最终报告、分组、原始/优化位姿和
逐资产 SHA/数组；重读及发布前再次检查来源。已有内容必须 current、durable，且 E 已冻结、
worker 已停止。未选中的逻辑 missing 明确记录，选中 missing、未保留查询帧或坏引用会失败。
`frames/` 的规范 ID 集合及 `online_submaps/poses/` 最新版本必须与 map 前沿一致；
`online_submaps/records/` 及每个分组必须是真实目录，不能省略或通过目录符号链接替代。
ID 使用规范非负 uint64 十进制；重复、三块以上或超预算请求会拒绝，不自动减块或降分辨率。
输出父目录须存在，输出本身须为新目录，且不能与两个输入目录互相包含。

成功目录包含：

| 文件 | 含义 |
| --- | --- |
| `joint.png` | 选中块的联合 RGB |
| `reference.png` | 保存的去畸变训练观测 |
| `single-reference.png` | 查询所属块在同一最终相机下的渲染 |
| `render.npz` | float32 `rgb/alpha/depth_m` 和 uint8 `valid_mask`（alpha ≥ 0.05） |
| `report.json` | 来源、实际训练覆盖、相机、误差、阶段耗时及资源；最后发布的完成标记 |

深度是 alpha 归一化的相机 z，须结合 mask 使用。RGB L1/MSE/PSNR 在观测的有效图像
mask 内计算；深度误差只使用同时满足图像 mask、稀疏深度 mask 和 alpha 阈值的像素。
零深度样本的误差为 null；完美 MSE 的 PSNR 也为 null，并用 `rgb_perfect` 区分。
报告标注 `training_view=true`、选中/省略/missing 块、实际 retained IDs、capture 与最新绑定，
不能将局部选择解释为完整场景或新视角评价。变化像素只证明数值变化，不保证画质提升。
`blocks` 只列有内容的块，所有无内容分组完整保留在 `missing_ids`，避免合法稀疏目录撑大报告。
小文件集合摘要按带来源前缀的相对路径流式计算，同一份快照换挂载路径后摘要保持一致。

每次至多 20,000 Gaussian、一个至多 1M 像素的相机；CPU 一次只读取一个完整资产，
GPU 只接收精简推理参数。相机相对变换先在 float64 中完成，中心和各向异性形状使用同一旋转。
报告区分全目录读取/验证、CUDA 初始化、首帧、单块/联合渲染和传输；总时间到报告发布前，
GPU 峰值仅指 PyTorch allocator，RSS 为进程历史峰值。离线启动耗时不能当作在线刷新速度。

OOM、设备/扩展或文件错误返回非零；创建输出后的失败尽量留下至多 4 KiB 的 `failure.json`，
不会发布成功报告或覆盖旧输出。完成标记不新增 fsync 承诺，也不能由文件自证原 Finalize 的
持久提交。来源变化检测不提供并发事务隔离，不能传入仍在更新的在线目录。
实际结果与复现见 [C3b 验证记录](p6-03c3b-validation.md)。自动选块、在线显示、跨块去重
与外观修正留待后续设计。封口地图可通过 CPU 工具导出完整 SH0 PLY，在外部查看器自由浏览。
[高斯地图 PLY 导出](gaussian-ply-export.md)

封口后的独立留出相机评分见[在线留出评估](gaussian-online-evaluation.md)，默认关闭。
