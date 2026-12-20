# ROS 2 Jazzy 迁移实施计划

> 实施时按 [设计方案](ros2-jazzy-migration-design.md) 逐项执行。使用 Superpowers 的执行者可按 `superpowers:executing-plans` 跟踪下方复选框。未勾选表示尚未验证。

**目标**　在本机完成源码迁移，保留独立核心与 Noetic，交付一份可在 Ubuntu 24.04 复现的 Jazzy 候选版本。

**架构**　共用 `src/app/livo_main.cc` 和 `LivoSystem`。版本选择留在 CMake 和工具入口，ROS 2 API 调整集中在接入层。

**技术栈**　C++17、CMake 3.16+、catkin、ament_cmake、colcon、CTest、Python unittest。

## 执行约束

- 第一阶段 P1-01 至 P1-07 只改本地 `src/livo-atlas`。执行验证时使用本地独立目录。第二阶段需要另行取得服务器写入授权。
- 保留 `0/1/2` 三个构建模式和 `LIVO_ATLAS_USE_OPENMP=AUTO`。不增加发行版宏或第二个 ROS 2 节点。遵循 [Google C++ 项目约定](cpp-style.md)，函数定义间留空行。
- 保留消息、服务、参数、标定、算法和线程模型。旧 Sophus 只处理可复现构建。暂不升级其 API，不配置 GPU。
- 测试先证明现状的缺口，再做最小修改并复测。只提交本项相关路径，不推送。每个验证目录使用新名称，输入 bag 和既有报告只读。

## 重点复核

| 容易漏掉的情况 | 预期结果 | 对应步骤 |
| --- | --- | --- |
| ROS 2 缓存配上 Noetic、Humble 或空环境 | 在编译或播放前明确失败，独立模式不受影响 | P1-01 |
| 安装后丢失间接依赖或类型支持 | 外部工程能编译，DDS 能创建消息和服务 | P1-02、第二阶段 |
| 本机恰好注册了旧 Sophus | 显式前缀可复现，错误版本能被识别 | P1-03、P1-04 |
| 缺少安装权限或重复部署 | 报告缺项，预览无副作用，满足依赖时无安装动作 | P1-04 |
| MCAP 被误当 SQLite3、DDS 继承旧变量或轨迹路径失配 | 两次读取一致，发现范围仅作用于测试，轨迹可归档 | P1-05、第二阶段 |

## 第一阶段 · 本机

### P1-01　统一构建与回归入口

**涉及文件**　`CMakeLists.txt`、`package.xml`、`cmake/ros2.cmake`、`tools/run_regression.py`、`tests/test_regression_tools.py`。

- [ ] 从包根目录执行以下准备命令。记录基线和可用空间，确认 `RUN` 是新目录。下文命令沿用这些变量。

```bash
PKG="$(git rev-parse --show-toplevel)"
cd "$PKG"
WS="$(cd ../.. && pwd)"
mkdir -p "$WS/validation"
RUN="$(mktemp -d "$WS/validation/jazzy-migration.XXXXXX")"
git status --short --branch
git rev-parse HEAD
df -h "$RUN"
```

- [ ] 在 `RegressionToolsTest` 给 `build_and_test` 与 `run_replay` 补同一组环境用例。模拟子进程，断言 `1/noetic`、`2/jazzy` 能进入执行，`2/humble`、`1/jazzy`、缺失变量时无构建或播放进程且状态为 `unavailable`。更新 `run_replay_fixture` 同时设置两个变量，保留 stderr 计时断言。
- [ ] 运行 `python3 -m unittest discover -s tests -p test_regression_tools.py -v`，确认旧映射拒绝 Jazzy。记录以下反例在修改前进入依赖查找，修改后应在查找 ament 前退出并指明 Jazzy。仅看退出码不足以证明校验生效。

```bash
env ROS_VERSION=2 ROS_DISTRO=humble cmake -S . -B "$RUN/reject-humble" -DLIVO_ATLAS_ROS_VERSION=2
env -u ROS_DISTRO ROS_VERSION=2 cmake -S . -B "$RUN/reject-empty" -DLIVO_ATLAS_ROS_VERSION=2
env ROS_VERSION=1 ROS_DISTRO=jazzy cmake -S . -B "$RUN/reject-mixed" -DLIVO_ATLAS_ROS_VERSION=2
```

- [ ] 在 `CMakeLists.txt` 更新帮助和模式 2 校验。在 `run_regression.py` 共用 `{'1': 'noetic', '2': 'jazzy'}`，构建从缓存取模式，回放从 `ros1/ros2` 取模式。保留退出码 `2` 和 `summary.json`。
- [ ] 以 `$ROS_VERSION == 2` 声明依赖。转换库关联 `builtin_interfaces`，节点库关联 `tf2`、`rcl_interfaces` 及直接使用的消息包。按工具实际用途补充 `rclpy`、`rosbag2_py` 等运行或测试依赖，避免进入普通 SDK 的导出清单。
- [ ] 复跑上述测试与反例，核对进程是否被调用及具体错误原因。提交 `Select Jazzy for ROS 2 builds and regression runs`。

### P1-02　迁移接入层并保留现有数据通路

**涉及文件**　`src/ros2/{livo_node,livo_publisher,measurement_conversions,livo_config}.cc`、`include/livo_atlas/ros2/{livo_publisher,measurement_conversions}.h`、`tests/ros2/session_test.cc`、`tests/installed_{geometry,trajectory}_consumer/CMakeLists.txt`。

- [ ] 先运行下方检索，核对旧引用。只改 ROS 2 目标，保留 ROS 1 的 `cv_bridge.h`。

```bash
rg -n 'rclcpp/qos_event\.hpp|cv_bridge/cv_bridge\.h>|tf2/LinearMath/Quaternion\.h>|tf2_ros/transform_broadcaster\.h>' \
  src/ros2 include/livo_atlas/ros2 tests/ros2
```

- [ ] 按设计第 2 节替换事件、图像和 TF2 头。为 `builtin_interfaces::msg::Time`、`rcl_interfaces::msg::ParameterDescriptor` 直接包含所需声明。更新两个安装消费者的帮助和报错文案。
- [ ] 对照 `tests/ros2/{measurement_conversions_test,session_test,node_test,global_output_clock_test,submap_publisher_test}.cc`，保留时间戳、图像所有权、暂停时钟、TF 与子地图查询断言。只补缺失的行为用例，避免给已有覆盖重复加测试。
- [ ] 复查检索结果为空，检查 `git diff -- src/ros1 include/livo_atlas/ros1 msg srv config` 没有迁移引入的变化。记录 Jazzy 编译待验，提交 `Update ROS 2 adapters for Jazzy APIs`。

### P1-03　复现第三方依赖

**涉及文件**　新增 `scripts/patches/sophus-a621ff2e.patch` 和 `docs/development.md` 的依赖小节。核对 `cmake/{core,optimization,glog_target,sophus_target}.cmake`、`cmake/livo_atlasConfig.cmake.in`、`cmake/ros2_dependencies.cmake.in` 的查找与导出规则。

- [ ] 在独立副本检出设计固定的 Sophus 提交。记录 `sophus/so2.cpp` 的原始默认构造，核对补丁只改该构造。用户原有 Sophus 目录保持不变。
- [ ] 在独立副本内执行 `git apply --check "$PKG/scripts/patches/sophus-a621ff2e.patch"`，再应用补丁。用 `-DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=ON` 配置，构建目标 `Sophus`。把副本构建目录的绝对路径赋给 `Sophus_DIR`，确认其中有 `SophusConfig.cmake` 和 `libSophus.so`。后续回到 `"$PKG"` 执行。
- [ ] 核对两端与 SDK 均按设计解析 GTSAM 4.2、glog 和旧 Sophus。检查 `tools/run_regression.py` 的 `install_consumer` 传递实际查找目录。只有出现解析差异才调整构建文件，P1-06 用安装消费者复验。
- [ ] 在开发说明写清源码与构建目录的保留要求、用户前缀、Livox 独立工作区和两套 Python 环境。提交 `Document reproducible third-party dependencies`。

### P1-04　提供环境检查与安装脚本

**新增文件**　`scripts/check_dependencies.sh`、`scripts/install_dependencies.sh`、`tests/test_dependency_scripts.py`。在 `cmake/tests.cmake` 沿用现有 Python 测试注册方式。

- [ ] 先用 `tempfile` 和临时 `PATH` 提供包查询、安装及提权命令的替身。验证检查无写入、预览不安装、无权限返回缺项、重复执行无操作、错误系统组合退出 `2`。测试不得调用真实安装命令。
- [ ] 运行 `python3 -m unittest discover -s tests -p test_dependency_scripts.py -v`，确认缺少脚本时用例失败。
- [ ] 检查脚本按设计第 3 节输出版本、来源及缺项。验证旧 Sophus 头与配置，覆盖只有现代头的误匹配。检测 Livox 时使用已加载的 ROS 2 前缀。安装脚本复用同一套规则，仅处理有候选的缺失系统包。脚本直接执行和被复用时不得重复触发入口。
- [ ] 分别执行 `bash -n scripts/check_dependencies.sh` 和 `bash -n scripts/install_dependencies.sh`。复跑单测，在 Noetic 终端运行检查和 `bash scripts/install_dependencies.sh --dry-run`，核对输出。提交 `Add dependency checks and an installation preview`。

### P1-05　迁移数据转换、回放和启动说明

**涉及文件**　`tools/{convert_ros1_bag,run_ros2_baseline,gaussian_replay_options}.py`、`tests/{test_ros2_tools,test_regression_tools}.py`、`tests/ros_common/shutdown_process.py`、`launch/mapping_avia.launch.py`、`tools/gaussian_viewer/{__main__,ros2}.py`。

- [ ] 在 `test_ros2_tools.py` 增加微型三话题转换用例。验证目标类型库、Livox 类型名、记录时间、整型时间戳和逐话题摘要。使用含 `rosbags==0.10.9` 的 Python 3.10+，运行 `"$CONVERTER_PY" -m unittest discover -s tests -p test_ros2_tools.py -v`，其中 `CONVERTER_PY` 指向转换环境解释器。核对实际执行数，跳过不计通过。
- [ ] 在 `test_regression_tools.py` 用模拟阅读器覆盖预读和播放均传空存储 ID、缺少 `metadata.yaml`、插件打不开和继承旧发现变量。断言失败时没有启动节点。验证轨迹归档读取与写入使用相同的序列名。
- [ ] 将目标切换到 `Stores.ROS2_JAZZY`，保持 ROS 1 源类型库和 `Writer(..., version=8)`。由同一阅读入口打开两次 rosbag2。使用 `ros2_baseline` 写出并复制轨迹，保留 `trajectory.tum`。仅在回放和 ROS 2 关停测试中设置本机发现范围。
- [ ] 更新 Launch 和查看器环境文案。重新运行两套 Python 测试，检查 `--help`、日志读取和失败退出。真实 SQLite3 / MCAP 插件验证留至第二阶段。提交 `Migrate bag conversion and DDS replay to Jazzy`。

### P1-06　验证独立核心与 Noetic

**输入与证据**　只用已提交版本创建快照。从开发包调用 [run_regression.py](../tools/run_regression.py)，输出放到 `RUN`。使用单任务编译，逐项检查磁盘余量。可复用同配置的独立构建目录，禁止覆盖已有验证结果。

- [ ] 确认 `Sophus_DIR` 已指向 P1-03 的构建目录。先验证模式 0。若使用 Noetic 前缀提供的 GTSAM，可加载该环境，检查 SDK 本身没有引入 catkin 或 ROS 消息依赖。

```bash
source /opt/ros/noetic/setup.bash
cmake -S "$PKG" -B "$RUN/core" -DLIVO_ATLAS_ROS_VERSION=0 \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DSophus_DIR="$Sophus_DIR" \
  -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF
python3 tools/run_regression.py --sdk-build "$RUN/core" --jobs 1 --output "$RUN/sdk"
```

- [ ] 确认 `livo_atlas_header_checks` 编译、CTest 非空且通过、安装后的 `tests/installed_consumer` 成功。为 Noetic 构建独立源码快照，避免 [run_baseline.py](../tools/run_baseline.py) 拒绝开发目录或误用另一份二进制。

```bash
SNAP="$RUN/noetic-ws"
mkdir -p "$SNAP/src/livo-atlas"
git rev-parse HEAD > "$RUN/revision.txt"
git archive HEAD | tar -x -C "$SNAP/src/livo-atlas"
(cd "$SNAP" && catkin_make --only-pkg-with-deps livo_atlas -j1 \
  -DLIVO_ATLAS_ROS_VERSION=1 -DCATKIN_ENABLE_TESTING=ON \
  -DCMAKE_BUILD_TYPE=Release -DSophus_DIR="$Sophus_DIR")
python3 tools/run_regression.py --ros-build "$SNAP/build" --jobs 1 --output "$RUN/noetic"
```

- [ ] 检查 `summary.json` 中实际执行的 CTest、GTest XML 和 `shutdown_process_*`。单列未注册的 ROS 传输测试。用下面的命令先做短回放，确认回环归档可检查，再逐个执行完整 bag，使用各自的输出目录。

```bash
python3 tools/run_regression.py --replay ros1 --output "$RUN/retail-smoke" \
  --loop-checker "$SNAP/build/livo-atlas/livo_atlas_check_loops" \
  --replay-args --workspace "$SNAP" --bag "$WS/Retail_Street.bag" \
  --duration 30 --rate 0.5 --loop-closure --global-output --stage-timing
```

- [ ] 用 `rosbag info` 分别读取 `Retail_Street.bag` 和 `CBD_Building_01.bag` 的实际时长，完整回放的 `--duration` 向上取整再加一秒。按数据集核对配置和话题。要求 `summary.json` 的回放阶段通过，`replay/summary.json` 记录正常关停和有效轨迹，`replay-inspection/report.yml` 的 `status` 为 `consistent`。磁盘不足时保留可用证据，明确记录未跑的部分。

### P1-07　整理交付材料

- [ ] 更新 `README.md`、`docs/{core-build,ros-builds,regression-tools,development,validation}.md` 的现行操作。列明 Jazzy 源码迁移与实机验证状态。记录 VSCode Remote SSH 工作目录和 `compile_commands.json` 的生成方式，不包含实际连接信息。
- [ ] 运行 `git grep -inE 'humble|p4_humble' -- CMakeLists.txt cmake package.xml src include launch scripts tools tests README.md`。另查 `docs/` 现行操作中的 `/opt/ros/humble` 和 `ros-humble-`。逐条区分拒绝旧版本的用例、历史日志样本和仍在生效的旧配置，保留真实历史报告。
- [ ] 执行 `git diff --check` 和 `git diff --cached --check`，核对改动路径。提交 `Document Noetic and Jazzy development workflows`。交付记录包含测试提交、工具链、每项结果、待验项和本地报告路径。

## 第二阶段 · 服务器验收清单

以下全部留待服务器写入获准后执行。使用与本地验证相同的源码提交，在 Ubuntu 24.04 上重新构建。

- [ ] 加载 Jazzy 和独立 Livox 工作区。在检查脚本确认依赖后，使用新工作区和显式 `Sophus_DIR` 构建。分别记录 GCC、CMake、GTSAM、glog、Sophus、PCL 和 OpenCV 版本。

```bash
colcon build --packages-select livo_atlas --cmake-args \
  -DLIVO_ATLAS_ROS_VERSION=2 -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DSophus_DIR="$Sophus_DIR"
source install/setup.bash
colcon test --packages-select livo_atlas --ctest-args --output-on-failure
colcon test-result --verbose
ros2 interface show livo_atlas/srv/SubmapQuery
```

- [ ] 确认 `ros2_measurement_conversions_test`、`ros2_session_test`、`ros2_node_test` 和关停用例实际通过。分别用 `-DLIVO_ATLAS_CONSUMER_ROS_VERSION=2` 在独立构建目录配置、编译、运行两个消息消费者的 CTest。重复 P1-06 的模式 0 验证，改用服务器的依赖前缀。
- [ ] 使用临时的 `backend.yaml` 副本，按[子地图目录与查询](geometry-submaps.md#ros-子地图目录与分块查询)启用关键帧、在线子地图、全局输出及 `global_output.submaps.enabled`。启动 `ros2 launch livo_atlas mapping_avia.launch.py use_sim_time:=true backend_config:="$BACKEND" output_directory:="$OUTPUT"`，其中 `BACKEND` 是副本路径，`OUTPUT` 是新结果目录。用带时钟的回放验证暂停、恢复和 TF。从 `/submap_list` 取实际 ID，查询 `/submap_query` 直至返回 `READY` 或报告具体失败。Ctrl+C 确认退出后再运行自动回放。
- [ ] 先用同一小段传感器数据分别验证 SQLite3 和 MCAP 目录。已有转换数据先核对 `conversion-summary.json` 与原始 bag、Livox 定义和消息计数。需要新转换时用 `tools/convert_ros1_bag.py` 的 `--livox-msg-dir` 指定官方消息目录。
- [ ] 对两份数据各运行一次全程 `tools/run_regression.py --replay ros2`，传入安装前缀下的 `bin/livo_atlas_check_loops`，在 `--replay-args` 后指定 `--bag`、`--executable`、`--duration`、`--rate 0.5 --loop-closure --global-output --stage-timing`。核对节点与观察者接收计数、载荷、轨迹、回环归档和优化版本。记录每份数据的实际覆盖，按设计第 5 节决定能否宣布 Jazzy 验收通过。
