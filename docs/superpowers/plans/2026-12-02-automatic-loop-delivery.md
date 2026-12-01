# 自动回环交付实施计划

基线为 `84c5189`。[设计方案](../specs/2026-12-02-automatic-loop-delivery-design.md)

1. [x] 移除两个手动接口和三个安装头。位姿图按会话配置初始化回环，通过工作队列自动交付所有查询结果。清理 `LivoSystem` 的手动提交权、外部后端指针和双重关闭流程。
2. [x] 将位姿图集成测试、Gaussian 接受优化位姿的测试和安装消费者迁至自动路径。覆盖最后一帧后的事件交付、无观察者、检测模式、异常、队列上限与关闭。仅在私有测试边界注入故障或阻塞。
3. [x] 对照 SDK 和 ROS 使用说明，更新迁移方式与同名 CMake 目标。确认干净安装中不再出现两个类和相关旧入口；独立回环计算仍可链接使用。
4. [x] 构建并测试无 ROS SDK、Noetic 和 Humble 节点。在 Noetic 中开启回环及位姿图，回放完整 Retail_Street 数据集并独立检查归档。记录结果后本地提交。

## 验收记录

| 环境 | 实测结果 |
| --- | --- |
| 无 ROS 的 Release SDK | 全部 82 项 CTest 通过，其中 896 个 GoogleTest 用例通过。五个外部工程的六个程序通过。新安装没有旧会话和 worker 的三个头文件，共享库没有旧类的导出符号。 |
| ROS1 Noetic | 20 组相关 CTest 共 218 个用例通过，节点 rostest 的 42 个用例通过。23 个位姿图集成用例重复 5 轮通过。停止输入后由回环唤醒系统、在 Finish 前收到优化位姿的用例重复 30 轮通过。 |
| ROS2 Humble | 节点与消息类型支持构建通过。含节点、空闲唤醒、位姿图和 Gaussian 结果交付的 21 组 CTest 共 268 个用例通过。 |

在 Noetic 中同时开启回环检测和位姿图优化，以 0.8 倍速回放完整的 `Retail_Street.bag`（约 135.47 秒）。节点收到 27,447 条 IMU、1,355 帧点云和 1,355 帧图像，正常结束。归档包含 172 个关键帧，13 次回环查询全部完成。与 `84c5189` 的完整回放逐项对比，查询 9、11 接纳，其余 11 次拒绝。两次回放最终提交版本均为 2。`livo_atlas_check_loops` 报告 `consistent`，待提交列表为空。

本机测试日志、轨迹和查询记录位于工作区 `validation/automatic-loop-delivery/`。回环摘要在 `retail-full/archive-metadata/loop_closure/summary.yml`，独立检查报告在 `retail-full-inspect/report.yml`。回放生成的逐帧图像和点云已清理。
