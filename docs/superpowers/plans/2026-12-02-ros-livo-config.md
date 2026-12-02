# ROS 节点直接接收 LivoConfig

## 设计

两个 ROS 适配器都通过 `LoadLivoConfig(ParameterReader&)` 读取共享配置。各自公开 `ReadLivoConfig(node)`，直接返回 `livo_atlas::LivoConfig`。声明放在 `livo_atlas/ros1/livo_config.h` 和 `livo_atlas/ros2/livo_config.h`。各适配器继续负责自己的参数来源和话题名校验，Noetic 另外设置 IMU 可表示的时间范围。ROS2 原生的 `rclcpp::NodeOptions` 继续用于创建中间件节点。

`app::LivoNode` 按值接收配置，以 `config_` 保存。构造节点时在创建 SLAM 系统和输出目录之前校验 Gaussian 配置。节点配置类型、成员访问和参数读取使用同一份数据。

## 实施与验证

1. 删除两份单成员包装和应用别名，更新两个适配器、共用入口、节点构造与传感器订阅，迁移两端测试和构建清单。
2. 在 SDK 说明中记录头文件、函数名和字段访问的迁移方式。外部消费者更新源码后重新编译，并使用干净前缀检查实际安装。
3. 构建 Noetic 和 Humble 节点并运行现有参数读取、节点及启动退出测试。检查两个版本的外部 C++ 消费程序可从安装包链接新接口。
