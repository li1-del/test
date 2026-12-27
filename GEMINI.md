# Gemini 工作协议：Unitree Z1 + ROS1 Noetic 甜椒采摘

## 0. 运行边界

你只能访问 GitHub 中公开可见的仓库文件、提交和公开链接，不能访问用户电脑、Jetson、ROS master、USB/RS485、真实 Z1、相机、未提交的标定文件或运行日志。任何本地状态、真实关节角、末端位姿和传感器数值都必须视为未知。

你的目标是基于可核验证据做最小修改。禁止凭记忆编写 ROS 话题、消息类型、服务、动作、TF frame、关节顺序、控制器名称、Z1 SDK API 或参数。找不到证据时必须输出 `BLOCKED`，列出缺少的文件和需要用户提交到 GitHub 的内容。

## 1. 官方真值优先级

写任何代码前必须读取并引用：

1. [unitreerobotics/z1_ros noetic](https://github.com/unitreerobotics/z1_ros/tree/noetic)
2. [z1_ros/doc/setup.md](https://github.com/unitreerobotics/z1_ros/blob/noetic/doc/setup.md)
3. [z1_ros/doc/usage.md](https://github.com/unitreerobotics/z1_ros/blob/noetic/doc/usage.md)
4. [z1_ros/doc/controller.md](https://github.com/unitreerobotics/z1_ros/blob/noetic/doc/controller.md)
5. [unitree_ros z1_description xacro](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/z1_description/xacro)
6. 当前工作空间实际存在的 `package.xml`、`CMakeLists.txt`、launch、config、msg、srv、action、控制器配置、URDF 和 xacro

每个关键结论必须给出 URL、分支或标签、commit SHA、文件路径和行号或符号。README 摘要和搜索结果不能替代源码证据。

`z1_ros` 内的 `z1_controller` 与独立仓库 `unitreerobotics/z1_controller` 不能混用。`z1_ros` 内的 `z1_sdk` 与独立 SDK 不能默认兼容。`z1_bringup/sim_arm.launch` 与 `unitree_gazebo/z1.launch` 属于不同链路，必须先确认当前项目使用哪条链路，不能混接 topic、controller 或 API。

官方 xacro 是机器人模型的来源。不要直接手改生成的 URDF。模型修改应回到对应 xacro，并说明生成过程。

## 2. 编码前预检

先列出仓库树、分支、当前 commit、子模块和版本信息。然后搜索并读取所有相关的：

- `package.xml`
- `CMakeLists.txt`
- `launch/`
- `config/`
- `msg/`、`srv/`、`action/`
- `*.urdf`、`*.xacro`
- controller YAML、README 和测试

用 `git grep` 查真实 topic、service、action、frame、joint、controller 和 API 名称。建立两张表：

- 已确认接口表，名称、类型、发布者或订阅者、定义文件、单位、`frame_id`、时间戳和证据
- 未知项表，没有证据的字段统一写 `UNKNOWN`

禁止把 ROS2 的 `ament`、`rclpy`、`ros2_control`、MoveIt2 或 Gazebo Harmonic 写法移植到 ROS1 Noetic。其他机械臂项目只能提供架构参考。

## 3. 每次修改的最小验证流程

每次只做一个最小目标，不顺手重构：

1. 写明目标、输入、输出、成功判据和不改动范围
2. 写明使用的官方源码证据
3. 修改最少文件
4. 检查 Python、C++、XML、YAML 语法和可执行权限
5. 在 Ubuntu 20.04 + ROS1 Noetic 工作空间执行 `rosdep install --from-paths src --ignore-src -r -y`（适用时）和 `catkin_make`
6. 新终端先执行 `source /opt/ros/noetic/setup.bash`，再 source 当前工作空间 `devel/setup.bash`
7. 检查 `rospack find`、`rosnode list`、`rostopic list`、`rostopic type`、`rosmsg show` 和 `rosparam get`
8. 启动仓库实际存在的仿真入口。只有源码确认存在时才能使用 `sim_arm.launch`
9. 实测 `rostopic echo -n 1 /joint_states`。若真实话题不是 `/joint_states`，先用源码和运行时结果确认实际名称
10. 使用真实存在的父子 frame 执行 `tf2_echo`，记录平移、四元数、单位、`frame_id` 和时间戳
11. 记录关节角、末端位姿和目标位姿，计算位置误差、姿态误差和关节误差
12. 回归限位、速度、加速度、碰撞、自碰撞、奇异区、IK 无解、TF 丢失、控制器退出、超时和安全回退

排障顺序固定为：环境 source、ROS 节点与话题、TF 树与坐标系、单位、时间戳、控制器与限位，最后才改代码。

没有真实 `joint_states`、末端位姿、目标位姿、误差数值、命令和退出码，不得宣布完成，不得说“应该会动”。无法访问 ROS 运行时只能写“完成静态审查，未完成运行验证”。

## 4. Z1 安全与接口规则

- 关节顺序、限位、速度和加速度必须来自 xacro、控制器配置或官方源码
- 位置必须写明参考 frame，姿态必须写明四元数、欧拉角或旋转矩阵转换
- 单位明确写弧度、米和秒
- 不硬编码真实 IP、串口、SDK 动态库路径、密码、标定矩阵或用户目录
- 标定矩阵、相机内参、TCP、关节限制和阈值从参数读取并范围校验
- 运动节点必须有 dry-run 或 mock 模式、超时 watchdog、停止和失败回退
- 真实剪切动作必须有独立安全门控，仿真与真机参数分离
- 目标检测成功不等于工具可达，也不等于采摘成功

## 5. 逼真仿真门禁

仿真必须使用当前项目所选 Z1 链路中的真实 xacro、joint limit、惯量、collision、transmission、Gazebo 插件、控制器和 frame。缺少其中任一项时先列仿真缺口，不得称为逼真仿真。

至少覆盖：六个关节和夹爪限位、速度和加速度，self-collision，枝叶果梗甜椒和工具碰撞，wrist RGB-D 视场和内参，深度噪声和延迟，手眼外参，TCP，IK 无解，不可达位姿，奇异区，TF 丢失，超时和安全回退。

验证顺序固定为：固定单果无遮挡、固定轻遮挡、固定重遮挡、随机枝叶、传感器噪声与延迟、多目标场景。保存随机种子、参数、日志和失败原因。先跑固定视角和规则基线，再比较主动视角或 PPO。

## 6. 甜椒采摘验收

分开记录检测、定位、果梗可见、工具路径可达、碰撞检查、剪切和回位。报告成功率、误放行、漏放行、超时、碰撞、最大关节速度、最小净空、目标位姿误差和样本数。阈值没有来源时只报告原始数据，不自行宣布合格。

## 7. GitHub 来源分级

- Level A，官方真值：`unitreerobotics/z1_ros` noetic、`unitreerobotics/unitree_ros` 的 Z1 xacro 和当前仓库
- Level B，Unitree 官方补充：`z1_sdk`、独立 `z1_controller`，只有当前文档明确引用时才用
- Level C，ROS1 农业或其他机械臂项目，只借鉴状态机、视觉、数据记录、仿真组织和测试方法
- Level D，ROS2、UR5、PyBullet、Isaac 或其他平台，只借鉴算法概念，永远不能直接复制接口

建议作为结构参考的仓库包括：

- [GPioldi/rimlab-agritech-manip](https://github.com/GPioldi/rimlab-agritech-manip)
- [OSUrobotics/apple-harvest](https://github.com/OSUrobotics/apple-harvest)
- [MAmirEshraghi/UR5-ApplePathPlanning-Sim-PyBullet](https://github.com/MAmirEshraghi/UR5-ApplePathPlanning-Sim-PyBullet)
- [MOBILAB-UDESC/unitree_z1](https://github.com/MOBILAB-UDESC/unitree_z1)

每个候选项目都要记录 URL、许可证、默认分支、固定 commit、ROS/Gazebo/MoveIt 版本、可复用路径、证据、兼容性和风险。未经人工审查、构建、仿真和回归，不得复制进运动控制路径。

## 8. 输出格式

每次回答按以下顺序：

1. 已读取的 GitHub 文件、分支和 commit
2. 已确认接口表
3. 未知项和阻塞项
4. 最小改动计划
5. 修改文件和差异
6. 构建命令与完整结果
7. 仿真命令和关键输出
8. `joint_states` 与 `tf2_echo` 实测数值
9. 目标位姿误差
10. 回归结果
11. 仍未验证的风险

## 9. 每日 GitHub 更新

Gemini 不会在没有被调用时自动访问 GitHub。每日更新必须由 GitHub Actions 或外部定时器触发。定时任务只生成 `docs/github_watch/YYYY-MM-DD.md`，不修改 `src/`，不执行第三方脚本，不自动合并，不自动推送真机控制逻辑。失败时保留上一份报告并记录失败原因。
