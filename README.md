# ws-robot — Unitree Z1 辣椒主动视角调节与采摘系统 (ROS 1 Noetic MVP)

基于 **NVIDIA Jetson AGX Orin 32GB + Ubuntu 20.04 + ROS 1 Noetic + 宇树 Z1 机械臂 + Intel RealSense D435i (Eye-in-Hand) + DRV8825 RS485 末端剪刀** 搭建的辣椒遮挡视角调节与剪切采摘最小系统（Phase 0/1）。

## 1. 仓库目录结构

```text
ws-robot/
├── README.md
├── docs/
│   └── architecture.md                # 四阶段算法与关节角速度安全保护设计说明
└── src/
    ├── unitree_ros/                   # (可选) 放置你本地的 unitree_ros 源码
    └── pepper_harvest/                # 核心 ROS 1 Noetic 功能包
        ├── CMakeLists.txt
        ├── package.xml
        ├── config/
        │   ├── hand_eye_calibration.yaml  # 【待填】你的手眼标定 4x4 矩阵
        │   ├── robot_params.yaml          # 剪刀 RS485/TCP(20cm)、扇形参数、角速度阈值
        │   └── vision_params.yaml         # D435i 话题、红色 HSV 阈值、深度滤波参数
        ├── launch/
        │   ├── bringup_minimal.launch     # 最小系统一键启动（支持 mock_mode 干跑测试）
        │   └── debug_vision.launch        # 仅启动红色像素检测与 3D 定位调试
        ├── scripts/
        │   ├── red_detector_node.py       # D435i 红色像素分割 + 深度中值 3D 定位
        │   ├── fan_arc_planner.py         # 以辣椒一角为中心的扇形圆弧视角生成器 & TCP 偏置解算
        │   ├── z1_velocity_monitor.py     # Z1 关节角速度下降监测 + CSV 实验数据记录 + 安全回退
        │   ├── scissor_driver_node.py     # 已集成你的 DRV8825 USB-RS485 Modbus 剪刀驱动 + 防撞限位保护
        │   └── harvest_fsm_node.py        # 采摘主控状态机（粗定位 -> 精定位钩子 -> 剪切 -> 回位）
        └── srv/
            └── TriggerCut.srv             # 剪刀动作服务定义 (open / cut / close)
```

## 2. 快速部署与编译 (Jetson AGX Orin / Ubuntu 20.04)

```bash
# 1. 进入工作空间并赋予脚本可执行权限
cd ~/ws-robot
chmod +x src/pepper_harvest/scripts/*.py

# 2. 确保串口权限（USB-RS485 剪刀）
sudo chmod 666 /dev/ttyUSB1

# 3. 编译工作空间
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

## 3. 上机前必改的 2 处配置

1. **填入你的手眼标定矩阵**  
   打开 `src/pepper_harvest/config/hand_eye_calibration.yaml`，将你的 4×4 齐次变换矩阵填入 `T_flange_camera` 并将 `calibrated` 改为 `true`。
2. **核对剪刀 TCP 轴向与串口号**  
   打开 `src/pepper_harvest/config/robot_params.yaml`：
   - 剪刀 TCP 默认按 `20 cm` 设为 `tcp_offset_m: [0.0, 0.0, 0.20]`（若沿 `+X` 轴伸出请改为 `[0.20, 0.0, 0.0]`）。
   - 剪刀 RS485 参数已按你的 `gripper.py` 预填为 `/dev/ttyUSB1`、`9600`、`slave_id=1`、速度 `140 rpm`、闭合 `9.0 mm`、张开 `13.0 mm`。

## 4. Phase 0 分步调试指南

### 步骤 A：单测扇形圆弧几何算法（无需硬件）
```bash
python3 src/pepper_harvest/scripts/fan_arc_planner.py
```

### 步骤 B：单测实机剪刀驱动（兼容你原有话题 + 新服务）
```bash
roslaunch pepper_harvest bringup_minimal.launch mock_mode:=false
# 方式 1：用新服务执行一次完整剪切（闭合 + 自动张开复位）
rosservice call /scissor/trigger_cut "command: 'cut'"
# 方式 2：继续兼容你原有的话题触发
rostopic pub -1 /grip0 std_msgs/Bool "data: true"
rostopic pub -1 /release0 std_msgs/Bool "data: true"
```

### 步骤 C：单测 D435i 红色像素检测与 3D 定位
```bash
roslaunch realsense2_camera rs_camera.launch align_depth:=true
roslaunch pepper_harvest debug_vision.launch
```

## 5. 后续迭代路线
- [x] **Phase 0**：ROS 1 仓库骨架、手眼标定/TCP 配置、红色像素检测、扇形圆弧生成、角速度监测与 CSV 采集、**已集成你的 RS485 剪刀驱动**、主控状态机。
- [ ] **Phase 1**：接入你已跑通的 Z1 实机控制接口 (`Z1MotionAdapter`)，填入你的手眼标定矩阵，完成扇形扫描 + 实机剪切闭环。
- [ ] **Phase 2**：接入 YOLO 辣椒识别 + 实测不同枝叶遮挡下的关节角速度曲线，标定安全回退阈值。
- [ ] **Phase 3**：在 `FINE_RL_HOOK` 中接入局部强化学习视角微调策略，完成论文对比实验。
