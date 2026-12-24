# 🌶️ ws-robot：宇树 Z1 辣椒遮挡主动视角调节与采摘系统（完整实验操作手册）

> **一句话看懂这个项目：**
>
> 本系统运行在 **NVIDIA Jetson AGX Orin 32GB（Ubuntu 20.04 + ROS 1 Noetic）** 上，控制 **宇树 Z1 机械臂 + 眼在手上 D435i 深度相机 + USB-RS485 剪刀**。
>
> 当辣椒被枝叶遮挡只露出一个红角时，机械臂自动抬臂、过滤远处背景、以辣椒红角为圆心沿 **5 个扇形圆弧视点** 平滑扫描，最终**自动回到并停留在红色像素最多的最佳视角**；并预留了后续 15 cm 剪刀果梗剪切与关节角速度防碰撞安全回退接口。

## 一、实验前必查清单（漏一项都可能导致实验失败！）

上电和敲命令之前，请逐条打勾核对：

### 1. 硬件接线与供电检查

* \[ \] **宇树 Z1 底座固定牢靠**，机械臂周围半径 **60 cm** 内清空水杯、电脑、杂物，防止扇形摆动撞击。

* \[ \] **急停开关放在手边随手能拍到的位置**。

* \[ \] **网线直连**：宇树 Z1 网线已直连 Jetson，且 Jetson 静态 IP 已设在 `192.168.123.x` 网段。打开终端测试网络是否通畅：

  ```
  ping -c 3 192.168.123.110
  
  ```

  **通过标准**：能收到 `64 bytes from 192.168.123.110` 回复，丢包率 `0%`。

* \[ \] **D435i 相机插在蓝色 USB 3.0 口**（插 USB 2.0 会导致深度对齐丢帧或无深度图）。

* \[ \] **剪刀电源已接通**，USB-RS485 转接线已插到 Jetson 上。

### 2. 辣椒现场摆放要求（摆错位置会直接报 `IK无解`！）

* \[ \] 把带枝叶的红辣椒摆在机械臂**正前方**：

  * 距离底座前方 **`x ≈ 0.30 ~ 0.50 m`**

  * 左右偏移 **`y ≈ -0.15 ~ +0.15 m`**

  * 高度 **`z ≈ 0.18 ~ 0.35 m`**

* \[ \] 辣椒后方 **60 cm 以内** 尽量不要放其他大块红色物体（60 cm 以外的红色背景程序已自动屏蔽）。

### 3. Python 与系统依赖检查（防 Conda 冲突！）

* \[ \] **确认 Python 版本是 3.8**（ROS 1 Noetic 和宇树 `unitree_arm_interface.cpython-38-*.so` 绑定的是 Python 3.8）：

  ```
  python3 --version
  
  ```

  *(如果你终端前面带着 `(yolov7)` 等 Conda 环境且后面报 `rospy` / `cv_bridge` / `.so` 导入错误，请先执行 `conda deactivate` 退回系统自带的 Python 3.8 再跑！)*

* \[ \] **确认必备库已安装**：

  ```
  pip3 install pyserial numpy pyyaml
  rospack find realsense2_camera
  
  ```

## 二、首次配置与编译（只需做一次，以后不用重复）

### 第 1 步：解压代码

把 `ws-robot-v2.zip` 放到 Jetson 主目录 `~/` 后解压：

```
cd ~
unzip -o ws-robot-v2.zip
cd ~/ws-robot

```

### 第 2 步：核对 3 个关键配置文件（缺一不可）

1. **核对 `z1_sdk` 驱动目录**：

   ```
   find ~ -name "unitree_arm_interface*.so"
   
   ```

   打开 `~/ws-robot/src/pepper_harvest/config/robot_params.yaml`，确认 `z1_sdk_lib_path` 是上面查到的**所在文件夹路径**（当前已按你的机器填好 `/home/mina/mina/z1_sdk/lib`）。

2. **核对手眼标定矩阵缩进**：
   打开 `~/ws-robot/src/pepper_harvest/config/hand_eye_calibration.yaml`，确认 `T_flange_camera:` 前面有 **2 个空格缩进**（对齐在 `hand_eye:` 下面），且 `calibrated: true`（v2 已帮你修好并填好真实矩阵）。

3. **核对剪刀串口并赋权限**（**每次重插 USB 或重启 Jetson 后必须重敲一次 `chmod`**）：

   ```
   ls /dev/ttyUSB*
   sudo chmod 666 /dev/ttyUSB0
   
   ```

   *(如果 `ls` 显示的是 `/dev/ttyUSB1`，请把 `config/robot_params.yaml` 里的 `scissor.port` 改成 `"/dev/ttyUSB1"`。)*

### 第 3 步：赋脚本权限并编译 ROS 空间

```
cd ~/ws-robot
chmod +x src/pepper_harvest/scripts/*.py
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash

```

**通过标准**：终端末尾出现 `[100%] Built target ...` 且无红色 `Error`。

> **重要提醒**：以后每新开一个终端，第一条命令都必须先运行：
>
> ```
> source ~/ws-robot/devel/setup.bash
> 
> ```

## 三、上真机前的 4 项“分步安全打卡”（强烈建议逐项过关）

> **不要跳过这一步直接全开！** 逐个确认每个部件正常，排错只需要 1 分钟。

### 打卡 1：验证扇形几何与 15 cm TCP 数学计算（不动真机）

```
python3 ~/ws-robot/src/pepper_harvest/scripts/fan_arc_planner.py

```

**看到什么算过关**：打印出 5 个扇形点，每个点都显示 `相机对准度=1.0000`，且最下面显示 `法兰到果梗距离: 0.150 m`。

### 打卡 2：单独验证 D435i 近景红辣椒检测（不动真机）

* **终端 A**（启动相机，必须带 `align_depth:=true`）：

  ```
  roslaunch realsense2_camera rs_camera.launch align_depth:=true
  
  ```

  *等看到 `RealSense Node Is Up!` 再开终端 B。*

* **终端 B**（启动红色检测节点）：

  ```
  source ~/ws-robot/devel/setup.bash
  roslaunch pepper_harvest debug_vision.launch
  
  ```

* **终端 C**（打开实时画面）：

  ```
  rqt_image_view /pepper/debug_image
  
  ```

**看到什么算过关**：

1. 画面上只用绿框框住了 **12\~60 cm 内的红辣椒**，远处红背景完全不框；

2. 左上角出现绿色文字 `3D(stable): (x, y, z)m` 且数值稳定不乱跳；

3. 手动遮挡一部分辣椒时，黄色 `Near Red Pixels` 数值明显变小，挪开后变大。

   *(测完按 `Ctrl + C` 关闭终端 B、C，终端 A 相机可以留着不关。)*

### 打卡 3：单独验证剪刀开合（不动机械臂）

确保已敲过 `sudo chmod 666 /dev/ttyUSB0`：

* **终端 B**：

  ```
  source ~/ws-robot/devel/setup.bash
  rosrun pepper_harvest scissor_driver_node.py _mock_mode:=false
  
  ```

  *启动瞬间剪刀会自动张开一次。*

* **终端 C**（测试剪切一次并自动张开复位）：

  ```
  source ~/ws-robot/devel/setup.bash
  rosservice call /scissor/trigger_cut "command: 'cut'"
  
  ```

**看到什么算过关**：剪刀顺畅闭合一次并自动张开，不卡死不撞限位。*(测完 `Ctrl + C` 关闭终端 B。)*

### 打卡 4：无硬件“干跑”完整状态机（不动真机）

* **终端 B**：

  ```
  source ~/ws-robot/devel/setup.bash
  roslaunch pepper_harvest bringup_minimal.launch mock_mode:=true
  
  ```

* **终端 C**：

  ```
  source ~/ws-robot/devel/setup.bash
  rostopic pub -1 /harvest/start std_msgs/Bool "data: true"
  
  ```

**看到什么算过关**：终端 B 打印出 5 个扇形点、汇总对比表、并提示 `已停留在最佳视角`。*(测完 `Ctrl + C` 关闭终端 B。)*

## 四、全系统真机实验标准流程（严格按 1 → 2 → 3 → 4 → 5 顺序！）

当前 `config/robot_params.yaml` 默认 `scan_only_mode: true`：**只做“抬臂展开 → 扇形扫描 5 个点 → 停留在红像素最多的最佳视角”，不会去剪**。

### 终端 1：启动宇树 Z1 底层控制器

```
# 进入你电脑里 z1_controller/build 目录，运行：
./z1_ctrl

```

**确认点**：无报错，等待连接。

### 终端 2：启动 D435i 相机

```
roslaunch realsense2_camera rs_camera.launch align_depth:=true

```

**确认点**：看到 `RealSense Node Is Up!`。

### 终端 3：启动本项目真机主控系统

```
source ~/ws-robot/devel/setup.bash
roslaunch pepper_harvest bringup_minimal.launch mock_mode:=false

```

**确认点（3 条日志全部看到才能往下走！）**：

1. `已成功加载 4x4 手眼标定矩阵 T_flange_camera`

2. `z1_sdk 后端已就绪，正在 100Hz 发布 /joint_states`

3. `主控状态机就绪 (scan_only_mode=True, mock_mode=False)`

### 终端 4：打开视觉监控画面（强烈建议开着看！）

```
rqt_image_view /pepper/debug_image

```

**确认点**：机械臂抬起前/后，画面里能看到红辣椒被绿框框住并显示 `3D(stable)`。

### 终端 5：触发一次完整扇形探索（⚠️ 手放急停开关旁！）

```
source ~/ws-robot/devel/setup.bash
rostopic pub -1 /harvest/start std_msgs/Bool "data: true"

```

### 正常运行时你会看到什么？

1. 若机械臂原本趴在零位，它会先自动平滑抬起到 `forward` 展开姿态；

2. 终端 3 打印 `锁定近景辣椒 3D 点: cam=... -> base=...`；

3. 依次对 5 个扇形角度（`-25° ~ +25°`）做 IK 预检，并用 `MoveJ` 顺畅走完所有可达点，每到一个点停顿 `0.5 s` 统计近景红像素数；

4. 走完后终端 3 打印一张 **5 角度红像素汇总对比表**（标出 `<-- 最佳视角`），机械臂自动回到并**稳稳停在红像素最多的视角**。

## 五、安全关机顺序 & 紧急处理（⚠️ 必读！）

### 正常实验结束关机顺序（千万不要带电悬空直接拔机械臂电源！）

1. 先在 **终端 3** 按 `Ctrl + C` —— 程序会自动调用 `backToStart()` 让机械臂安全缩回零位并停稳；

2. 等机械臂完全回到零位不动后，再依次关闭 **终端 4**（画面）、**终端 2**（相机）、**终端 1**（`./z1_ctrl`）；

3. 最后再关闭宇树 Z1 机械臂总电源。

### 万一运动异常怎么紧急停机？

* **第一时间直接拍硬件急停开关！**

* 若只是程序卡住或轨迹不对：在 **终端 3** 按 `Ctrl + C`；若仍未停下，直接在 **终端 1** 按 `Ctrl + C` 杀掉 `./z1_ctrl`。

## 六、论文实验数据导出 & 后续开启剪切

### 1. 关节角速度 / 力矩实验数据在哪？

每次运行期间，`z1_velocity_monitor.py` 会自动把 `timestamp, monitoring, dq_norm, max_abs_torque, retreat_triggered, dq_list, effort_list` 保存为 CSV，路径在：

```
/tmp/z1_velocity_logs/

```

你可以直接用 `ls /tmp/z1_velocity_logs/` 查看，把不同枝叶遮挡工况下的 CSV 拷出来画论文曲线。

### 2. 等扇形探索跑稳后，如何开启 15 cm 剪刀剪切？

打开 `~/ws-robot/src/pepper_harvest/config/robot_params.yaml`：

* 把 `scan_only_mode: true` 改为 `scan_only_mode: false`；

* 按你实测的“辣椒顶部到果梗高度”调整 `stem_offset_z_m`（默认 `0.04` 米 = 4 cm）；

* 再次按第四节流程启动即可。

## 七、常见报错 10 秒速查表

| 现象 / 报错 | 原因 | 解决办法 | 
| ----- | ----- | ----- | 
| `ping 192.168.123.110` 不通 | 网线没插好或 Jetson 静态 IP 不在 `192.168.123.x` | 检查网线与 Ubuntu 网络设置，设静态 IP 如 `192.168.123.51/24` | 
| `无法导入 unitree_arm_interface` | `z1_sdk_lib_path` 填错，或 Conda Python 不是 3.8 | 跑 `find ~ -name "unitree_arm_interface*.so"` 核对目录；若在 Conda 下先 `conda deactivate` | 
| 所有扇形点都提示 `IK无解` | 辣椒摆得太远（> 0.55 m）或太近/太低 | 把辣椒摆到机械臂正前方 `x=0.30~0.48 m, z=0.18~0.32 m`；确认 `unfold_before_scan: true` | 
| 提示 `1.0s 内未检测到近景有效红色像素` | 辣椒离相机超过 `0.60 m` 或没在画面内 | 把辣椒靠近到 `20~50 cm` 内，或开 `rqt_image_view /pepper/debug_image` 调整 `vision_params.yaml` 里的 `max_depth_m` | 
| `Permission denied: /dev/ttyUSB0` | 串口没给权限 | 运行 `sudo chmod 666 /dev/ttyUSB0` | 
| `Resource not found: pepper_harvest` | 新终端忘了 `source` | 运行 `source ~/ws-robot/devel/setup.bash` | 
| 推进时突然触发安全回退 | 遇到枝叶阻力掉速（或阈值偏敏感） | 查看终端 3 黄色日志；若无遮挡误触发，适当调小 `min_dq_norm_rad_s` 或调大 `debounce_frames` | 
