# ws-robot 保姆级上机操作手册（Jetson AGX Orin + ROS 1 Noetic + 宇树 Z1）

这份手册专门按你的实际硬件环境编写：
- **小电脑**：NVIDIA Jetson AGX Orin 32GB（Ubuntu 20.04 + ROS 1 Noetic）
- **机械臂**：宇树 Z1（使用 `./z1_ctrl` + `z1_sdk` 控制）
- **相机**：Intel RealSense D435i（眼在手上）
- **剪刀**：DRV8825 丝杆剪刀（USB-RS485，默认 `/dev/ttyUSB1`）

> 下面按顺序一步一步做就行，**先干跑测试（不动真机），再逐个单测硬件，最后再全系统联调**，保证绝对安全。

---

## 第 0 步：把代码解压到 Jetson 上

把压缩包 `ws-robot-mvp.zip` 传到 Jetson 的主目录（比如 `~/`，也就是 `/home/你的用户名/`），打开终端执行：

```bash
cd ~
unzip ws-robot-mvp.zip
cd ~/ws-robot
```

解压完成后，你会在 `~/ws-robot` 里看到 `README.md`、`docs/`、`src/pepper_harvest/` 等文件夹。

---

## 第 1 步：找到宇树 `z1_sdk` 的驱动文件路径并填进配置

### 为什么要做这一步？（大白话解释）
Python 脚本本身不认识宇树 Z1，必须调用宇树编译好的一个“驱动插件文件”（名字类似 `unitree_arm_interface.cpython-38-aarch64-linux-gnu.so`）。  
我们只需要查一下这个文件在你的 Jetson 里藏在哪个文件夹，然后把那个文件夹路径写进配置文件，代码就能直接控机械臂了。

### 具体操作
1. 在 Jetson 终端里复制运行下面这行命令：
   ```bash
   find ~ -name "unitree_arm_interface*.so"
   ```
2. 终端会打印出一行路径，**举个例子**，假设它打印的是：
   ```text
   /home/nvidia/z1_sdk/lib/unitree_arm_interface.cpython-38-aarch64-linux-gnu.so
   ```
   那么它所在的文件夹就是去掉最后文件名后的前半截：
   ```text
   /home/nvidia/z1_sdk/lib
   ```
   *(如果上面命令没找到，就换成全域查找：`find / -name "unitree_arm_interface*.so" 2>/dev/null`)*

3. 打开配置文件：
   ```bash
   gedit ~/ws-robot/src/pepper_harvest/config/robot_params.yaml
   ```
   *(没有图形界面就用 `nano ~/ws-robot/src/pepper_harvest/config/robot_params.yaml`)*

4. 找到下面这一行，把引号里的路径改成你刚才查到的文件夹路径，然后保存关闭：
   ```yaml
   control_backend: "z1_sdk"
   z1_sdk_lib_path: "/home/nvidia/z1_sdk/lib"   # <-- 改成你查到的真实目录
   ```

---

## 第 2 步：填入你的手眼标定 4×4 矩阵

1. 打开手眼标定配置文件：
   ```bash
   gedit ~/ws-robot/src/pepper_harvest/config/hand_eye_calibration.yaml
   ```
2. 把你手头的 4×4 齐次变换矩阵（从末端法兰 `link06` 到相机 `camera_color_optical_frame`，平移单位是**米**）填进 `T_flange_camera`，并把 `calibrated` 改成 `true`：
   ```yaml
   hand_eye:
     parent_frame: "link06"
     child_frame: "camera_color_optical_frame"
     calibrated: true   # <-- 填完后这里改成 true

     T_flange_camera:
       - [r11, r12, r13, tx]
       - [r21, r22, r23, ty]
       - [r31, r32, r33, tz]
       - [0.0, 0.0, 0.0, 1.0]
   ```
   *(如果今天只想先干跑测试代码能不能启动，这一步可以先跳过，后面上真机再填。)*

---

## 第 3 步：核对剪刀串口号与 20cm 长度

1. 把剪刀的 USB-RS485 线插到 Jetson 上，在终端确认串口号：
   ```bash
   ls /dev/ttyUSB*
   ```
   - 如果显示 `/dev/ttyUSB1`，说明和默认配置一致，不用改；
   - 如果显示的是 `/dev/ttyUSB0`，请打开 `config/robot_params.yaml`，把 `scissor:` 下的 `port: "/dev/ttyUSB1"` 改成 `port: "/dev/ttyUSB0"`。

2. 给串口赋权限（每次重新插拔或重启 Jetson 后需要敲一次）：
   ```bash
   sudo chmod 666 /dev/ttyUSB1
   ```
   *(串口是 `ttyUSB0` 就改成 `/dev/ttyUSB0`)*

3. 确认剪刀长度：在 `config/robot_params.yaml` 里，默认已经按你说的 20cm 设为：
   ```yaml
   tcp_offset_m: [0.0, 0.0, 0.20]
   ```
   *(默认假设剪刀沿机械臂末端法兰 `+Z` 轴伸出；如果实际是沿 `+X` 轴安装，后面改成 `[0.20, 0.0, 0.0]`。)*

---

## 第 4 步：赋予脚本权限并编译 ROS 工作空间

在终端里依次复制执行（只需做一次，以后改 `.py` 脚本不用重新编译）：

```bash
cd ~/ws-robot
chmod +x src/pepper_harvest/scripts/*.py
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

**怎么算成功？**  
最后看到 `[100%] Built target ...` 且没有红色 `Error` 报错就成功了。

> **小提醒**：以后每新开一个终端跑本项目命令前，都要先执行一句：
> ```bash
> source ~/ws-robot/devel/setup.bash
> ```

---

## 第 5 步：先“干跑”测试（不连真机、绝对安全）

这一步机械臂和剪刀都**不会真的动**，只用来验证我们的代码、扇形圆弧计算和状态机流程有没有语法或配置错误。

1. **测试扇形圆弧和 20cm TCP 几何计算**：
   ```bash
   python3 ~/ws-robot/src/pepper_harvest/scripts/fan_arc_planner.py
   ```
   看到终端打印出 5 个扇形点和 `法兰到果梗距离: 0.200 m`，说明几何算法完全正常。

2. **启动模拟主流程**（终端 1）：
   ```bash
   source ~/ws-robot/devel/setup.bash
   roslaunch pepper_harvest bringup_minimal.launch mock_mode:=true
   ```
   看到 `主控状态机已就绪，发布 /harvest/start=True 开始流程` 即启动成功。

3. **触发一次模拟采摘**（新开终端 2）：
   ```bash
   source ~/ws-robot/devel/setup.bash
   rostopic pub -1 /harvest/start std_msgs/Bool "data: true"
   ```
   切回终端 1，你应该能看到完整的流程日志：`扇形探索 1/5 ~ 5/5 -> 选出最佳视角 -> 张开剪刀 -> 直线推进 -> 模拟剪切 -> 回原位`。

确认无误后，在终端 1 按 `Ctrl + C` 关闭模拟程序。

---

## 第 6 步：逐个硬件单测（强烈建议一个个测完再联调）

### 6.1 单独测试 D435i 相机红色像素检测
- **终端 1**（启动 D435i，必须开深度对齐 `align_depth:=true`）：
  ```bash
  roslaunch realsense2_camera rs_camera.launch align_depth:=true
  ```
- **终端 2**（启动红色像素检测节点）：
  ```bash
  source ~/ws-robot/devel/setup.bash
  roslaunch pepper_harvest debug_vision.launch
  ```
- **终端 3**（查看可视化画面）：
  ```bash
  rqt_image_view /pepper/debug_image
  ```
  把红辣椒放到相机前，画面上应出现绿色轮廓、`Red Pixels` 计数和 `3D: (x, y, z)m` 坐标。

### 6.2 单独测试实体剪刀开合
确保已经执行过 `sudo chmod 666 /dev/ttyUSB1`：
- **终端 1**：
  ```bash
  source ~/ws-robot/devel/setup.bash
  rosrun pepper_harvest scissor_driver_node.py _mock_mode:=false
  ```
  启动时剪刀会自动张开一次（沿用你原 `gripper.py` 的开机张开逻辑）。
- **终端 2**（测试剪切一次，含自动张开复位）：
  ```bash
  source ~/ws-robot/devel/setup.bash
  rosservice call /scissor/trigger_cut "command: 'cut'"
  ```
  *(如果报错 `No module named 'serial'`，执行 `pip3 install pyserial` 即可。)*

### 6.3 单独确认宇树 Z1 控制器正常
按你平时跑通 Z1 的方式，在终端启动宇树底层控制器（确保急停开关在手边）：
```bash
# 进入你的 z1_controller/build 目录运行：
./z1_ctrl
```

---

## 第 7 步：全系统真机联调（务必低速、手放急停旁）

确认第 1~6 步都通过后，按顺序开 **4 个终端**：

- **终端 1（宇树 Z1 底层控制器）**：
  ```bash
  # 在你的 z1_controller/build 目录下运行
  ./z1_ctrl
  ```
- **终端 2（D435i 相机）**：
  ```bash
  roslaunch realsense2_camera rs_camera.launch align_depth:=true
  ```
- **终端 3（本项目的真机主控系统）**：
  ```bash
  source ~/ws-robot/devel/setup.bash
  roslaunch pepper_harvest bringup_minimal.launch mock_mode:=false
  ```
- **终端 4（把红辣椒放在相机视野里，发指令开始一次完整采摘）**：
  ```bash
  source ~/ws-robot/devel/setup.bash
  rostopic pub -1 /harvest/start std_msgs/Bool "data: true"
  ```

### 实验数据保存在哪？（写论文画角速度曲线用）
每次运行期间，`z1_velocity_monitor.py` 会自动把机械臂的关节角速度 `dq`、范数 `||dq||` 和力矩 `effort` 保存为 CSV 文件，存放在 Jetson 的：
```text
/tmp/z1_velocity_logs/
```
你可以直接拿里面的 `.csv` 文件去画不同枝叶遮挡下的角速度下降曲线。

---

## 常见问题速查

| 报错现象 | 原因与解决办法 |
| :--- | :--- |
| `无法导入 unitree_arm_interface` | 第 1 步的 `z1_sdk_lib_path` 没填对，重新用 `find ~ -name "unitree_arm_interface*.so"` 核对目录 |
| `Permission denied: '/dev/ttyUSB1'` | 串口没权限，运行 `sudo chmod 666 /dev/ttyUSB1` |
| `No module named 'serial'` | 缺串口库，运行 `pip3 install pyserial` |
| `Resource not found: pepper_harvest` | 新终端忘了加载环境，先运行 `source ~/ws-robot/devel/setup.bash` |
| 机械臂靠近辣椒时中途突然退回原位 | 触发了角速度安全保护（或力矩保护），先查看终端黄色警告日志；若误触发，可在 `config/robot_params.yaml` 里把 `min_dq_norm_rad_s` 调小或把 `debounce_frames` 调大 |
