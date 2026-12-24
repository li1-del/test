# 🌶️ ws-robot (v3)：宇树 Z1 辣椒遮挡主动视角调节与采摘系统（零基础保姆级实验手册）

> **一句话看懂这个项目：**
> 本系统运行在 **NVIDIA Jetson AGX Orin 32GB（Ubuntu 20.04 + ROS 1 Noetic）** 上，控制 **宇树 Z1 机械臂 + 眼在手上 D435i 深度相机 + USB-RS485 剪刀**。
>
> 当红辣椒被枝叶遮挡只露出一个红角时，系统会：
> 1. **自动抬臂**避开零位奇异姿态；
> 2. **屏蔽远处红色背景**，用 4 层抗跳变滤波稳稳锁定近景辣椒 3D 坐标；
> 3. **动臂前先做全路径 20 点安全体检**，再用宇树 `JOINTCTRL` 五次多项式 S 曲线平滑走完 **5 个扇形圆弧视点**；
> 4. **自动回到并停留在红色像素最多的最佳视角**（当前默认 `scan_only_mode: true`，不剪切）；后续一键开启 15 cm 剪刀果梗剪切与关节角速度防碰撞安全回退。

---

## 一、上电前必查清单（漏一项都可能导致实验失败！）

敲任何命令之前，先花 2 分钟逐条打勾：

### 1. 硬件接线与安全检查
- [ ] **机械臂底座锁紧**：宇树 Z1 底座固定牢靠，周围半径 **60 cm** 内清空水杯、电脑、杂物。
- [ ] **急停开关放手边**：确保随时一巴掌能拍到。
- [ ] **网线直连并能 ping 通**：宇树 Z1 网线直连 Jetson，Jetson 静态 IP 在 `192.168.123.x` 网段。开一个终端敲：
  ```bash
  ping -c 3 192.168.123.110
  ```
  **过关标准**：看到 `64 bytes from 192.168.123.110`，`0% packet loss`。
- [ ] **D435i 必须插蓝色 USB 3.0 口**（插 USB 2.0 会丢深度图）。
- [ ] **剪刀电源与串口**（仅测试扇形扫描时可不插剪刀，v3 会自动待机不报错；要测剪刀时请接好供电和 USB-RS485 线）。
- [ ] **（建议核对）`z1_controller` 负载参数**：如果相机 + 支架 + 剪刀总重超过 500 g，建议检查 `z1_controller/config/config.xml` 中是否填过末端负载，避免悬停时轻微下垂。

### 2. 辣椒现场摆放要求（摆错位置会直接报 `IK无解`！）
- [ ] 把带枝叶的红辣椒摆在机械臂**正前方**：
  - 前后距离底座 **`x ≈ 0.30 ~ 0.50 m`**
  - 左右偏移 **`y ≈ -0.15 ~ +0.15 m`**
  - 离桌面高度 **`z ≈ 0.18 ~ 0.35 m`**
- [ ] 辣椒后方 **60 cm 以内** 尽量不要放其他大块红色物体（60 cm 以外的红背景程序会自动屏蔽）。

### 3. Python 环境检查（防 Conda 冲突！）
- [ ] 打开终端敲：
  ```bash
  python3 --version
  ```
  **过关标准**：显示 `Python 3.8.x`。
  *(如果终端最前面带着 `(yolov7)` 等 Conda 环境，且后面报 `rospy` / `cv_bridge` / `unitree_arm_interface` 找不到，请先敲 `conda deactivate` 退回系统自带 Python 3.8！)*
- [ ] 确认必备库已装好：
  ```bash
  pip3 install pyserial numpy pyyaml
  rospack find realsense2_camera
  ```

---

## 二、首次解压、核对配置与编译（只需做一次）

### 第 1 步：把 `ws-robot-v3.zip` 解压到主目录
```bash
cd ~
unzip -o ws-robot-v3.zip
cd ~/ws-robot
```

### 第 2 步：核对 3 个关键配置
1. **核对宇树 `z1_sdk` 路径**：
   ```bash
   find ~ -name "unitree_arm_interface*.so"
   ```
   打开 `~/ws-robot/src/pepper_harvest/config/robot_params.yaml`，确认 `z1_sdk_lib_path` 是上面查到的**文件夹路径**（已默认按你机器填好 `/home/mina/mina/z1_sdk/lib`）。
2. **核对手眼标定矩阵**：
   打开 `~/ws-robot/src/pepper_harvest/config/hand_eye_calibration.yaml`，确认 `calibrated: true`，且 `T_flange_camera:` 前面有 **2 个空格缩进**（v3 已修好并填好你的真实标定矩阵）。
3. **（若插了剪刀）给串口赋权限**（每次重插 USB 或重启 Jetson 后要重敲一次）：
   ```bash
   ls /dev/ttyUSB*
   sudo chmod 666 /dev/ttyUSB0
   ```
   *(若显示 `/dev/ttyUSB1`，把 `robot_params.yaml` 里的 `scissor.port` 改成 `"/dev/ttyUSB1"`。)*

### 第 3 步：赋脚本执行权限并编译
```bash
cd ~/ws-robot
chmod +x src/pepper_harvest/scripts/*.py
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```
**过关标准**：最后出现 `[100%] Built target ...` 且没有红色 `Error`。

> **⚠️ 黄金法则（切记！）**：以后每新开一个终端，**第一条命令**必须先敲：
> ```bash
> source ~/ws-robot/devel/setup.bash
> ```

---

## 三、上真机前的 5 项“分步安全打卡”（逐项过关，绝不盲目动真机！）

> **严格按 1 → 2 → 3 → 4 → 5 顺序做！** 前 5 关全部**不会移动机械臂**，每关 1 分钟，彻底把隐患消灭在动臂之前。

### 打卡 1：验证扇形几何与 15 cm 剪刀偏置数学计算（不动真机）
```bash
python3 ~/ws-robot/src/pepper_harvest/scripts/fan_arc_planner.py
```
**过关标准**：终端打印 5 个扇形点，每个点都显示 `相机对准度=1.0000`，最后一行显示 `法兰到果梗距离: 0.150 m`。

---

### 打卡 2：验证 D435i 近景红辣椒检测与 `3D(stable)` 稳定不乱跳（不动真机）
依次开 3 个终端：

- **终端 A**（启动相机，**必须带** `align_depth:=true`）：
  ```bash
  roslaunch realsense2_camera rs_camera.launch align_depth:=true
  ```
  *等终端出现 `RealSense Node Is Up!` 再开终端 B。*

- **终端 B**（启动 v3 抗跳变红辣椒检测节点）：
  ```bash
  source ~/ws-robot/devel/setup.bash
  roslaunch pepper_harvest debug_vision.launch
  ```

- **终端 C**（打开实时监控画面）：
  ```bash
  rqt_image_view /pepper/debug_image
  ```

**过关标准（3 条全满足）**：
1. 画面上只用绿框框住了 **12~60 cm 内的近景红辣椒**，远处红背景完全不框；
2. 刚对准辣椒时左上角短暂出现黄色 `3D(locking 1/5)...`，约 0.2 秒后变为绿色 **`3D(stable): (x, y, z)m`**，且小数点后数值**稳住不乱跳**；
3. 用手遮挡一部分红辣椒时，黄色 `Near Red Pixels` 数值明显变小，手拿开立刻恢复变大。

*(测完先**不要关终端 A 和 B**，如果你紧接着要做打卡 5，留着直接用！只关终端 C 即可。)*

---

### 打卡 3：单独验证剪刀开合（不动机械臂；纯测扇形扫描时可跳过）
先确保已敲过 `sudo chmod 666 /dev/ttyUSB0`：

- **新终端 1**（启动剪刀驱动，启动瞬间剪刀会自动张开一次）：
  ```bash
  source ~/ws-robot/devel/setup.bash
  rosrun pepper_harvest scissor_driver_node.py _mock_mode:=false
  ```
- **新终端 2**（发一次剪切指令，测试“闭合剪切 → 自动张开复位”）：
  ```bash
  source ~/ws-robot/devel/setup.bash
  rosservice call /scissor/trigger_cut "command: 'cut'"
  ```
**过关标准**：剪刀顺畅闭合一次并自动张开，不卡死不撞限位。*(测完按 `Ctrl + C` 关闭新终端 1。)*

---

### 打卡 4：无硬件“干跑”整套状态机（不动真机）
- **新终端 1**：
  ```bash
  source ~/ws-robot/devel/setup.bash
  roslaunch pepper_harvest bringup_minimal.launch mock_mode:=true
  ```
- **新终端 2**：
  ```bash
  source ~/ws-robot/devel/setup.bash
  rostopic pub -1 /harvest/start std_msgs/Bool "data: true"
  ```
**过关标准**：新终端 1 依次打印“扇形全弧段离线预检 → 5 个扇形点模拟扫描 → 汇总对比表 → 已停留在最佳视角”。*(测完按 `Ctrl + C` 关闭新终端 1。)*

---

### ⭐ 打卡 5（新增最关键一关！）：真机数据“只读安全体检”（绝不动机械臂！）

> **这一步干什么？**
> 用**真实机械臂的当前关节角** + **真实相机看到的辣椒 3D 坐标**，在电脑里提前把 5 个扇形点和中间 20 个路径点全部算一遍，提前告诉你每个点是 `PASS`（能安全走通）还是 `FAIL`（会撞限位/进奇异区），**机械臂一毫米都不会动！**

按下面 4 个终端操作（如果打卡 2 的终端 A、B 还开着，直接从终端 3 开始）：

- **终端 1**（启动宇树 Z1 底层控制器，开着别动）：
  ```bash
  # 进入你电脑里 z1_controller/build 目录
  ./z1_ctrl
  ```
- **终端 2**（启动 D435i 相机，如果已开可跳过）：
  ```bash
  roslaunch realsense2_camera rs_camera.launch align_depth:=true
  ```
- **终端 3**（启动视觉检测，如果已开可跳过；确认辣椒在画面中已出绿色 `3D(stable)`）：
  ```bash
  source ~/ws-robot/devel/setup.bash
  roslaunch pepper_harvest debug_vision.launch
  ```
- **终端 4**（运行只读安全体检脚本）：
  ```bash
  source ~/ws-robot/devel/setup.bash
  rosrun pepper_harvest check_fan_arc_ik.py
  ```
  *(小技巧：如果还没摆相机，也可以手动输入假定辣椒基坐标做纯算法验算：`rosrun pepper_harvest check_fan_arc_ik.py --pepper-base 0.38 0.175 0.166`)*

**过关标准**：终端 4 打印出类似下面的体检表：
```text
---------------- 扇形 5 点链式全路径体检表 ----------------
  点 1 (角 -25.0°) | pos=[...] | PASS (连续分支, dq=0.31rad)
  点 2 (角 -12.5°) | pos=[...] | PASS (连续分支, dq=0.18rad)
  点 3 (角  +0.0°) | pos=[...] | PASS (连续分支, dq=0.15rad)
  点 4 (角 +12.5°) | pos=[...] | PASS (连续分支, dq=0.17rad)
  点 5 (角 +25.0°) | pos=[...] | PASS (连续分支, dq=0.19rad)

体检结论: 5/5 个扇形点全路径通过校验。
```
- **至少 3~5 个点显示 `PASS`**：说明当前辣椒摆放位置和手眼/运动学全部正常，可以进入第四节上真机！
- **如果全部或大部分显示 `FAIL`**：**千万不要急着上真机**！看后面括号里的中文原因（如“触碰 J2 限位”或“IK无解”），微调一下辣椒摆放的前后/高度，再敲一次 `check_fan_arc_ik.py` 直到通过。
- *(体检通过后，按 `Ctrl + C` 关闭**终端 3** `debug_vision.launch`，因为第四节的主启动文件会自动拉起视觉节点；**终端 1** 和 **终端 2** 可以留着不关。)*

---

## 四、全系统真机实验标准流程（严格按 1 → 2 → 3 → 4 → 5 顺序！）

当前 `config/robot_params.yaml` 默认：
- `scan_only_mode: true`：**只跑完“自动抬臂 → 5 点扇形平滑扫描 → 停留在红像素最多的最佳视角”，绝不执行剪切。**
- `z1_traj_mode: "jointctrl"`：**使用 v3 连续分支 IK + 全路径 20 点校验 + 五次多项式 S 曲线追踪，启停零抖动。**

### 终端 1：启动宇树 Z1 底层控制器（如已开则跳过）
```bash
# 进入 z1_controller/build 目录
./z1_ctrl
```
**确认点**：无报错，等待连接。

### 终端 2：启动 D435i 相机（如已开则跳过）
```bash
roslaunch realsense2_camera rs_camera.launch align_depth:=true
```
**确认点**：看到 `RealSense Node Is Up!`。

### 终端 3：启动 v3 真机主控系统
```bash
source ~/ws-robot/devel/setup.bash
roslaunch pepper_harvest bringup_minimal.launch mock_mode:=false
```
**确认点（必须看到这 3 句话才能往下走！）**：
1. `已成功加载 4x4 手眼标定矩阵 T_flange_camera`
2. `z1_sdk 后端已就绪 (traj_mode=jointctrl, ...)，正在 100Hz 发布 /joint_states`
3. `v3 主控状态机就绪 (scan_only_mode=True, mock_mode=False, traj_mode=jointctrl)`

*(注：如果没插剪刀，终端 3 会出现一条黄色提醒“当前为 scan_only_mode，串口暂不可用，自动切为待机模式”，属于正常保护，不影响扇形扫描。)*

### 终端 4：打开视觉监控画面（强烈建议全程开着看！）
```bash
rqt_image_view /pepper/debug_image
```
**确认点**：能看到红辣椒被绿框框住，左上角稳定显示绿色 `3D(stable)`。

### 终端 5：发启动指令，开始扇形主动探索（⚠️ 手放急停开关旁！）
```bash
source ~/ws-robot/devel/setup.bash
rostopic pub -1 /harvest/start std_msgs/Bool "data: true"
```

### 正常运行时你会看到的 5 个画面/日志：
1. 若机械臂原本趴在零位，它会先自动平滑抬起到 `forward` 展开姿态；
2. 终端 3 打印 `锁定近景辣椒 3D 点: cam=... -> base=...`；
3. 动臂前先打印 **“扇形全弧段离线预检”**（5 个点逐个显示 `OK(连续分支, 全路径20点通过)`）；
4. 机械臂沿五次多项式 S 曲线极其平顺地依次走完所有通过预检的扇形点，每到一个点稳停 `0.5 s` 统计近景红像素中位数；
5. 走完后终端 3 打印 **5 角度红像素汇总对比表**（标出 `<-- 最佳视角`），机械臂重新校验回程路径，平滑回到并**稳稳停在红像素最多的最佳视角**！

---

## 五、安全关机顺序 & 紧急停机（⚠️ 必读！）

### 正常实验结束关机顺序（千万不要机械臂悬在半空时直接拔电源！）
1. 先在 **终端 3** 按 `Ctrl + C` —— 程序会自动调用 `backToStart()` 让机械臂安全缩回零位停稳；
2. 等机械臂完全回到零位不动后，再依次按 `Ctrl + C` 关闭 **终端 4**（画面）、**终端 2**（相机）、**终端 1**（`./z1_ctrl`）；
3. 最后再关宇树 Z1 机械臂总电源。

### 万一运动异常怎么紧急停机？
- **第一时间直接拍硬件急停开关！**
- 若只是想中断软件：先在 **终端 3** 按 `Ctrl + C`；若仍未停下，直接在 **终端 1** 按 `Ctrl + C` 杀掉 `./z1_ctrl`。

---

## 六、论文实验数据导出 & 后续开启 15 cm 剪刀剪切

### 1. 关节角速度 / 力矩实验数据在哪？
每次运行期间，`z1_velocity_monitor.py` 会自动记录 CSV 到：
```bash
ls /tmp/z1_velocity_logs/
```
包含 `timestamp, monitoring, dq_norm, max_abs_torque, retreat_triggered, dq_list, effort_list`，直接拷出即可画不同枝叶遮挡等级的对比曲线。

### 2. 等扇形探索跑稳后，如何开启剪切？
打开 `~/ws-robot/src/pepper_harvest/config/robot_params.yaml`：
- 把 `scan_only_mode: true` 改成 `scan_only_mode: false`；
- 按你实测的“辣椒顶部到果梗高度”调整 `stem_offset_z_m`（默认 `0.04` 米 = 4 cm）；
- 接好剪刀并执行 `sudo chmod 666 /dev/ttyUSB0`，再按第四节流程启动即可。

---

## 七、常见报错 10 秒速查表

| 现象 / 报错 | 原因 | 解决办法 |
| :--- | :--- | :--- |
| `ping 192.168.123.110` 不通 | 网线松动或 Jetson IP 不在 `192.168.123.x` | 检查网线，设置 Jetson 有线静态 IP 如 `192.168.123.51/24` |
| `无法导入 unitree_arm_interface` | `z1_sdk_lib_path` 填错或 Conda Python 版本不对 | 跑 `find ~ -name "unitree_arm_interface*.so"` 核对路径；在 Conda 下先敲 `conda deactivate` |
| 画面一直显示黄色 `3D(locking N/5)...` 不变绿 | 辣椒深度边缘抖动太大或离相机太近（< 12 cm）/ 太远（> 60 cm） | 把辣椒摆在相机前方 `20~50 cm`，避开强反光；必要时把 `vision_params.yaml` 的 `max_jump_m` 从 `0.06` 放宽到 `0.09` |
| 体检报 `FAIL: 路径点触碰 Jx 限位` 或 `IK无解` | 辣椒摆太远/太低，或扇形张角偏大 | 把辣椒摆到 `x=0.30~0.48 m, z=0.18~0.32 m`；或把 `robot_params.yaml` 的 `angle_span_deg` 从 `50.0` 缩小到 `36.0` |
| 体检报 `FAIL: 进入 J1/J5 共轴奇异区` | 视点离机械臂底座正上方太近（`x^2+y^2 < 0.1^2`） | 把辣椒往前挪 5~10 cm，或把 `fan_arc.max_radius_m` 略微调小 |
| 想对比测试宇树自带 `MoveJ` | 调试对比需要 | 把 `robot_params.yaml` 的 `z1_traj_mode` 从 `"jointctrl"` 改为 `"movej"` 重启即可 |
| 悬停时末端轻微下垂 | 相机 + 剪刀偏重且 `z1_controller` 未配负载 | 在 `z1_controller/config/config.xml` 填写末端负载重量与质心 |
| `Resource not found: pepper_harvest` | 新终端忘了 `source` | 敲 `source ~/ws-robot/devel/setup.bash` |
