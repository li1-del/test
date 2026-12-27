# 宇树 Z1 辣椒遮挡主动视角调节与采摘系统（ws-robot v5.0.2 保姆级操作手册）

> **适用环境**：NVIDIA Jetson AGX Orin 32GB（Ubuntu 20.04 + ROS 1 Noetic）+ 宇树 Z1 机械臂（履带车不锈钢顶板）+ Intel RealSense D435i（手眼安装）+ 19 cm DRV8825 USB-RS485 电动剪刀。
>
> **本版核心目标**：**不垫凳子直接放地上**也能一次看全整棵辣椒树、展开后自动止抖、扇形扫描自动**正视辣椒不再仰视**、剪刀连续剪切不再丢 Modbus 应答、且每次实验自动留存现场黑匣子！

## 一、先看懂坐标系与摆放（像小学生拿卷尺一样照做即可）

### 1.1 宇树 Z1 基坐标系 `link00` 到底是怎么规定的？

以后终端里所有打印出来的 `[X, Y, Z]` 坐标，**全部统一以 `link00` 为基准**，规定如下：

| 坐标元素 | 物理位置与正方向（站在机械臂正后方，面向辣椒树看） | 实测换算关系 | 
| ----- | ----- | ----- | 
| **原点 `(0, 0, 0)`** | **宇树 Z1 底座圆盘的正中心**，高度贴合在**履带车不锈钢顶板表面** | 实测离实验室地面 **`33.5 cm`** | 
| **`+X` 轴（前）** | 沿机械臂**正前方水平指向辣椒树**的方向（往前越大，往后为负） | 树干摆在 `+X = 105 cm` | 
| **`+Y` 轴（左）** | 面向辣椒树时，**左手边为正 `+Y`**，右手边为负 `-Y` | 辣椒树居中即 `Y ≈ 0 cm` | 
| **`+Z` 轴（上）** | **竖直向上**指天花板 | **某点离地高度 = `33.5 cm + Z`** | 

> **举个例子**：终端打印法兰在 `[+26.0, 0.0, +24.5] cm`，意思就是：
>
> 法兰盘中心位于 Z1 底座中心 **正前方 26.0 cm**、**左右居中 0 cm**、**高于不锈钢顶板 24.5 cm**（也就是离地面 `33.5 + 24.5 = 58.0 cm`）。

### 1.2 辣椒树怎么摆？（不垫凳子，直接放地面！）

请拿卷尺按下面 3 步把辣椒树摆好（可在地面贴一条胶带做标记，以后每次直接对准放）：

1. **去掉凳子和花盆垫高物**：把辣椒树直接放在实验室地面上（此时红辣椒离地 **`50 ~ 80 cm`**）。

2. **量出黄金距离 `105 cm`（允许范围 `100 ~ 108 cm`）**：

   * 卷尺 0 刻度对齐 **Z1 底座中心正下方地面**（或从不锈钢顶板中心垂直到地面的投影点）；

   * 沿机械臂正前方 **`+X`** 方向拉直卷尺，把**辣椒树干中心**摆在 **`105 cm`** 处，左右尽量对准机械臂正前方（`Y ≈ 0`）。

3. **肉眼安全复核（最重要！）**：

   * 辣椒树半径约 `50 cm`，树干摆 `105 cm` 时，**最外层树叶尖**距离 Z1 底座中心约 **`55 cm`**；

   * 机械臂到达 `overview` 全景观测位姿后，**19 cm 剪刀尖**位于 `+X = 45.0 cm`，距离最外层树叶还有 **`+10.0 cm`** 安全净空，距离最深处红辣椒（`+X ≈ 75 cm`）还有 **`+30.0 cm`**（大于你要求的 `25 cm`），**既不会插进树枝，又不会离树太远！**

> **为什么不能摆太近或太远？**
>
> * 树干 `< 95 cm`：展开过渡位姿 `forward`（剪刀尖到 `55.9 cm`）或扇形扫描时，剪刀容易蹭到最外层枝叶。
>
> * 树干 `> 115 cm`：后期采摘最深处高位辣椒时，所需臂展超过宇树 Z1 最大安全臂展（`74 cm`），会报 IK 无解。

### 1.3 两步安全展开位姿一览（程序每次动臂前也会在终端自动播报）

| 步骤 | 动作名称 | 法兰 `link00` 坐标 (cm) | 离地高度 (cm) | 19cm 剪刀尖 `X` (cm) | 作用说明 | 
| ----- | ----- | ----- | ----- | ----- | ----- | 
| **步骤 1/2** | `labelRun("forward")` | `[+36.9, +0.1, +41.6]` | `75.1` | `+55.9` | 宇树官方安全过渡态，先脱离折叠零位奇异区 | 
| **步骤 2/2** | `overview` 全景观测态 | `[+26.0, +0.0, +24.5]` | `58.0` | `+45.0` | 相机位于离地 `65.4 cm`（正对 `50~80 cm` 辣椒带正中），一次看全整棵树 | 
| **止抖等待** | 强制静置 **`2.5 秒`** | 保持不动 | 保持不动 | 保持不动 | 彻底消除展开后的机械臂与相机晃动，再锁目标 3D 坐标 | 

## 二、v5.0 相比上一版改了什么？（全局核对清单）

1. **剪刀驱动升级至 `v4.4`（彻底根治剪切后二次张开丢 Modbus 应答 `RX=空`）**：

   * 改为**串口常开长连接**，不再在每次动作后关闭重开 `/dev/ttyUSB0`（消除 CH340 DTR/RTS 电平毛刺）；

   * 新增 **3 次自动退避重试 + 1 次受控重连自愈**，以及闭合剪切后 **`0.45s` 换向缓冲**，再也不会因为一帧偶发干扰就报错中断。

2. **手眼外参切换为你实验室尺测值**：

   * `hand_eye_calibration.yaml` 已更新为 `[+3.25 cm 前, +2.40 cm 左, +7.40 cm 上]`，与理想正前旋转矩阵配合，彻底消除旧标定偏差。

3. **两步全景展开 + `2.5s` 止抖（`z1_controller_adapter.py` v5.0）**：

   * 先 `forward` 再平滑下沉后撤到 `overview`（`[+26.0, 0.0, +24.5] cm`），动臂前终端自动打印完整 `link00` 坐标系说明与推荐树干距离，到位后强制静置 `2.5s`。

4. **解决扇形扫描“从下往上仰视”问题（`fan_arc_planner.py` v5.0）**：

   * 新增 `align_z_to_pepper: true`，扇形圆弧相机高度自动对齐目标辣椒真实高度（钳位在安全区间 `[22, 52] cm`，法兰不低于 `14.6 cm`，绝不蹭不锈钢顶板），实现水平正视扫描；

   * 扇形安全半径调整为 `0.41 ~ 0.50 m`，适配 **19.0 cm 剪刀 TCP**，全弧段剪刀尖距目标辣椒净空 `>= 26 cm`。

5. **果梗下剪锚点语义修正（`red_detector_node.py` + `harvest_fsm_node.py` v5.0）**：

   * 视觉节点新增发布 **`/pepper/red_top_camera`（红辣椒最顶端 3D 坐标）**，并在 `rqt_image_view` 上画出橙青色 `Top` 十字标记；紫色 Stem-ROI 果梗框已改为直接**锚定到红辣椒顶端 `(u_top, v_top)`**（宽度按果肩宽自适应，彻底解决弯曲/斜长辣椒把紫色框拉偏的问题）；

   * 主控阶段 3 回到去遮挡的最佳视角后会**自动重测一次 `/pepper/red_top_camera`**，再按 **`红辣椒最顶端 + 1.0 cm`**（2 cm 果梗中段）下剪，绝不会沿用远距遮挡态旧坐标或拿辣椒质心加 1 cm 把辣椒剪成两半。

6. **新增“身临其境”黑匣子自动留存（`red_detector_node.py` + `harvest_fsm_node.py` + `pack_lab_report.sh` v5.0）**：

   * 运行中自动每 **1 秒**保存相机调试帧到 `/tmp/ws_robot_snapshots/latest_debug.jpg`；回到最佳视角后会**先等停稳并确认新帧落盘**再写入 `best_view_debug.jpg`（彻底杜绝截到移动中旧图）；

   * 每次扫描完自动保存最佳视角截图 `best_view_debug.jpg` 和完整数据报告 `last_scan_summary.json`（含 5 个扇形点角度、坐标、剪刀净空、红像素、果梗通透率）。

## 三、部署、永久串口权限与编译（把 U 盘里的 `ws-robot-v5.0.2.zip` 拷到 Jetson 后做一次）

### 3.1 永久免 `sudo` 串口权限配置（只需做一次，彻底根治粘贴命令要贴两遍的问题！）

> **为什么以前要贴两遍？** 因为以前启动命令里带了 `sudo chmod 666 /dev/ttyUSB*`，一弹密码就把你后面粘贴的 `roslaunch` 吞成了密码。把 `mina` 永久加入 `dialout` 组后，以后所有启动命令**再也不需要 `sudo`**，一次粘贴直接生效！

```
sudo usermod -aG dialout $USER

```

> 执行完上面这一行并输完密码后，重启一次 Jetson（或注销重新登录）即永久生效。

### 3.2 解压部署与编译

打开 Jetson 终端，逐行复制执行：

```
# 1. 退出 Conda，确保使用系统 Python 3.8 + ROS 1 Noetic（非常关键！）
conda deactivate 2>/dev/null || true

# 2. 备份旧版（防止误操作），并解压 v5.0 覆盖到 ~/ws-robot
cd ~
[ -d ~/ws-robot ] && mv ~/ws-robot ~/ws-robot_backup_$(date +%m%d_%H%M)
unzip -q ws-robot-v5.0.2.zip -d ~/
chmod +x ~/ws-robot/src/pepper_harvest/scripts/*.py ~/ws-robot/tools/*.sh

# 3. 清理并重新编译（使用系统 Python，绝不带 Conda）
cd ~/ws-robot
rm -rf build devel
source /opt/ros/noetic/setup.bash
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3

# 4. 运行一键离线体检，确认全部绿色 [PASS]
bash ~/ws-robot/tools/lab_doctor.sh


```

## 四、第一步先单独测剪刀 `v4.4`（机械臂不上电，1 分钟测完）

确保 12V/24V 剪刀动力电源打开、USB-RS485 插稳，开两个终端：

**终端 A（启动剪刀驱动）：**

```
conda deactivate 2>/dev/null || true
source /opt/ros/noetic/setup.bash
source ~/ws-robot/devel/setup.bash --extend
rosrun pepper_harvest scissor_driver_node.py _mock_mode:=false


```

> **正常标志**：看到 `[scissor_driver_node] v4.4 就绪` 且剪刀自动张开完成。

**终端 B（连续测试 3 次剪切，验证不再报 `RX=空`）：**

```
source /opt/ros/noetic/setup.bash
source ~/ws-robot/devel/setup.bash --extend
rosservice call /scissor/trigger_cut "command: 'cut'"
rosservice call /scissor/trigger_cut "command: 'cut'"
rosservice call /scissor/trigger_cut "command: 'cut'"


```

> **正常标志**：3 次全部返回 `success: True` 和 `message: "OK: cut"`！测试完成后在终端 A 按 `Ctrl+C` 关闭即可。

## 五、真机完整扇形扫描流程（5 个终端，按顺序开！）

> ⚠️ **安全第一**：
>
> 1. 确认辣椒树干已摆在底座正前方 **`+X = 105 cm`**（无凳子放地上），周围无人手和杂物；
>
> 2. 当前默认 `scan_only_mode: true`（**只展开 + 扇形扫描停在最佳视角，不往前捅也不剪**）；
>
> 3. 全程手放在急停开关旁！

### 终端 1：启动宇树底层控制器 `./z1_ctrl`

```
cd ~/mina/z1_controller/build
./z1_ctrl


```

> **确认点**：终端不再报严重错误，等待 SDK 连接即可（出现 `wait time out` 是正常的，等终端 3 启动就会自动连上）。

### 终端 2：启动 D435i 深度相机

```
conda deactivate 2>/dev/null || true
source ~/mina/yolo/devel/setup.bash
roslaunch realsense2_camera rs_camera.launch align_depth:=true
```

> **确认点**：看到 `RealSense Node Is Up!`。

### 终端 3：启动主控系统（视觉 + 剪刀 + 速度保护 + 状态机）

```
conda deactivate 2>/dev/null || true
# 先清理可能残留的旧进程，防止抢占 UDP 端口
pkill -f harvest_fsm_node.py 2>/dev/null || true
source ~/mina/yolo/devel/setup.bash
source ~/ws-robot/devel/setup.bash --extend
roslaunch pepper_harvest bringup_minimal.launch mock_mode:=false
```

> **确认点（必须看到这 3 行才继续）**：
>
> 1. `已成功加载 4x4 手眼标定矩阵 T_flange_camera`
>
> 2. `v5.0 z1_sdk 后端已就绪 (traj_mode=jointctrl, ...)`
>
> 3. `v5.0 主控状态机就绪 (scan_only=True, mock=False, traj=jointctrl, tcp=0.19m, align_z=True)`

### 终端 4：打开视觉监控窗口（全程开着看！）

```
conda deactivate 2>/dev/null || true
source ~/mina/yolo/devel/setup.bash
rqt_image_view /pepper/debug_image
```

> **确认点**：能看到绿色轮廓圈住红辣椒、橙青色 `Top` 十字标在红辣椒最顶端、左上角出现绿色 `3D(stable): (...)m`。

### 终端 5：发启动指令，开始两步展开 + 止抖 + 5 点正视扇形扫描！

```
source ~/mina/yolo/devel/setup.bash
source ~/ws-robot/devel/setup.bash --extend
rostopic pub -1 /harvest/start std_msgs/Bool "data: true"
```

> **你会看到机械臂按以下节奏优雅运行**：
>
> 1. 终端 3 先打印 `link00` 坐标系说明和目标坐标；
>
> 2. 机械臂先抬到 `forward`，再平滑下沉后撤到 `overview` 全景观测位姿；
>
> 3. **原地静置 `2.5 秒` 彻底止抖**；
>
> 4. 锁定辣椒 3D 坐标后，先打印 5 个扇形点的离线预检表（含 19cm 剪刀尖净空）；
>
> 5. 机械臂以正视辣椒的高度依次平滑扫过 5 个扇形点，最后自动回到**红像素最多的最佳视角**并停稳！

## 六、🔴 每次实验结束必做！一键打包黑匣子拷进 U 盘带回来

> **千万不要忘记这一步！！**
>
> 跑完实验后（**无论成功还是报错**），不要先关电脑，立刻在任意终端执行下面这一行命令：

```
bash ~/ws-robot/tools/pack_lab_report.sh


```

执行完后，终端最后一行会提示生成了一个压缩包，路径在主目录：

* **`/home/mina/lab_report_日期时间.zip`**（例如 `/home/mina/lab_report_20261227_153012.zip`）

**请直接把这个 `lab_report_日期时间.zip` 拷进 U 盘带回来发给我！**

里面会自动打包好：

* `snapshots/best_view_debug.jpg` & `latest_debug.jpg`（我在屏幕前就能直接看到 D435i 实际拍到的辣椒画面和红框/Top 标记！）

* `snapshots/last_scan_summary.json`（5 个扇形点每个点的真实坐标、剪刀净空、红像素数、果梗通透率！）

* `ros_logs/`（终端 3 的完整运行日志）

* `velocity_csv/`（机械臂关节角速度数据）

* `01_lab_doctor.txt` & `config/*.yaml`（环境体检和实际加载的配置）

## 七、常见红字排错速查表

| 现象 / 报错 | 原因 | 一行解决方法 | 
| ----- | ----- | ----- | 
| 终端 3 报 `INVALID` 或 `UDP timeout` | 终端 1 `./z1_ctrl` 没开，或上次残留进程占了 UDP 口 | 执行 `pkill -f harvest_fsm_node.py`，确认终端 1 正在运行，再重启终端 3 | 
| 剪刀提示 `ERR_MODBUS_NO_ACK` | 12V/24V 电源没开，或 RS485 A/B 线松动 | 检查动力电源电压与 A/B 端子；若确认是静默写板子，启动加 `_ack_mode:=silent` | 
| 提示 `3.5s 内未检测到近景稳定红色像素` | 辣椒太远超出 `0.75m` 深度范围，或被树叶挡死 | 确认树干摆在 `+X = 105 cm` 左右，看终端 4 画面是否出现绿色 `3D(stable)` | 
| 提示 `辣椒距底座过远 (r_xy > 1.05m)` | 辣椒树摆太远了 | 把树干往 Z1 底座方向挪近到 `105 cm` | 
| 想开启真机剪切（阶段 3） | 默认处于只扫不剪安全模式 | 先确保手眼标定与扇形稳定，并结合真机 `velocity_csv` 调好 `z1_velocity_monitor.py` 掉速阈值，再把 `scan_only_mode` 改为 `false` | 
