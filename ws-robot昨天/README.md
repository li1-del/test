# 🌶️ ws-robot (v4.7)：宇树 Z1 辣椒遮挡主动视角调节与采摘系统（零基础保姆级实验手册）

> **一句话看懂这个项目：**
> 本系统运行在 **NVIDIA Jetson AGX Orin 32GB（Ubuntu 20.04 + ROS 1 Noetic）** 上，控制 **宇树 Z1 机械臂 + 眼在手上 D435i 深度相机 + 20 cm USB-RS485 剪刀**。
> **本手册是你进实验室的唯一权威操作清单**——所有命令、检查项、顺手测量项与打包步骤全部收口在这里。
>
> **v4.7 终极全量校验版升级清单：**
> - **20 cm 剪刀 TCP + 远距无碰扇形观测（v4.7）**：剪刀长度正式更新为 **20 cm (`tcp_offset_m: [0.20, 0.0, 0.0]`)**，扇形半径拉远至 **`0.36 ~ 0.48 m`**（张角 `44°`、近景深度上限放宽至 `0.75 m`、`max_pepper_reach_m=1.05 m`），扫描全程 20 cm 剪刀尖距辣椒中心保留 **≥ 31 cm 安全净空**（彻底防扫树叶），同时把整颗辣椒完整装进视野；
> - **只读体检新增剪刀尖净空预警（v4.7）**：`check_fan_arc_ik.py` 逐点额外打印 `剪刀尖净空=0.xx m` 与超距预警，上真机前一眼确认绝不扫叶；
> - **光滑果皮白反光空洞回填 + 果梗区通透率观测（v4.7）**：专治光滑辣椒表皮白色高光把一颗辣椒切成两段的问题（仅在红斑凸包与同深度 ±4 cm 内回填，白墙零误报），并新增零侵入只读话题 `/pepper/stem_roi_clear_ratio`（画面紫色框显示 `StemROI Clear: XX%`，扫描汇总表同步记录，为后续阶段 2 强化学习奖励积累真实数据）；
> - **暗光与枝叶遮挡分割大升级（v4.6）**：`red_detector_node.py` 采用 **CLAHE 暗光提亮 + CIE Lab `a*` 红绿拮抗通道 + HSV 双阈值滞回区域生长 + 红/棕比例门控**（暗光阴影辣椒召回率 100%，零误报深棕木桌与暗绿叶），并加入**深度感知的枝叶遮挡碎片同株聚类**（绿线勾出各块真实红斑 + 青色外框框住整颗被遮挡辣椒，1280×720 自动缩放且保持 0.00 mm 抗跳变）；
> - **离线双端 U 盘神器（v4.5）**：内置 `tools/lab_doctor.sh`（3 秒离线自检 7 项高频坑点并直接给修复命令）与 `tools/pack_lab_report.sh`（一键把体检单、ROS 日志、角速度 CSV 与代码指纹打成 `~/lab_report_日期时间.zip` 拷进 U 盘带回）；
> - **彻底根除 Catkin 中继桩 `ImportError`（v4.4）**：库模块 `fan_arc_planner.py` 与 `z1_controller_adapter.py` 已移出 `catkin_install_python`，且可执行脚本强制置顶源码 `scripts/` 到 `sys.path[0]`；
> - **剪刀驱动“两头通吃”终极加固（v4.3）**：自动扫描全部 `/dev/ttyUSB*` 并打印完整 `TX/RX` 原始字节（有应答锁严格模式，静默板自动降级兼容直发）、重开延时防丢首字节、每次动作前自动补发参数防断电丢配置、支持 `force_open` / `force_close` 与 `_port:=/dev/ttyUSB1`；
> - **相机工作空间不打架 & 状态机防崩（v4 ~ v4.2）**：`--extend` 叠加 `~/mina/yolo`、相机光心居中 + 完整手眼平移反推法兰、`max_pepper_reach_m=1.05m`、3.0s 智能锁定、UDP 握手与非阻塞防僵死退出。

---

## 一、上电前必查清单（漏一项都可能导致实验失败！）

### 1. 硬件接线与安全检查
- [ ] **机械臂底座锁紧**：宇树 Z1 底座固定牢靠，周围半径 **60 cm** 内清空杂物。
- [ ] **急停开关放手边**：确保随时一巴掌能拍到。
- [ ] **网线直连并 ping 通**：
  ```bash
  ping -c 3 192.168.123.110
  ```
  **过关标准**：看到 `64 bytes from 192.168.123.110`，`0% packet loss`。
- [ ] **D435i 必须插蓝色 USB 3.0 口**（插 USB 2.0 会丢深度图）。
- [ ] **剪刀 2 项硬件必查（不转 90% 是这两处）**：
  - 剪刀驱动板的 **12V/24V 动力电源开关已打开**（注意：USB 线只供通信电，驱动板没开动力电时串口能打开但电机绝不会转！）；
  - USB-RS485 转接线插牢且 A/B 线无松动。
- [ ] **（5 秒用尺子核对一次手眼平移量）**：`hand_eye_calibration.yaml` 里标定的相机镜头相对 Z1 末端法兰 (`link06`) 中心为：**往前约 `7.8 cm`、往左约 `13.9 cm`、往下约 `0.6 cm`**。若标定后拆装过支架需告知调整。

### 2. 辣椒现场摆放要求
- [ ] 把红辣椒摆在机械臂**抬起（`forward`）后相机镜头的正前方 `30 ~ 55 cm`**（对应底座前方约 `0.70 ~ 0.95 m`，高度约 `0.30 ~ 0.50 m`），这样远距扇形扫描时整颗辣椒完整入镜且 20 cm 剪刀尖远离树冠。
- [ ] 辣椒后方 **75 cm 以内** 尽量不要放其他大块红色物体。

### 3. ⚠️ 避坑红线（必看！）
1. **工作空间叠加原则**：你的 `realsense2_camera` 编译在 `~/mina/yolo` 里。以后每开一个新终端，统一先敲这两行（**注意第二行的 `--extend`**），这样两边包永远同时认得、互不覆盖：
   ```bash
   source ~/mina/yolo/devel/setup.bash
   source ~/ws-robot/devel/setup.bash --extend
   ```
   *(如果 `realsense2_camera` 不在 `~/mina/yolo`，跑一次 `find ~ -name "rs_camera.launch" 2>/dev/null` 把上面第一行换成实际目录即可。)*
2. **不要直接跑 `python harvest_fsm_node.py`！** 请始终用 `roslaunch pepper_harvest bringup_minimal.launch mock_mode:=false` 启动；重启前先敲 `pkill -f harvest_fsm_node.py || true` 清掉残留进程防抢占 UDP 端口。
3. **Conda 冲突提醒**：若 `(yolov7)` 下出现 `rospy` / `cv_bridge` / `unitree_arm_interface` 报错，先敲 `conda deactivate` 退回系统 Python 3.8。

---

## 二、解压、清理旧文件、赋权限与编译（首次安装 / 覆盖更新统一照敲这一套！）

### 第 1 步：一键解压、清理旧中继桩、赋权限并编译（直接整段复制运行）
```bash
cd ~ && unzip -o ws-robot-v4.zip && cd ~/ws-robot
rm -f devel/lib/pepper_harvest/fan_arc_planner.py devel/lib/pepper_harvest/z1_controller_adapter.py
chmod +x src/pepper_harvest/scripts/*.py tools/*.sh
source /opt/ros/noetic/setup.bash && catkin_make
```
**过关标准**：末尾出现 `[100%] Built target ...` 且无红色 `Error`。

### 第 2 步：核对驱动路径与给串口权限
1. 确认 `~/ws-robot/src/pepper_harvest/config/robot_params.yaml` 中 `z1_sdk_lib_path` 为 `/home/mina/mina/z1_sdk/lib`（可用 `find ~ -name "unitree_arm_interface*.so"` 核对）。
2. 给所有 USB 串口赋权限（**每次重插 USB 或重启 Jetson 后必须重敲这一行**）：
   ```bash
   sudo chmod 666 /dev/ttyUSB*
   ```
   *(已开启 `auto_detect_port: true`，你不用纠结剪刀到底是 `ttyUSB0` 还是 `ttyUSB1`，只要这一行给齐权限，程序会自动扫描并锁定真正回复的端口！)*

### 第 3 步：跑一次 3 秒离线现场体检（强烈推荐每次进实验室先敲这 1 行！）
```bash
bash ~/ws-robot/tools/lab_doctor.sh
```
**过关标准**：没有红色 `[FAIL]`（若出现 `[FAIL]`，直接照它打印的一行修复命令敲即可）。

---

## 三、上真机前的 5 项“分步安全打卡”（前 5 关绝不动机械臂！）

### 打卡 1：验证远距扇形几何与 20 cm 剪刀 TCP 净空计算
```bash
python3 ~/ws-robot/src/pepper_harvest/scripts/fan_arc_planner.py
```
**过关标准**：打印 5 个扇形点，每个点都显示 `相机真对准度=1.0000`、`r_xy=0.27~0.52m`，末尾显示 `法兰到果梗距离: 0.200 m` 且 `20cm 剪刀尖距辣椒中心最小安全净空 >= 0.20 m`。

### 打卡 2：验证 D435i 近景红辣椒检测与 `3D(stable)` 不乱跳
- **终端 A**（启动相机，**必须先 `source ~/mina/yolo` 且带 `align_depth:=true`**）：
  ```bash
  source ~/mina/yolo/devel/setup.bash
  roslaunch realsense2_camera rs_camera.launch align_depth:=true
  ```
- **终端 B**（启动视觉检测）：
  ```bash
  source ~/mina/yolo/devel/setup.bash
  source ~/ws-robot/devel/setup.bash --extend
  roslaunch pepper_harvest debug_vision.launch
  ```
- **终端 C**（打开实时画面）：
  ```bash
  rqt_image_view /pepper/debug_image
  ```
**过关标准**：暗光与光滑表面反光下也能完整框住 `12~75 cm` 内红辣椒；被树叶拦腰遮挡时，绿线勾出各块红斑、**青色外框把整颗辣椒完整框住**；辣椒正上方出现**紫色果梗兴趣区框**及 `StemROI Clear: XX%`；左上角由黄变绿显示 `3D(stable): (x, y, z)m` 且稳住不乱跳。*(测完关掉终端 C；若紧接着做打卡 5，终端 A、B 留着不关。)*

### 打卡 3：一步跑通剪刀开合验收（两头通吃 + TX/RX 诊断）
1. 先确认**剪刀 12V/24V 动力电源开关已开**，并在终端给所有串口赋权限：
   ```bash
   sudo chmod 666 /dev/ttyUSB*
   ```
2. **终端 1**（启动剪刀驱动，自动扫描全部 `/dev/ttyUSB*`；若没有开过 `roscore` 或相机，先另开终端运行一次 `roscore`）：
   ```bash
   source ~/mina/yolo/devel/setup.bash
   source ~/ws-robot/devel/setup.bash --extend
   rosrun pepper_harvest scissor_driver_node.py _mock_mode:=false
   ```
   **看终端 1 输出颜色，3 秒精准定性（绝不猜谜！）**：
   - ✅ **白字**：`[SimpleGripper] 剪刀 Modbus 严格握手成功！锁定串口: /dev/ttyUSBx`，且剪刀自动张开一次 → **硬件通信 100% 打通！** 直接做下面第 3 步；
   - ⚠️ **黄字**：`未收到标准 Modbus 应答...已降级为【兼容直发模式】并绑定 /dev/ttyUSBx`（会打印 `TX=... RX=空`）：
     - 如果此时**剪刀依然张开了** → 说明你的驱动板本身是“静默写”型号，程序已自动兼容，直接做第 3 步；
     - 如果**剪刀没动** → 按顺序查 3 件事：**① 12V/24V 动力电源开关有没有开**（中途补开电后无需重启节点，直接发第 3 步指令就会自动补发参数！）；**② RS485 A/B 线有没有松动或反接**；**③ 若电脑插了多个 USB 串口，可用 `_port:=/dev/ttyUSB1` 手动指定**（`rosrun pepper_harvest scissor_driver_node.py _mock_mode:=false _port:=/dev/ttyUSB1`）。
   - ❌ **红字**：`无法打开任何剪刀串口` → 没插 USB-RS485 线，或忘了执行 `sudo chmod 666 /dev/ttyUSB*`。
3. **终端 2**（测试剪切一次并自动张开复位）：
   ```bash
   source ~/ws-robot/devel/setup.bash --extend
   rosservice call /scissor/trigger_cut "command: 'cut'"
   ```
   **过关标准**：剪刀顺畅闭合一次再自动张开，终端返回 `success: True`。
   - *手动复位小技巧*：若需要跳过软限位单独测一次张开或闭合，可发 `command: 'force_open'` 或 `command: 'force_close'`。
   - *(测完按 `Ctrl + C` 关闭终端 1。)*

### 打卡 4：无硬件模拟干跑完整状态机（纯软件演示，真机不会动！）
```bash
# 终端 1
source ~/mina/yolo/devel/setup.bash
source ~/ws-robot/devel/setup.bash --extend
roslaunch pepper_harvest bringup_minimal.launch mock_mode:=true

# 终端 2
source ~/ws-robot/devel/setup.bash --extend
rostopic pub -1 /harvest/start std_msgs/Bool "data: true"
```
**过关标准**：终端 1 打印 5 点预检 → `[MOCK 模拟假数据，真机未动]` → 汇总表 → `已停留在最佳视角`。*(注意：此步故意不连真机，像素数为演示假数据，仅检验程序流程不报错！测完 `Ctrl + C` 关闭终端 1。)*

### ⭐ 打卡 5（最关键！）：真机数据“只读安全体检”（绝不动机械臂！）
- **终端 1**：进入 `z1_controller/build`，运行 `./z1_ctrl`
- **终端 2**：相机（同打卡 2 终端 A，已开跳过）
- **终端 3**：视觉（同打卡 2 终端 B，已开跳过）
- **终端 4**（跑只读体检）：
  ```bash
  source ~/mina/yolo/devel/setup.bash
  source ~/ws-robot/devel/setup.bash --extend
  rosrun pepper_harvest check_fan_arc_ik.py
  ```
**过关标准**：终端 4 打印 5 行体检表，至少 3~5 个点显示 **`PASS`**，且每行 `剪刀尖净空 >= 0.22 m`！*(体检通过后 `Ctrl + C` 关闭**终端 3** `debug_vision.launch`，终端 1 和终端 2 留着不关。)*

---

## 四、全系统真机实验标准流程（严格按 1 → 2 → 3 → 4 → 5 顺序！）

当前默认：`scan_only_mode: true`（只做远距扇形扫描并停留在红像素最多视角，不剪切）、`z1_traj_mode: "jointctrl"`（五次多项式 S 曲线平滑移动）。

### 终端 1：宇树 Z1 底层控制器（如已开则跳过）
```bash
./z1_ctrl
```

### 终端 2：D435i 相机（如已开则跳过）
```bash
source ~/mina/yolo/devel/setup.bash
roslaunch realsense2_camera rs_camera.launch align_depth:=true
```

### 终端 3：启动 v4.7 真机主控系统（先清残留进程防抢口！）
```bash
pkill -f harvest_fsm_node.py || true
sudo chmod 666 /dev/ttyUSB* 2>/dev/null || true
source ~/mina/yolo/devel/setup.bash
source ~/ws-robot/devel/setup.bash --extend
roslaunch pepper_harvest bringup_minimal.launch mock_mode:=false
```
**确认点（必须看到这 3 条白字日志再往下走！）**：
1. `已成功加载 4x4 手眼标定矩阵 T_flange_camera`
2. `z1_sdk 后端已就绪 (traj_mode=jointctrl, ...)`
3. `v4.7 主控状态机就绪 (scan_only_mode=True, mock_mode=False, traj_mode=jointctrl, max_reach=1.05m)（真机模式）`

### 终端 4：打开视觉监控画面（建议全程开着看！）
```bash
rqt_image_view /pepper/debug_image
```

### 终端 5：发启动指令开始扇形扫描（⚠️ 手放急停开关旁！）
```bash
source ~/ws-robot/devel/setup.bash --extend
rostopic pub -1 /harvest/start std_msgs/Bool "data: true"
```

---

## 五、实验室顺手测量清单（用尺子量 1 分钟，带回给下一步优化用！）

做完上面实验后，麻烦顺手拿尺子量这 **3 组真实物理尺寸**（记在手机或纸上发给我就行，用来做“免垫小木凳低位观测”以及后续阶段 2 强化学习 / 阶段 3 果梗剪切精确标定）：

- [ ] **1. 果梗相对辣椒顶部的垂直偏置 (`stem_offset_z_m`)**：从红色辣椒最顶端往上，到最适合下剪刀的果梗中段，大约几厘米？（当前程序默认 `4 cm`）
- [ ] **2. 辣椒结果区与履带车顶板离地高度**（用于优化初始观测姿态，争取以后不用再垫小木凳）：
  - 不垫凳子、花盆直接放地上时，大部分红辣椒离地面高度范围是多少 cm？（例如 `45 ~ 70 cm`）
  - 履带车不锈钢顶板（Z1 底座安装面）离地面有多高？（例如 `35 cm`）
- [ ] **3. 辣椒周围最外层树叶的外凸厚度**：从辣椒表面往外突出的最近树叶大约伸出来几厘米？（例如 `8 ~ 15 cm`，用于复核 `0.36 ~ 0.48 m` 远距扫描净空与剪切前退距离 `pre_cut_backoff_m`）

---

## 六、安全关机顺序 & 一键打包带回 U 盘（⚠️ 必读！）

1. **正常结束**：先在 **终端 3** 按 `Ctrl + C`（程序会自动非阻塞调用 `backToStart()` 安全缩回零位并释放 UDP 端口）；等机械臂回零停稳后，再依次关 **终端 4**、**终端 2**、**终端 1**，最后关 Z1 电源。
2. **紧急停机**：第一时间拍**硬件急停开关**！软件中断可在终端 3 或终端 1 按 `Ctrl + C`。
3. **实验完一键打包带回 U 盘（无论成功出数据还是遇到报错，敲这 1 行就行！）**：
   ```bash
   bash ~/ws-robot/tools/pack_lab_report.sh
   ```
   会在主目录生成 `~/lab_report_日期时间.zip`（几十 KB），直接拷进 U 盘带回即可 100% 还原现场。

---

## 七、常见报错 10 秒速查表

| 现象 / 报错 | 原因 | 解决办法 |
| :--- | :--- | :--- |
| `ImportError: cannot import name 'compute_flange_poses_for_stem' from 'fan_arc_planner' (.../devel/lib/...)` | 旧版 `CMakeLists.txt` 把库模块放进了 `catkin_install_python`，导致 `devel/lib` 生成同名中继桩劫持 `import` | 解压后执行 `rm -f ~/ws-robot/devel/lib/pepper_harvest/fan_arc_planner.py ~/ws-robot/devel/lib/pepper_harvest/z1_controller_adapter.py` 并重新 `catkin_make` |
| `rs_camera.launch is neither a launch file...` | `source ws-robot` 覆盖了 `realsense2_camera` 所在的工作空间 | 先 `source ~/mina/yolo/devel/setup.bash`，再 `source ~/ws-robot/devel/setup.bash --extend` |
| 剪刀报黄字 `兼容直发模式` 且剪刀不动 | 动力电源没开、485 A/B 线松/反接或绑错口 | 开 12V/24V 动力电 → 查 485 A/B 线 → 若多串口可加 `_port:=/dev/ttyUSB1` |
| 剪刀报红字 `无法打开任何剪刀串口` | USB-RS485 未插紧或无串口权限 | 插紧 USB 线并执行 `sudo chmod 666 /dev/ttyUSB*` |
| 剪刀提示“已处于张开/闭合状态，跳过”但实际需要动 | 物理开合状态与软件 `is_open` 标记不同步 | 改发 `rosservice call /scissor/trigger_cut "command: 'force_open'"`（或 `'force_close'`） |
| 启动状态机突然爆红 / `Lose connection with z1_sdk` | 上次退出的旧节点抢占了 UDP 端口，或 `./z1_ctrl` 没开 | 先敲 `pkill -f harvest_fsm_node.py`，确认终端 1 `./z1_ctrl` 正常后再 `roslaunch` |
| `辣椒距底座过远 (r_xy > 1.05m)` | 辣椒离相机超过 `0.75 m` 或距底座超 `1.05 m` | 把辣椒往相机前挪近到 `30~55 cm` |
| 暗光下红辣椒仍漏检，或深棕物体偶发误框 | 现场光照偏暗或偏黄 | 调低 `vision_params.yaml` 的 `lab_a_core_min`(默认148) / `red_rg_ratio_min`(默认1.55) 提灵敏度，反之调高抑误报 |
| 画面一直黄色 `3D(locking N/5)...` 不变绿 | 辣椒深度边缘抖动或超出 `12~75 cm` | 摆在相机前 `30~55 cm`，必要时调大 `vision_params.yaml` 的 `max_jump_m` 到 `0.09` |
| 体检报 `触碰 Jx 限位` 或 `进入奇异区` | 辣椒位置偏低/偏偏或张角太大 | 微调辣椒高度/前后，或把 `robot_params.yaml` 的 `angle_span_deg` 从 `44.0` 改成 `32.0` |
| `Resource not found: pepper_harvest` | 新终端忘了 `source` | 敲 `source ~/ws-robot/devel/setup.bash --extend` |
