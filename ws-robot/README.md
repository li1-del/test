# ws-robot v6.0.0 — View-to-Cut 主动视角调节与辣椒采摘系统（权威实验室操作手册）

> **核心研究框架**：*View-to-Cut: Action-Conditioned Visuo-Physical Active Perception for Long-Tool Robotic Harvesting*（面向长执行器采摘的视-物耦合主动感知）  
> **硬件平台**：NVIDIA Jetson AGX Orin 32GB (Ubuntu 20.04, ROS 1 Noetic, 系统 Python 3.8) + 宇树 Z1 机械臂（独立 `./z1_ctrl` + `z1_sdk`，**不混用 `z1_ros`**）+ 眼在手上 Intel RealSense D435i + 19 cm DRV8825 USB-RS485 电动剪刀。

---

## 一、v6.0.0 相对 v5.0.3 的五大核心升级（基于 3 份实验室真机报告）

| 模块 | 实验室报告暴露的根因 | v6.0.0 根治方案与开关 |
| :--- | :--- | :--- |
| **1. 剪刀对称行程与状态持久化** | 开机盲转 `startup_release`；闭合 `9.0mm` vs 张开 `13.0mm` 每刀净漂移 `+4.0mm`；`ack_mode=="strict"` 判定失配 | `startup_release: false`（开机默认张开、不盲转）；闭合/张开统一 `13.0 mm` 零漂移；原子持久化 `~/.ws_robot_scissor_state.json`；新增 `mark_open` / `mark_closed` / `status` 指令 |
| **2. 单果 3D 锚点锁与防跨果合并** | `/pepper/red_pixel_count` 统计全图红像素（`221518` 高达 `11568`）；遮挡合并会跨果链式蔓延 | 新增 `/pepper/lock_target_base` + `/harvest/flange_pose` 实时重投影单果锁；单果像素独立计数（锁定果全遮挡时发 `0` 绝不跳果）；禁止跨果链式合并 + `16cm × 9cm` 物理上限；解耦 `detector_backend: "color" \| "yolo"` |
| **3. 19cm 扫掠物理走廊 (PTC) 与 $U_{\text{VC}}(v,p)$** | 仅看“红像素多”会选到 19 cm 剪刀伸入时撞枝叶的视角；缺失深度若按空闲算存在盲撞风险 | 新增纯 Python 核心库 `view_to_cut_corridor.py` 沿 `pre-cut -> cut` 评估 19 cm 剪刀+腕部扫掠包络，输出 `corridor_clear_ratio` / `corridor_min_clearance_m` / `corridor_unknown_ratio`（NaN/0 保守扣分），硬门控 + $U_{\text{VC}}(v,p)$ 联合打分 |
| **4. 舍弃前探 `forward` + 扩角至 `±30°`** | `labelRun("forward")` 会前探至 `tip_X = 55.9cm` 撞进 `85cm` 树干的 `40cm` 树冠；旧 `min_radius=0.41m` 导致 `±22°` 边缘 IK 失败 | 默认 `use_forward_unfold: false`，直接温和 `JOINTCTRL` 五次多项式从折叠态抬升至 `overview=[0.20, 0.0, 0.260]`（RGB 光心 `+23.25cm`、离地 `66.9cm`，19cm 剪刀尖全程 `<= 39.0cm`）；修复折叠零位起点 J3 裕度误拒；扇形扩至 **7 点 `±30°` (`60°`)、`min_radius=0.34m`** |
| **5. 重力基线残差力矩保护** | 真机 `z1_vel_20261227_221331.csv` 实测正常空载 `J2` 峰值 `17.52 N·m`，旧 `12.0 N·m` 绝对阈值进入阶段 3 必 100% 误报 | `enable_torque_residual_mode: true`：推进瞬间锁存重力基线，慢速 EMA 跟踪姿态重力变化，单关节残差 `>= 6.0 N·m` 或绝对红线 `>= 26.0 N·m` 立即触发 `/harvest/safety_retreat` |

---

## 二、实验室摆放基线与 `link00` 坐标系定义

- **`link00` 原点**：宇树 Z1 底座中心（履带车不锈钢顶板表面，离地 **`33.5 cm`**）。
- **`+X`**：机械臂正前方（朝向辣椒树）；**`+Y`**：正前方左侧；**`+Z`**：竖直向上（离地高度 = `33.5 cm + Z`）。
- **履带车参考尺寸**：折叠末端距车顶 `17.0 cm`；底座相对车前沿后缩 `13.0 cm`；底座距车左边 `20.5 cm`。
- **最新实测最佳摆放位置**：
  1. 辣椒树直接放地面（无需垫凳子），树冠半径实测 **`40 cm`**。
  2. **水平对准**：将辣椒树干中心正对 **D435i RGB 光学中心**（面对相机正面最右侧那颗镜头，相对底座中心 `+Y ≈ +2.4 cm`）。
  3. **前后距离**：树干中心距 Z1 底座中心 **`+X = 85 cm`**（最外层枝叶约在 `+X = 45 cm`）。
  4. **直达 `overview` 安全净空**：法兰 `[+20.0, 0.0, +26.0] cm` → D435i RGB 光心 `[+23.25, +2.40, +33.40] cm`（离地 `66.9 cm`）→ 19 cm 剪刀尖 `[+39.0, 0.0, +26.0] cm`（距最外叶保留 **`+6.0 cm`** 安全净空）。

---

## 三、首次部署与编译（Jetson AGX Orin）

```bash
# 1. 解压覆盖后进入工作空间（务必先退出 Conda，使用系统 ROS 1 Python 3.8）
conda deactivate 2>/dev/null || true
cd ~/ws-robot
chmod +x src/pepper_harvest/scripts/*.py tools/*.sh

# 2. 清理旧的编译缓存（防止旧版中继桩残留）并重新编译
rm -rf build devel
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash --extend

# 3. 一次性串口免 sudo 权限配置（若之前已配置可跳过，首次配置需注销或重启生效）
sudo usermod -aG dialout $USER
```

---

## 四、标准四终端运行步骤（每次进实验室照抄即可）

> **每次开机自检原则**：确保剪刀物理上处于**张开态**；确保树干摆在 RGB 光心正前方 `+X = 85 cm`；手边随时准备好 Z1 急停开关。

### 终端 1：启动宇树 Z1 底层控制器 (`./z1_ctrl`)
```bash
cd ~/mina/z1_controller/build
./z1_ctrl
```

### 终端 2：启动 D435i 对齐深度相机驱动
```bash
conda deactivate 2>/dev/null || true
source /opt/ros/noetic/setup.bash
roslaunch realsense2_camera rs_camera.launch align_depth:=true
```

### 终端 3：启动 `ws-robot v6.0.0` 全链路（先跑只读或 `scan_only_mode: true`）
```bash
conda deactivate 2>/dev/null || true
source /opt/ros/noetic/setup.bash
source ~/ws-robot/devel/setup.bash --extend

# 建议先跑一次只读体检（机械臂绝对不会动），确认直达与 ±30° 7 点全路径 IK
rosrun pepper_harvest check_fan_arc_ik.py --pepper-base 0.65 0.024 0.315

# 启动主系统（默认 scan_only_mode=true，只做直达展开 + ±30° View-to-Cut 扫描并停在最佳视角）
roslaunch pepper_harvest bringup_minimal.launch mock_mode:=false
```

### 终端 4：打开视觉监控、一键启动探索 & 剪刀单测命令
```bash
conda deactivate 2>/dev/null || true
source /opt/ros/noetic/setup.bash
source ~/ws-robot/devel/setup.bash --extend

# 4.1 实时查看单果锁定、Top 果梗点与 PTC 走廊指标叠加画面（在弹出窗口选 /pepper/debug_image）
rqt_image_view /pepper/debug_image &

# 4.2 确认画面出现绿色 3D(stable) 后，触发一轮 View-to-Cut 主动视角探索
rostopic pub -1 /harvest/start std_msgs/Bool "data: true"
```

#### 剪刀驱动单独调试与 1 秒软件校准指令
```bash
# 单独启动剪刀驱动（v6.0.0 开机默认不盲转电机！）
rosrun pepper_harvest scissor_driver_node.py _mock_mode:=false

# 查询当前持久化开合态与时间戳
rosservice call /scissor/trigger_cut "command: 'status'"

# 执行一次完整对称剪切（13.0mm 闭合 -> 0.45s 缓冲 -> 13.0mm 反向张开）
rosservice call /scissor/trigger_cut "command: 'cut'"

# 若人工手动拧动过丝杆，用以下指令 1 秒校准状态文件（绝不转动电机）
rosservice call /scissor/trigger_cut "command: 'mark_open'"
rosservice call /scissor/trigger_cut "command: 'mark_closed'"
```

---

## 五、论文消融实验一键开关（`robot_params.yaml` & `vision_params.yaml`）

| 消融对比组 | 关键配置项 | 作用说明 |
| :--- | :--- | :--- |
| **Baseline (纯可见像素)** | `view_to_cut/enable_view_to_cut_scoring: false` | 退回仅按单果红像素选视角，与完整 View-to-Cut 对比 |
| **w/o 3D 单果锁** | `view_to_cut/enable_3d_target_lock: false` & `vision/enable_3d_target_lock: false` | 验证多果场景下 3D 重投影单果锁对防跳果的贡献 |
| **Full View-to-Cut** | `enable_view_to_cut_scoring: true`, `enable_3d_target_lock: true` | 启用 19 cm 扫掠走廊硬门控 + $U_{\text{VC}}(v,p)$ 联合打分 |
| **YOLO 后端切换** | `vision/detector_backend: "yolo"`, `yolo_model_path: "/path/to/best.pt"` | 零修改主状态机即可接入自训练 YOLO 模型 |
| **旧绝对力矩 vs 残差力矩** | `velocity_monitor/enable_torque_residual_mode: true \| false` | 对比 `12.0 N·m` 绝对阈值误报率 vs `6.0 N·m` 残差保护 |
| **展开模式回退** | `robot/use_forward_unfold: false \| true` | 默认 `false` 直达 `overview`；若某次折叠态直达预检报错可 1 秒切回 `true` |
| **开启阶段 3 真剪** | `robot/scan_only_mode: false` | 仅在 `scan_only_mode: true` 跑通且标定误差复核达标后开启 |

---

## 六、下次进实验室必测的 8 项物理参数清单（一次性补齐）

| # | 待测物理参数 | 测量方法 | 用途 |
| :-: | :--- | :--- | :--- |
| 1 | **剪刀最宽外轮廓宽×高（含丝杆/步进电机外壳）** | 游标卡尺量刀片段宽与步进电机/3D打印支架最大包络直径 | 校准 `corridor_radius_m` (当前 `0.025m`) 与 `wrist_radius_m` (`0.045m`) |
| 2 | **剪刀张开态刃口最大开口宽度 (mm)** | 尺子量张开状态下两刀尖开口间距 | 确定阶段 3 剪切允许的横向手眼/视觉定位最大容差 |
| 3 | **剪刀闭合态刀口剪切中心距法兰端面精确距离 (mm)** | 法兰端面到刀口咬合中点（核实是否精确 `190 mm`，及相对法兰 `Y/Z` 偏置） | 精校 `tcp_offset_m: [0.19, dy, dz]` |
| 4 | **D435i 支架倾角与 4×4 棋盘格手眼标定矩阵** | 使用 `DFOPTIX CC300-20-15` (11×8 内角点, 20mm 方格) 采 15~20 组位姿求解 | 替换尺量初值 `[+3.25, +2.40, +7.40] cm`，将 3D 重投影与入刀误差压至 `< 5 mm` |
| 5 | **剪刀执行器总重量 + 相机支架重量 (g)** | 电子秤称重（连同 3D 打印件与步进电机） | 复核 Z1 末端负载裕度与 `J2/J3` 静态重力基线 |
| 6 | **履带车右边缘/后边缘距底座距离 + 车顶高度差** | 卷尺补测（已有前 `13.0cm`、左 `20.5cm`、折叠末端距车顶 `17.0cm`） | 完善低位辣椒防碰车顶/车边碰撞盒 |
| 7 | **单株辣椒树典型挂果高度带与最深/最浅果实距树干半径** | 卷尺量低/中/高 3 个果实的离地高与距树干水平距离 | 核验阶段 3 最深果实可达性与论文实验数据集标注 |
| 8 | **剪刀 `13.0mm` 单程实际耗时 (s) 与连续 5 次 `cut` 零漂移复测** | 秒表测单次闭合/张开耗时，游标卡尺测 5 次 `cut` 后开口变化 | 精调 `wait_timeout_s`（当前 `4.0s`）以缩短单果采摘周期 |

---

## 七、收工黑匣子一键打包与一分钟排障速查

### 收工打包带回（每次实验结束必跑）
```bash
bash ~/ws-robot/tools/pack_lab_report.sh
# 生成 ~/lab_report_YYYYMMDD_HHMMSS.zip（含 ROS 日志、last_scan_summary.json、best_view_debug.jpg、z1_vel_*.csv）
```

### 一分钟现场排障速查
1. **直达 `overview` 预检失败**：先确认终端 1 `./z1_ctrl` 未报红；若因起始角异常导致直达预检拒绝，在 `robot_params.yaml` 中将 `use_forward_unfold` 改为 `true` 即可立即回退两步展开。
2. **剪刀状态与物理不符**（如手动拧过丝杆）：运行 `rosservice call /scissor/trigger_cut "command: 'mark_open'"`（或 `'mark_closed'`），零电机转动 1 秒同步状态文件。
3. **3D 锁定模式下画面显示 `LOCKED TARGET OCCLUDED (0 px)`**：这是正常保护行为，说明当前侧视角该目标辣椒被完全遮挡，系统故意发 `0` 而不跳去旁边辣椒。
4. **查看 `last_scan_summary.json` 发现 `feasible: false`**：说明该角度 19 cm 走廊被前景枝叶或大面积缺失深度阻挡；可适当增大树干与枝叶间隙或在 `robot_params.yaml` 中核对 `min_corridor_clear_ratio`。
5. **UDP 报红 / `INVALID`**：先 `pkill -f harvest_fsm_node`，确认终端 1 `./z1_ctrl` 正常运行后再启动终端 3。
