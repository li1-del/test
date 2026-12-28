#!/usr/bin/env bash
# ==============================================================================
# ws-robot 离线现场开机体检医生 (v5.0.3)
# 用法: bash ~/ws-robot/tools/lab_doctor.sh
# 功能: 无需联网，3 秒自动检查 7 项实验室高频踩坑点并直接给出修复命令
# ==============================================================================

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PASS_CNT=0
WARN_CNT=0
FAIL_CNT=0

if [ -t 1 ]; then
    C_GREEN="\033[1;32m"
    C_YELLOW="\033[1;33m"
    C_RED="\033[1;31m"
    C_CYAN="\033[1;36m"
    C_RESET="\033[0m"
else
    C_GREEN=""; C_YELLOW=""; C_RED=""; C_CYAN=""; C_RESET=""
fi

ok()   { PASS_CNT=$((PASS_CNT + 1)); echo -e "${C_GREEN}[PASS]${C_RESET} $1"; }
warn() { WARN_CNT=$((WARN_CNT + 1)); echo -e "${C_YELLOW}[WARN]${C_RESET} $1"; }
fail() { FAIL_CNT=$((FAIL_CNT + 1)); echo -e "${C_RED}[FAIL]${C_RESET} $1"; }

echo -e "${C_CYAN}================ ws-robot 离线现场体检医生 (v5.0.3) ================${C_RESET}"
echo "工作空间: ${WS_DIR}"
echo "体检时间: $(date '+%Y-%m-%d %H:%M:%S')"
echo ""

# ------------------------------------------------------------------------------
# 1. Python / Conda 环境与核心依赖检查
# ------------------------------------------------------------------------------
if [ -n "${CONDA_DEFAULT_ENV:-}" ]; then
    warn "1. 当前处于 Conda 环境 (${CONDA_DEFAULT_ENV})；若下方报缺少 rospy/cv_bridge，请先执行: conda deactivate"
else
    ok "1. 当前使用系统默认 Python 环境 (未激活 Conda)"
fi

PY_CHECK=$(python3 - << 'PYEOF' 2>&1
missing = []
for mod in ("yaml", "numpy", "serial", "rospy", "cv_bridge"):
    try:
        __import__(mod)
    except Exception:
        missing.append(mod)
print(",".join(missing))
PYEOF
)
if [ -z "$PY_CHECK" ]; then
    ok "   Python 核心模块 (yaml/numpy/serial/rospy/cv_bridge) 全部可正常导入"
else
    warn "   当前终端 Python 缺少模块: ${PY_CHECK} (若未 source ROS 或在 Conda 中可忽略，否则请检查 conda deactivate / pip3 install pyserial)"
fi

# ------------------------------------------------------------------------------
# 2. ROS 工作空间叠加检查
# ------------------------------------------------------------------------------
YOLO_SETUP="${HOME}/mina/yolo/devel/setup.bash"
WS_SETUP="${WS_DIR}/devel/setup.bash"

if [ -f "$WS_SETUP" ]; then
    ok "2. 已找到本工程编译产物: ${WS_SETUP}"
else
    fail "2. 未找到 ${WS_SETUP}！请先按 README 第二节执行 catkin_make 编译"
fi

if echo "${ROS_PACKAGE_PATH:-}" | grep -q "${WS_DIR}"; then
    ok "   当前终端已加载 ws-robot 到 ROS_PACKAGE_PATH"
else
    warn "   当前终端尚未加载 ws-robot，启动节点前请先执行:"
    echo "       source ~/mina/yolo/devel/setup.bash"
    echo "       source ~/ws-robot/devel/setup.bash --extend"
fi

if [ -f "$YOLO_SETUP" ]; then
    if echo "${ROS_PACKAGE_PATH:-}" | grep -q "yolo"; then
        ok "   当前终端已同时叠加 ~/mina/yolo (RealSense 相机包)"
    else
        warn "   发现 ${YOLO_SETUP} 但尚未叠加进当前终端，请按上方两行命令叠加"
    fi
else
    warn "   未在默认路径找到 ${YOLO_SETUP} (若 realsense2_camera 装在其他目录请自行替换)"
fi

# ------------------------------------------------------------------------------
# 3. Catkin 旧中继桩毒文件检查
# ------------------------------------------------------------------------------
STUB1="${WS_DIR}/devel/lib/pepper_harvest/fan_arc_planner.py"
STUB2="${WS_DIR}/devel/lib/pepper_harvest/z1_controller_adapter.py"
if [ -f "$STUB1" ] || [ -f "$STUB2" ]; then
    fail "3. 发现旧版 Catkin 毒中继桩残留！会引发 ImportError，请立刻执行:"
    echo "       rm -f ${STUB1} ${STUB2}"
else
    ok "3. devel/lib/pepper_harvest/ 无旧版库模块中继桩残留"
fi

# ------------------------------------------------------------------------------
# 4. 宇树 z1_sdk 动态库检查
# ------------------------------------------------------------------------------
Z1_LIB=$(python3 - "$WS_DIR/src/pepper_harvest/config/robot_params.yaml" << 'PYEOF' 2>/dev/null
import sys, yaml
try:
    with open(sys.argv[1], "r", encoding="utf-8") as fh:
        d = yaml.safe_load(fh) or {}
    print(d.get("robot", {}).get("z1_sdk_lib_path", "/home/mina/mina/z1_sdk/lib"))
except Exception:
    print("/home/mina/mina/z1_sdk/lib")
PYEOF
)
if ls "${Z1_LIB}"/unitree_arm_interface*.so >/dev/null 2>&1; then
    ok "4. 已找到宇树 Z1 Python 驱动库: ${Z1_LIB}"
else
    warn "4. 未在 ${Z1_LIB} 找到 unitree_arm_interface*.so (无真机 mock 测试可忽略；连真机前请核对 robot_params.yaml)"
fi

# ------------------------------------------------------------------------------
# 5. 宇树 Z1 网口连通性检查
# ------------------------------------------------------------------------------
if command -v ping >/dev/null 2>&1; then
    if ping -c 1 -W 1 192.168.123.110 >/dev/null 2>&1; then
        ok "5. 宇树 Z1 网口 192.168.123.110 连通正常"
    else
        warn "5. 暂未 ping 通宇树 Z1 (192.168.123.110) — 若还没给机械臂上电或仅做模拟测试可忽略"
    fi
else
    warn "5. 系统缺少 ping 命令，跳过 Z1 连通性检测"
fi

# ------------------------------------------------------------------------------
# 6. 剪刀 USB-RS485 串口与权限检查
# ------------------------------------------------------------------------------
USB_DEVS=(/dev/ttyUSB*)
if [ -e "${USB_DEVS[0]}" ]; then
    PERM_BAD=0
    for dev in "${USB_DEVS[@]}"; do
        if [ -r "$dev" ] && [ -w "$dev" ]; then
            ok "6. 串口 ${dev} 存在且当前用户具备读写权限"
        else
            fail "6. 串口 ${dev} 存在但无读写权限！建议永久配置: sudo usermod -aG dialout $USER (重启生效)"
            PERM_BAD=1
        fi
    done
else
    warn "6. 当前未检测到 /dev/ttyUSB* 设备 (若未插剪刀 USB-RS485 线可忽略)"
fi

# ------------------------------------------------------------------------------
# 7. 残留僵尸进程与 z1_ctrl 状态检查
# ------------------------------------------------------------------------------
FSM_PIDS=$(pgrep -f "harvest_fsm_node.py" 2>/dev/null || true)
if [ -n "$FSM_PIDS" ]; then
    warn "7. 检测到正在运行的 harvest_fsm_node.py (PID: ${FSM_PIDS//$'\n'/ })；若准备重启请先执行: pkill -f harvest_fsm_node.py"
else
    ok "7. 无残留 harvest_fsm_node.py 占口进程"
fi

if pgrep -f "z1_ctrl" >/dev/null 2>&1; then
    ok "   底层控制器 ./z1_ctrl 正在运行中"
else
    warn "   底层控制器 ./z1_ctrl 尚未启动 (上真机前请在终端 1 运行 ./z1_ctrl)"
fi

echo ""
echo -e "${C_CYAN}---------------- 体检汇总: PASS=${PASS_CNT} | WARN=${WARN_CNT} | FAIL=${FAIL_CNT} ----------------${C_RESET}"
if [ "$FAIL_CNT" -gt 0 ]; then
    echo -e "${C_RED}请先按上方 [FAIL] 提示敲完对应修复命令，再启动实验！${C_RESET}"
else
    echo -e "${C_GREEN}无致命拦截项，可按 README 打卡步骤继续实验。${C_RESET}"
fi
exit 0
