#!/usr/bin/env bash
# ==============================================================================
# ws-robot 实验室现场黑匣子一键打包脚本 (v5.0)
# 用法:
#   bash ~/ws-robot/tools/pack_lab_report.sh            # 默认输出到 ~/lab_report_日期时间.zip
#   bash ~/ws-robot/tools/pack_lab_report.sh /media/... # 可选：直接输出到 U 盘目录
# 功能: 自动收集体检报告、ROS最新日志、视觉关键帧截图、扫描JSON汇总、角速度CSV、YAML与脚本指纹
# ==============================================================================

set -u

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT_DIR="${1:-$HOME}"
mkdir -p "$OUT_DIR"

STAMP="$(date '+%Y%m%d_%H%M%S')"
OUT_ZIP="${OUT_DIR}/lab_report_${STAMP}.zip"
TMP_DIR="$(mktemp -d /tmp/ws_lab_report_XXXXXX)"
trap 'rm -rf "$TMP_DIR"' EXIT

echo "正在收集 ws-robot v5.0 实验室现场黑匣子数据..."

# 1. 运行离线体检并去除 ANSI 颜色码保存
bash "${WS_DIR}/tools/lab_doctor.sh" 2>&1 | sed -r 's/\x1B\[[0-9;]*[mK]//g' > "${TMP_DIR}/01_lab_doctor.txt" || true

# 2. 系统与环境快照
{
    echo "=== Timestamp ==="
    date '+%Y-%m-%d %H:%M:%S %Z'
    echo ""
    echo "=== Uname ==="
    uname -a
    echo ""
    echo "=== Python & Conda ==="
    which python3 || true
    python3 --version || true
    echo "CONDA_DEFAULT_ENV=${CONDA_DEFAULT_ENV:-<none>}"
    echo ""
    echo "=== ROS_PACKAGE_PATH ==="
    echo "${ROS_PACKAGE_PATH:-<empty>}"
    echo ""
    echo "=== /dev/ttyUSB* ==="
    ls -la /dev/ttyUSB* 2>&1 || true
    echo ""
    echo "=== Active ROS / Z1 Processes ==="
    ps aux | grep -E "ros|z1_ctrl|pepper_harvest|realsense" | grep -v grep || true
} > "${TMP_DIR}/02_system_and_env.txt"

# 3. 脚本版本头与 MD5 指纹（核对小电脑两端代码是否一致）
{
    echo "=== Script MD5 Fingerprints ==="
    md5sum "${WS_DIR}/src/pepper_harvest/CMakeLists.txt" \
           "${WS_DIR}/src/pepper_harvest/scripts/"*.py \
           "${WS_DIR}/src/pepper_harvest/config/"*.yaml 2>&1 || true
    echo ""
    echo "=== Script Version Headers ==="
    for f in "${WS_DIR}/src/pepper_harvest/scripts/"*.py; do
        echo "--- $(basename "$f") ---"
        head -n 6 "$f"
    done
} > "${TMP_DIR}/03_script_versions_md5.txt"

# 4. 当前运行的 YAML 配置副本
mkdir -p "${TMP_DIR}/config"
cp -f "${WS_DIR}/src/pepper_harvest/config/"*.yaml "${TMP_DIR}/config/" 2>/dev/null || true

# 5. 若 roscore 正在运行，抓一份参数快照（2秒超时防卡死）
if command -v rosparam >/dev/null 2>&1 && command -v timeout >/dev/null 2>&1; then
    timeout 2 rosparam dump "${TMP_DIR}/04_rosparam_dump.yaml" 2>/dev/null || rm -f "${TMP_DIR}/04_rosparam_dump.yaml"
fi

# 6. 最新 ROS 日志 (~/.ros/log/latest/*.log，单文件最大保留末尾 500KB 防撑爆)
ROS_LATEST="${HOME}/.ros/log/latest"
if [ -d "$ROS_LATEST" ]; then
    mkdir -p "${TMP_DIR}/ros_logs"
    for lf in "${ROS_LATEST}"/*.log; do
        [ -f "$lf" ] || continue
        tail -c 512000 "$lf" > "${TMP_DIR}/ros_logs/$(basename "$lf")" 2>/dev/null || true
    done
fi

# 7. 最近 10 个角速度监测 CSV 实验数据
CSV_DIR="/tmp/z1_velocity_logs"
if [ -d "$CSV_DIR" ]; then
    mkdir -p "${TMP_DIR}/velocity_csv"
    ls -1t "${CSV_DIR}"/*.csv 2>/dev/null | head -n 10 | while IFS= read -r cf; do
        cp -f "$cf" "${TMP_DIR}/velocity_csv/" 2>/dev/null || true
    done
fi

# 8. v5.0 视觉黑匣子截图与扫描汇总 JSON (/tmp/ws_robot_snapshots)
SNAP_DIR="/tmp/ws_robot_snapshots"
if [ -d "$SNAP_DIR" ]; then
    mkdir -p "${TMP_DIR}/snapshots"
    cp -f "${SNAP_DIR}"/*.jpg "${SNAP_DIR}"/*.json "${TMP_DIR}/snapshots/" 2>/dev/null || true
fi

# 9. 使用 Python 内置 zipfile 打包（不依赖系统 zip 命令）
python3 - "$TMP_DIR" "$OUT_ZIP" << 'PYEOF'
import os, sys, zipfile

src_dir, out_zip = sys.argv[1], sys.argv[2]
with zipfile.ZipFile(out_zip, "w", compression=zipfile.ZIP_DEFLATED) as zf:
    for root, dirs, files in os.walk(src_dir):
        dirs.sort()
        for fn in sorted(files):
            fp = os.path.join(root, fn)
            rel = os.path.relpath(fp, src_dir)
            zf.write(fp, rel)
print(f"[OK] 黑匣子已生成: {out_zip} ({os.path.getsize(out_zip)} bytes)")
PYEOF

echo "请务必把上面的 ${OUT_ZIP} 拷进 U 盘带回来发给我，即可 100% 还原实验室现场！"
