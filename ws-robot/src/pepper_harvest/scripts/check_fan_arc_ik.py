#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
只读安全体检脚本 (v6.0.0)：绝不移动真机！
用于在真正让机械臂动起来之前，实时读取 Z1 当前关节角 + 手眼矩阵 + 辣椒 3D 坐标，
运行与主控 v6.0.0 完全一致的【直达 overview 预检 + ±30° 7 点扇形 + 连续分支 IK + 20 点路径限位/奇异校验 + 19cm 剪刀尖净空】，打印逐点体检表。

用法（在已启动 z1_ctrl 与 debug_vision.launch 后）：
  rosrun pepper_harvest check_fan_arc_ik.py
  或手动指定基坐标系辣椒坐标做离线验算：
  rosrun pepper_harvest check_fan_arc_ik.py --pepper-base 0.65 0.024 0.315
"""

import argparse
import os
import sys
import time

import numpy as np
import yaml

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIR in sys.path:
    sys.path.remove(SCRIPT_DIR)
sys.path.insert(0, SCRIPT_DIR)

from fan_arc_planner import generate_fan_arc_viewpoints
from z1_controller_adapter import quaternion_to_rotation_matrix


def load_yaml(path: str):
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def main():
    parser = argparse.ArgumentParser(description="宇树 Z1 扇形圆弧只读 IK/奇异/限位体检脚本（不移动真机）")
    parser.add_argument(
        "--pepper-base",
        nargs=3,
        type=float,
        default=None,
        help="可选：直接输入基坐标系 link00 辣椒 3D 坐标 (x y z，单位米)，不依赖相机话题",
    )
    args = parser.parse_args()

    pkg_dir = os.path.dirname(SCRIPT_DIR)
    robot_cfg = load_yaml(os.path.join(pkg_dir, "config", "robot_params.yaml"))
    hand_eye_cfg = load_yaml(os.path.join(pkg_dir, "config", "hand_eye_calibration.yaml"))

    sdk_lib_path = robot_cfg["robot"].get("z1_sdk_lib_path", "/home/mina/mina/z1_sdk/lib")
    if sdk_lib_path not in sys.path:
        sys.path.insert(0, sdk_lib_path)

    try:
        import unitree_arm_interface
    except ImportError as exc:
        print(f"[错误] 无法导入 unitree_arm_interface (路径: {sdk_lib_path}): {exc}")
        sys.exit(1)

    T_fc = np.asarray(hand_eye_cfg["hand_eye"]["T_flange_camera"], dtype=np.float64)
    R_fc = T_fc[:3, :3]
    t_fc = T_fc[:3, 3]

    arm = unitree_arm_interface.ArmInterface(hasGripper=False)
    arm.loopOn()
    time.sleep(0.5)

    try:
        state = arm.getCurrentState()
        q_now = np.asarray(arm.lowstate.getQ(), dtype=np.float64).reshape(6)
        model = arm._ctrlComp.armModel
        T_bf = np.asarray(model.forwardKinematics(q_now, 6), dtype=np.float64)
        ee_now = T_bf[:3, 3]
        cam_now = (T_bf @ T_fc)[:3, 3]

        trunk_cm = float(robot_cfg["robot"].get("recommended_trunk_dist_m", 0.85)) * 100.0
        print("================ Z1 只读状态体检 v6.0.0（机械臂不会移动）================")
        print("坐标系 link00 : 原点=底座中心(顶板离地33.5cm), +X=机械臂正前方, +Y=左侧, +Z=竖直向上")
        print(f"当前 FSM 状态 : {state}")
        print(f"当前关节角 q  : {np.round(q_now, 4)}")
        print(f"当前法兰位置  : {np.round(ee_now, 4)} m (离地 {33.5 + ee_now[2]*100:.1f} cm)")
        print(f"当前相机位置  : {np.round(cam_now, 4)} m (离地 {33.5 + cam_now[2]*100:.1f} cm)")
        if float(np.linalg.norm(q_now[:3])) < 0.15:
            print("[提示] 当前处于折叠零位，v6.0.0 正式运行时将直接平滑抬升至 overview 位姿（不再前探 forward）并止抖 2.5s。")

        if args.pepper_base is not None:
            pepper_base = np.asarray(args.pepper_base, dtype=np.float64)
            print(f"使用手动输入辣椒基坐标: {np.round(pepper_base, 4)} m (r_xy={np.hypot(pepper_base[0], pepper_base[1]):.3f}m)")
        else:
            import rospy
            from geometry_msgs.msg import PointStamped

            rospy.init_node("check_fan_arc_ik", anonymous=True)
            print("正在等待 /pepper/red_target_camera 话题（最多 5 秒）...")
            msg = rospy.wait_for_message("/pepper/red_target_camera", PointStamped, timeout=5.0)
            pt_cam = np.array([msg.point.x, msg.point.y, msg.point.z, 1.0], dtype=np.float64)
            pepper_base = (T_bf @ T_fc @ pt_cam)[:3]
            print(
                f"相机系辣椒坐标: {np.round(pt_cam[:3], 4)} m (距相机 {pt_cam[2]:.2f}m) -> "
                f"基坐标系: {np.round(pepper_base, 4)} m (r_xy={np.hypot(pepper_base[0], pepper_base[1]):.3f}m)"
            )

        max_reach = float(robot_cfg["robot"].get("max_pepper_reach_m", 1.05))
        pepper_r_xy = float(np.hypot(pepper_base[0], pepper_base[1]))
        if pepper_r_xy > max_reach:
            print(f"[警告] 辣椒水平距离 r_xy={pepper_r_xy:.3f}m 超过上限 {max_reach:.2f}m，请将辣椒树干摆在 RGB 光心正前方 +X={trunk_cm:.0f}cm 处！")
        tcp_offset = np.asarray(robot_cfg["robot"].get("tcp_offset_m", [0.19, 0.0, 0.0]), dtype=np.float64)
        fan = robot_cfg["fan_arc"]
        vps = generate_fan_arc_viewpoints(
            pepper_center=pepper_base,
            current_ee_pos=ee_now,
            current_cam_pos=cam_now,
            num_points=int(fan["num_points"]),
            angle_span_deg=float(fan["angle_span_deg"]),
            min_radius=float(fan["min_radius_m"]),
            max_radius=float(fan["max_radius_m"]),
            min_z=float(fan["min_z_m"]),
            max_z=float(fan["max_z_m"]),
            R_flange_cam=R_fc,
            t_flange_cam=t_fc,
            align_z_to_pepper=bool(fan.get("align_z_to_pepper", True)),
        )

        margin = float(robot_cfg["robot"].get("joint_limit_margin_rad", 0.05))
        max_jump = float(robot_cfg["robot"].get("max_joint_jump_rad", 1.8))
        samples = int(robot_cfg["robot"].get("path_check_samples", 20))
        q_min_hw = np.asarray(model.getJointQMin(), dtype=np.float64).reshape(6)
        q_max_hw = np.asarray(model.getJointQMax(), dtype=np.float64).reshape(6)
        q_min_safe = q_min_hw + margin
        q_max_safe = q_max_hw - margin

        print(f"\n---------------- 扇形 {len(vps)} 点 (±{float(fan['angle_span_deg'])/2:.0f}°) 链式全路径体检表 ----------------")
        q_chain = q_now.copy()
        pass_cnt = 0
        for idx, vp in enumerate(vps):
            T = np.eye(4, dtype=np.float64)
            T[:3, :3] = quaternion_to_rotation_matrix(vp["quaternion"])
            T[:3, 3] = vp["position"]

            branch = "连续分支"
            ok, q_sol = model.inverseKinematics(T, q_chain, False)
            if not ok:
                branch = "全空间兜底"
                ok, q_sol = model.inverseKinematics(T, q_chain, True)

            if not ok:
                status = "FAIL: IK无解"
            else:
                q_sol = np.asarray(q_sol, dtype=np.float64).reshape(6)
                dq = float(np.max(np.abs(q_sol - q_chain)))
                if dq > max_jump:
                    status = f"FAIL: 关节跳变过大 ({dq:.2f}rad)"
                elif np.any(q_sol < q_min_safe) or np.any(q_sol > q_max_safe):
                    bad_j = int(np.argmax((q_sol < q_min_safe) | (q_sol > q_max_safe))) + 1
                    status = f"FAIL: 终点触碰 J{bad_j} 限位裕度"
                else:
                    q_min_path = np.maximum(q_min_hw, np.minimum(q_min_safe, q_chain - 0.005))
                    q_max_path = np.minimum(q_max_hw, np.maximum(q_max_safe, q_chain + 0.005))
                    bad = None
                    for i in range(1, samples + 1):
                        a = i / float(samples)
                        q_mid = (1.0 - a) * q_chain + a * q_sol
                        if np.any(q_mid < q_min_path) or np.any(q_mid > q_max_path):
                            bad_j = int(np.argmax((q_mid < q_min_path) | (q_mid > q_max_path))) + 1
                            bad = f"路径 {i}/{samples} 触碰 J{bad_j} 限位"
                            break
                        if bool(model.checkInSingularity(q_mid)):
                            bad = f"路径 {i}/{samples} 进入奇异区"
                            break
                    if bad:
                        status = f"FAIL: {bad}"
                    else:
                        status = f"PASS ({branch}, dq={dq:.2f}rad)"
                        q_chain = q_sol
                        pass_cnt += 1

            r_xy = float(np.hypot(vp["position"][0], vp["position"][1]))
            tip_pos = np.asarray(vp["position"], dtype=np.float64) + T[:3, :3] @ tcp_offset
            tip_clear = float(np.linalg.norm(tip_pos - pepper_base))
            print(
                f"  点 {idx+1} (角 {vp['angle_deg']:+5.1f}°) | flange={np.round(vp['position'], 3)} (r={r_xy:.2f}m, 剪刀尖距辣椒={tip_clear:.2f}m) | {status}"
            )
        print(f"\n体检结论: {pass_cnt}/{len(vps)} 个扇形点全路径通过校验。")
    finally:
        arm.loopOff()


if __name__ == "__main__":
    main()
