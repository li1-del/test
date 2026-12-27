#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
扇形圆弧主动视角规划器 & 20cm 剪刀 TCP 偏置解算模块 (v4.7: 远距无碰扇形 + 完整平移偏置反推法兰)

核心升级 (v4)：
1. v2/v3 只补偿了手眼旋转 R_flange_cam，未扣除手眼平移 t_flange_cam ([+7.8cm, +13.9cm, -0.6cm])；
2. v4 直接让【相机真实光心】沿扇形圆弧扫过辣椒并正对目标，再通过
       p_flange = p_cam - R_base_flange @ t_flange_cam
   精确反推出法兰位置：既保证辣椒始终稳居画面正中央，又自动把法兰往底座方向拉近约 8cm、
   往中轴线拉回约 14cm，让 5 个扇形点全部落在 Z1 最舒适的工作区！
"""

import math
from typing import Dict, List, Optional, Tuple

import numpy as np


def _normalize(v: np.ndarray, eps: float = 1e-9) -> np.ndarray:
    n = np.linalg.norm(v)
    if n < eps:
        raise ValueError("零向量无法归一化")
    return v / n


def rotation_matrix_to_quaternion(R: np.ndarray) -> np.ndarray:
    """将 3x3 旋转矩阵转换为 [x, y, z, w] 四元数。"""
    trace = np.trace(R)
    if trace > 0.0:
        s = 0.5 / math.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return _normalize(np.array([x, y, z, w], dtype=np.float64))


def build_flange_x_look_at_rotation(flange_pos: np.ndarray, target_pos: np.ndarray) -> np.ndarray:
    """构造宇树 Z1 法兰前向 (+X 轴) 指向 target_pos、+Z 轴尽量朝上的自然旋转矩阵。"""
    x_axis = _normalize(target_pos - flange_pos)
    world_up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    if abs(np.dot(x_axis, world_up)) > 0.98:
        world_up = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    y_axis = _normalize(np.cross(world_up, x_axis))
    z_axis = _normalize(np.cross(x_axis, y_axis))
    return np.column_stack((x_axis, y_axis, z_axis))


def build_camera_look_at_flange_rotation(
    cam_pos: np.ndarray,
    target_pos: np.ndarray,
    R_flange_cam: Optional[np.ndarray] = None,
) -> np.ndarray:
    """
    已知手眼标定旋转矩阵 R_flange_cam（相机光学系 +Z 朝前、+X 朝右、+Y 朝下）：
    构造期望相机朝向 R_base_cam_des 使相机光轴 +Z_cam 精确对准 target_pos 且画面保持正立，
    再反推出法兰在基坐标系下的旋转矩阵:
        R_base_flange = R_base_cam_des @ R_flange_cam.T
    """
    if R_flange_cam is None:
        return build_flange_x_look_at_rotation(cam_pos, target_pos)

    z_cam = _normalize(target_pos - cam_pos)
    world_up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    if abs(np.dot(z_cam, world_up)) > 0.98:
        world_up = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    x_cam = _normalize(np.cross(z_cam, world_up))
    y_cam = _normalize(np.cross(z_cam, x_cam))
    R_base_cam = np.column_stack((x_cam, y_cam, z_cam))
    return R_base_cam @ np.asarray(R_flange_cam, dtype=np.float64).T


def generate_fan_arc_viewpoints(
    pepper_center: np.ndarray,
    current_ee_pos: np.ndarray,
    num_points: int = 5,
    angle_span_deg: float = 50.0,
    radius_override: float = None,
    min_radius: float = 0.36,
    max_radius: float = 0.48,
    min_z: float = 0.18,
    max_z: float = 0.52,
    R_flange_cam: Optional[np.ndarray] = None,
    t_flange_cam: Optional[np.ndarray] = None,
    current_cam_pos: Optional[np.ndarray] = None,
) -> List[Dict]:
    """
    以 pepper_center 为扇形圆心，向当前观测点方向生成均匀分布的圆弧视点。
    当提供 t_flange_cam 时，圆弧直接定义在【相机真实光心】上，再通过
        p_flange = p_cam - R_base_flange @ t_flange_cam
    精确反推法兰位姿，确保辣椒居中且法兰更靠近工作区中心。
    """
    p_red = np.asarray(pepper_center, dtype=np.float64)
    p_ref = (
        np.asarray(current_cam_pos, dtype=np.float64)
        if current_cam_pos is not None
        else np.asarray(current_ee_pos, dtype=np.float64)
    )
    t_fc = np.asarray(t_flange_cam, dtype=np.float64) if t_flange_cam is not None else None

    radial_vec = p_ref - p_red
    horiz_vec = np.array([radial_vec[0], radial_vec[1], 0.0], dtype=np.float64)
    horiz_norm = float(np.linalg.norm(horiz_vec))

    if horiz_norm < 1e-4:
        horiz_dir = np.array([-1.0, 0.0, 0.0], dtype=np.float64)
        radius = radius_override if radius_override is not None else 0.25
    else:
        horiz_dir = horiz_vec / horiz_norm
        radius = radius_override if radius_override is not None else horiz_norm

    radius = float(np.clip(radius, min_radius, max_radius))
    base_yaw = math.atan2(horiz_dir[1], horiz_dir[0])
    target_z = float(np.clip(p_ref[2], min_z, max_z))

    if num_points <= 1:
        angles_deg = [0.0]
    else:
        angles_deg = np.linspace(-angle_span_deg / 2.0, angle_span_deg / 2.0, num_points).tolist()

    viewpoints = []
    for ang_deg in angles_deg:
        theta = base_yaw + math.radians(ang_deg)
        p_arc = np.array(
            [
                p_red[0] + radius * math.cos(theta),
                p_red[1] + radius * math.sin(theta),
                target_z,
            ],
            dtype=np.float64,
        )
        R = build_camera_look_at_flange_rotation(p_arc, p_red, R_flange_cam=R_flange_cam)
        if t_fc is not None:
            flange_pos = p_arc - R @ t_fc
        else:
            flange_pos = p_arc

        quat = rotation_matrix_to_quaternion(R)
        viewpoints.append(
            {
                "angle_deg": round(float(ang_deg), 2),
                "position": flange_pos,
                "cam_position": p_arc,
                "quaternion": quat,
                "rotation_matrix": R,
            }
        )
    return viewpoints


def compute_flange_poses_for_stem(
    stem_pos: np.ndarray,
    approach_from_pos: np.ndarray,
    tcp_offset: np.ndarray,
    pre_cut_backoff: float = 0.06,
) -> Tuple[Dict, Dict]:
    """
    已知果梗 3D 坐标 stem_pos、靠近方向起点 approach_from_pos 和剪刀 TCP 偏置 (如 [0.20, 0, 0])，
    计算两个末端法兰目标位姿（法兰 +X 轴沿剪刀方向对准果梗）：
      1. pre_cut_pose: 刀口停在果梗前方 pre_cut_backoff 米处
      2. cut_pose:     刀口中心精确落在 stem_pos 处（法兰距果梗 20cm）
    """
    p_stem = np.asarray(stem_pos, dtype=np.float64)
    p_from = np.asarray(approach_from_pos, dtype=np.float64)
    offset = np.asarray(tcp_offset, dtype=np.float64)

    R = build_flange_x_look_at_rotation(p_from, p_stem)
    quat = rotation_matrix_to_quaternion(R)

    flange_cut_pos = p_stem - R @ offset
    approach_unit = R[:, 0]
    flange_pre_cut_pos = flange_cut_pos - pre_cut_backoff * approach_unit

    pre_cut_pose = {"position": flange_pre_cut_pos, "quaternion": quat, "rotation_matrix": R}
    cut_pose = {"position": flange_cut_pos, "quaternion": quat, "rotation_matrix": R}
    return pre_cut_pose, cut_pose


if __name__ == "__main__":
    # 使用真实手眼矩阵与实验室 forward 姿态实测坐标做单元测试
    T_fc_real = np.array(
        [
            [0.15265644988231927, 0.2405163463164939, 0.9585655405155621, 0.07842139506732312],
            [-0.9323107497416525, -0.2867268330120796, 0.220418667873257, 0.13873168889206525],
            [0.3278607543233634, -0.9273292890798978, 0.18046527474582819, -0.005762468240111462],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )
    R_fc_real = T_fc_real[:3, :3]
    t_fc_real = T_fc_real[:3, 3]
    ee_forward = np.array([0.369, 0.001, 0.416])
    cam_forward = ee_forward + t_fc_real
    pepper = np.array([0.703, 0.270, 0.459])  # 实验室实测 z_cam=0.28m

    vps = generate_fan_arc_viewpoints(
        pepper_center=pepper,
        current_ee_pos=ee_forward,
        current_cam_pos=cam_forward,
        num_points=5,
        angle_span_deg=44.0,
        R_flange_cam=R_fc_real,
        t_flange_cam=t_fc_real,
    )
    print("=== 扇形圆弧采样点（v4 相机光心居中 + 完整手眼平移补偿）===")
    for idx, vp in enumerate(vps):
        pos = vp["position"]
        actual_cam = pos + vp["rotation_matrix"] @ t_fc_real
        actual_z_cam = (vp["rotation_matrix"] @ R_fc_real)[:, 2]
        dot = float(np.dot(actual_z_cam, _normalize(pepper - actual_cam)))
        r_xy = float(np.hypot(pos[0], pos[1]))
        print(
            f"  点 {idx+1} (角 {vp['angle_deg']:+5.1f}°): "
            f"flange=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}), r_xy={r_xy:.3f}m, 相机真对准度={dot:.4f}"
        )

    stem = pepper + np.array([0.0, 0.0, 0.04])
    pre_p, cut_p = compute_flange_poses_for_stem(
        stem_pos=stem,
        approach_from_pos=vps[2]["position"],
        tcp_offset=np.array([0.20, 0.0, 0.0]),
        pre_cut_backoff=0.06,
    )
    print("\n=== 20cm 剪刀 TCP 偏置与树冠净空验证 ===")
    print("  法兰到果梗距离:", f"{np.linalg.norm(stem - cut_p['position']):.3f} m (应为 0.200 m)")
    min_tip_clear = min(
        float(np.linalg.norm(pepper - (vp["position"] + vp["rotation_matrix"] @ np.array([0.20, 0.0, 0.0]))))
        for vp in vps
    )
    print(f"  扫描全程 20cm 剪刀尖距辣椒中心最小安全净空: {min_tip_clear:.3f} m (建议 >= 0.20 m)")
