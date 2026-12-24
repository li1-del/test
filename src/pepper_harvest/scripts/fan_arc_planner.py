#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
扇形圆弧主动视角规划器 & 剪刀 TCP 偏置解算模块 (纯几何模块，可独立单测)

核心思想（严格对应论文粗定位方案）：
1. 以首次发现的辣椒红色像素 3D 点 P_red 作为扇形圆心；
2. 沿 P_red 指向当前机械臂末端的方向作为扇形中心轴，在 [-span/2, +span/2] 范围内
   均匀生成 N 个圆弧采样点（默认 5 个点）；
3. 每个采样点附带 Look-at 姿态矩阵，确保眼在手上的相机光轴始终朝向 P_red；
4. 提供剪刀 TCP (20cm) 到末端法兰位姿的逆向偏置计算，以及预剪切点计算。
"""

import math
from typing import Dict, List, Tuple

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


def build_look_at_rotation(cam_pos: np.ndarray, target_pos: np.ndarray) -> np.ndarray:
    """
    构造 Look-at 旋转矩阵 (3x3)：
    假设工具/相机 +Z 轴指向目标 target_pos，世界 +Z 为上方向。
    """
    z_axis = _normalize(target_pos - cam_pos)
    world_up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    if abs(np.dot(z_axis, world_up)) > 0.98:
        world_up = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    x_axis = _normalize(np.cross(world_up, z_axis))
    y_axis = _normalize(np.cross(z_axis, x_axis))
    return np.column_stack((x_axis, y_axis, z_axis))


def generate_fan_arc_viewpoints(
    pepper_center: np.ndarray,
    current_ee_pos: np.ndarray,
    num_points: int = 5,
    angle_span_deg: float = 60.0,
    radius_override: float = None,
    min_radius: float = 0.18,
    max_radius: float = 0.45,
) -> List[Dict]:
    """
    以 pepper_center 为圆心，向 current_ee_pos 方向生成均匀分布的扇形圆弧视点。
    返回列表，每个元素包含:
      - angle_deg: 相对中心轴的偏航角 (度)
      - position: [x, y, z] (米，基坐标系)
      - quaternion: [qx, qy, qz, qw] (朝向 pepper_center)
    """
    p_red = np.asarray(pepper_center, dtype=np.float64)
    p_ee = np.asarray(current_ee_pos, dtype=np.float64)

    radial_vec = p_ee - p_red
    # 水平投影决定扇形主平面，保持与当前末端一致的高度差 dz
    dz = float(radial_vec[2])
    horiz_vec = np.array([radial_vec[0], radial_vec[1], 0.0], dtype=np.float64)
    horiz_norm = float(np.linalg.norm(horiz_vec))

    if horiz_norm < 1e-4:
        # 若末端正好在辣椒正上方，默认朝基座 -X 方向展开扇形
        horiz_dir = np.array([-1.0, 0.0, 0.0], dtype=np.float64)
        radius = radius_override if radius_override is not None else 0.30
    else:
        horiz_dir = horiz_vec / horiz_norm
        radius = radius_override if radius_override is not None else horiz_norm

    radius = float(np.clip(radius, min_radius, max_radius))
    base_yaw = math.atan2(horiz_dir[1], horiz_dir[0])

    if num_points <= 1:
        angles_deg = [0.0]
    else:
        angles_deg = np.linspace(-angle_span_deg / 2.0, angle_span_deg / 2.0, num_points).tolist()

    viewpoints = []
    for ang_deg in angles_deg:
        theta = base_yaw + math.radians(ang_deg)
        pos = np.array(
            [
                p_red[0] + radius * math.cos(theta),
                p_red[1] + radius * math.sin(theta),
                p_red[2] + dz,
            ],
            dtype=np.float64,
        )
        R = build_look_at_rotation(pos, p_red)
        quat = rotation_matrix_to_quaternion(R)
        viewpoints.append(
            {
                "angle_deg": round(float(ang_deg), 2),
                "position": pos,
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
    已知果梗 3D 坐标 stem_pos、靠近方向起点 approach_from_pos 和剪刀 TCP 偏置 (例如 [0, 0, 0.20])，
    计算两个末端法兰目标位姿：
      1. pre_cut_pose: 刀口停在果梗前方 pre_cut_backoff 米处（张开剪刀准备直线推进）
      2. cut_pose:     刀口中心精确落在 stem_pos 处（法兰停在剪刀长度 20cm 之前）
    """
    p_stem = np.asarray(stem_pos, dtype=np.float64)
    p_from = np.asarray(approach_from_pos, dtype=np.float64)
    offset = np.asarray(tcp_offset, dtype=np.float64)

    R = build_look_at_rotation(p_from, p_stem)
    quat = rotation_matrix_to_quaternion(R)

    # P_tcp = P_flange + R @ tcp_offset  =>  P_flange = P_stem - R @ tcp_offset
    flange_cut_pos = p_stem - R @ offset
    approach_unit = R[:, 2]  # +Z 为靠近果梗方向
    flange_pre_cut_pos = flange_cut_pos - pre_cut_backoff * approach_unit

    pre_cut_pose = {"position": flange_pre_cut_pos, "quaternion": quat}
    cut_pose = {"position": flange_cut_pos, "quaternion": quat}
    return pre_cut_pose, cut_pose


if __name__ == "__main__":
    # 独立单元测试：验证扇形圆弧采样与 20cm 剪刀 TCP 解算
    pepper = np.array([0.55, 0.05, 0.28])
    ee_now = np.array([0.25, 0.05, 0.30])
    vps = generate_fan_arc_viewpoints(pepper, ee_now, num_points=5, angle_span_deg=60.0)
    print("=== 扇形圆弧采样点 (共 {} 个) ===".format(len(vps)))
    for idx, vp in enumerate(vps):
        pos = vp["position"]
        dist = np.linalg.norm(pos[:2] - pepper[:2])
        print(
            f"  点 {idx+1} (角 {vp['angle_deg']:+6.1f}°): "
            f"pos=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}), 水平半径={dist:.3f}m"
        )

    stem = pepper + np.array([0.0, 0.0, 0.04])
    pre_p, cut_p = compute_flange_poses_for_stem(
        stem_pos=stem,
        approach_from_pos=vps[2]["position"],
        tcp_offset=np.array([0.0, 0.0, 0.20]),
        pre_cut_backoff=0.06,
    )
    print("\n=== 20cm 剪刀 TCP 偏置解算验证 ===")
    print("  果梗坐标:      ", np.round(stem, 3))
    print("  预剪切法兰坐标:", np.round(pre_p["position"], 3))
    print("  剪切法兰坐标:  ", np.round(cut_p["position"], 3))
    print("  法兰到果梗距离:", f"{np.linalg.norm(stem - cut_p['position']):.3f} m (应为 0.200 m)")
