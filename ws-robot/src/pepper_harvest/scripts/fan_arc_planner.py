#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
扇形圆弧主动视角规划器 & 19cm 剪刀 TCP 偏置解算模块 (v5.0: 自动正视目标高度 + 19cm 剪刀无碰净空)

v5.0 核心升级：
1. 新增 align_z_to_pepper=True：扇形圆弧相机高度自动对齐目标辣椒高度 pepper_center[2]
   （安全钳位在 [min_z, max_z]），彻底解决旧版从下往上仰视辣椒的问题！
2. 保留完整手眼平移反推 p_flange = p_cam - R_base_flange @ t_flange_cam，
   适配新实测 D435i 手眼偏置 [+3.25, +2.40, +7.40] cm 与 19cm 剪刀 TCP。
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
    angle_span_deg: float = 44.0,
    radius_override: float = None,
    min_radius: float = 0.41,
    max_radius: float = 0.50,
    min_z: float = 0.22,
    max_z: float = 0.52,
    R_flange_cam: Optional[np.ndarray] = None,
    t_flange_cam: Optional[np.ndarray] = None,
    current_cam_pos: Optional[np.ndarray] = None,
    align_z_to_pepper: bool = True,
) -> List[Dict]:
    """
    以 pepper_center 为扇形圆心，向当前观测点方向生成均匀分布的圆弧视点。
    - align_z_to_pepper=True 时，圆弧相机高度自动对齐目标辣椒高度 pepper_center[2]（正视辣椒）；
    - 当提供 t_flange_cam 时，圆弧直接定义在【相机真实光心】上，再通过
          p_flange = p_cam - R_base_flange @ t_flange_cam
      精确反推法兰位姿，确保辣椒居中且剪刀尖全程保持在最外层枝叶安全净空外。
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
        radius = radius_override if radius_override is not None else min_radius
    else:
        horiz_dir = horiz_vec / horiz_norm
        radius = radius_override if radius_override is not None else horiz_norm

    radius = float(np.clip(radius, min_radius, max_radius))
    base_yaw = math.atan2(horiz_dir[1], horiz_dir[0])
    desired_z = p_red[2] if align_z_to_pepper else p_ref[2]
    target_z = float(np.clip(desired_z, min_z, max_z))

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
    已知果梗中段 3D 坐标 stem_pos（红辣椒顶端上 1.0cm）、靠近方向起点和 19cm 剪刀 TCP 偏置，
    计算两个末端法兰目标位姿（法兰 +X 轴沿剪刀方向对准果梗）：
      1. pre_cut_pose: 刀口停在果梗前方 pre_cut_backoff 米处
      2. cut_pose:     刀口中心精确落在 stem_pos 处（法兰距果梗 19cm）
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
    # 使用新实测手眼偏置 [+3.25, +2.40, +7.40]cm + overview 位姿 + 地面辣椒做全高度单元测试
    R_fc_real = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    t_fc_real = np.array([0.0325, 0.0240, 0.0740])
    ee_overview = np.array([0.260, 0.000, 0.245])
    cam_overview = ee_overview + t_fc_real

    for label, pepper in [
        ("低位辣椒 (离地55cm, Z=0.215m)", np.array([0.750, 0.050, 0.215])),
        ("中位辣椒 (离地65cm, Z=0.315m)", np.array([0.750, 0.050, 0.315])),
        ("高位辣椒 (离地78cm, Z=0.445m)", np.array([0.750, 0.050, 0.445])),
    ]:
        vps = generate_fan_arc_viewpoints(
            pepper_center=pepper,
            current_ee_pos=ee_overview,
            current_cam_pos=cam_overview,
            num_points=5,
            angle_span_deg=44.0,
            min_radius=0.41,
            max_radius=0.50,
            min_z=0.22,
            max_z=0.52,
            R_flange_cam=R_fc_real,
            t_flange_cam=t_fc_real,
            align_z_to_pepper=True,
        )
        min_tip_clear = min(
            float(np.linalg.norm(pepper - (vp["position"] + vp["rotation_matrix"] @ np.array([0.19, 0.0, 0.0]))))
            for vp in vps
        )
        min_flange_z = min(float(vp["position"][2]) for vp in vps)
        cam_z = vps[2]["cam_position"][2]
        print(
            f"[{label}] 相机正视高度={cam_z*100:.1f}cm, 最低法兰Z={min_flange_z*100:.1f}cm (>14cm), "
            f"19cm剪刀尖距辣椒最小净空={min_tip_clear*100:.1f}cm (>=25cm)"
        )
