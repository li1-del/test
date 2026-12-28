#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
View-to-Cut 扫掠物理工具走廊 (PTC) 评估与视-物耦合打分纯 Python 核心库 (v6.0.0)

核心科学贡献（不依赖 ROS，可在云端沙箱和 Jetson 上直接单元测试）：
1. evaluate_swept_tool_corridor():
   沿 pre-cut -> cut 直线推进入刀路径，构建 19 cm 剪刀（刀片段 + 步进电机腕部段）的 3D 扫掠包络，
   将其逐站投影到 D435i 对齐深度图上，输出：
   - corridor_clear_ratio (A_sweep): 经深度确认无前景障碍占用的比例 [0, 1]
   - corridor_unknown_ratio (u_unknown): 走廊内缺失/无效深度 (0 或 NaN) 的比例 [0, 1]（保守扣分，绝不乐观判通！）
   - corridor_min_clearance_m (d_min): 走廊内有效前景像素的鲁棒最小净空 (10th 百分位, m)
   - latency_ms: 单次评估真实耗时 (ms)
2. score_view_to_cut_candidate():
   结合硬可行性门控 (IK + 走廊通透 + 未知率 + 最小净空 + 可见像素) 与归一化视-物耦合效用函数 U_VC(v, p)，
   支持论文消融实验一键调节各项权重。
"""

import math
import time
from typing import Dict, List, Optional, Tuple

import numpy as np


def evaluate_swept_tool_corridor(
    depth_m: Optional[np.ndarray],
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    stem_cam_pt: Optional[np.ndarray],
    pre_cut_backoff_m: float = 0.06,
    tcp_length_m: float = 0.19,
    corridor_radius_m: float = 0.025,
    wrist_radius_m: float = 0.045,
    depth_margin_m: float = 0.015,
    min_depth_m: float = 0.10,
    max_depth_m: float = 1.20,
    num_stations: int = 10,
) -> Dict[str, float]:
    """
    在当前视角相机坐标系下评估 19 cm 剪刀从 pre-cut 推进到 stem_cam_pt 的 3D 扫掠物理工具走廊 (PTC)。

    相机坐标系 (Optical Frame): +X 右, +Y 下, +Z 前 (光轴方向)。
    工具沿相机光轴近似从 (stem_cam_pt - [0, 0, pre_cut_backoff_m + tcp_length_m]) 推进至 stem_cam_pt。
    """
    t0 = time.perf_counter()

    if (
        depth_m is None
        or stem_cam_pt is None
        or fx <= 1e-6
        or fy <= 1e-6
        or depth_m.ndim != 2
        or depth_m.size == 0
    ):
        return {
            "corridor_clear_ratio": 0.0,
            "corridor_min_clearance_m": 0.0,
            "corridor_unknown_ratio": 1.0,
            "latency_ms": round((time.perf_counter() - t0) * 1000.0, 3),
        }

    h, w = depth_m.shape
    stem_pt = np.asarray(stem_cam_pt, dtype=np.float64).reshape(3)
    z_stem = float(stem_pt[2])
    if not math.isfinite(z_stem) or z_stem <= min_depth_m:
        return {
            "corridor_clear_ratio": 0.0,
            "corridor_min_clearance_m": 0.0,
            "corridor_unknown_ratio": 1.0,
            "latency_ms": round((time.perf_counter() - t0) * 1000.0, 3),
        }

    # 扫掠区间：从果梗前方约 (pre_cut_backoff_m + 0.55 * tcp_length_m) 的刀体/腕部前沿到果梗点
    # 剪刀从相机前方探出约 15.75cm，重点检查果梗前方的实际枝叶碰撞带 [z_near, z_stem]
    sweep_len = max(0.04, float(pre_cut_backoff_m) + 0.55 * float(tcp_length_m))
    z_near = max(min_depth_m + 0.02, z_stem - sweep_len)
    if z_near >= z_stem - 0.01:
        z_near = max(min_depth_m, z_stem - 0.04)

    # 归一化进刀轴向（从相机光心指向果梗点）
    norm_stem = float(np.linalg.norm(stem_pt))
    axis = stem_pt / max(norm_stem, 1e-6)

    # 构造垂直于进刀轴的局部正交基 (e1, e2)
    up = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    if abs(float(np.dot(axis, up))) > 0.95:
        up = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    e1 = np.cross(up, axis)
    e1 /= max(float(np.linalg.norm(e1)), 1e-6)
    e2 = np.cross(axis, e1)

    # 沿进刀走廊采样 (站点数 x 截面采样点)：中心 + 内环 4 点 + 外环 8 点 = 13 点/站
    ring_offsets = [(0.0, 0.0)]
    for ang in (0.0, 0.5 * math.pi, math.pi, 1.5 * math.pi):
        ring_offsets.append((0.5 * math.cos(ang), 0.5 * math.sin(ang)))
    for k in range(8):
        ang = k * (0.25 * math.pi)
        ring_offsets.append((math.cos(ang), math.sin(ang)))

    stations = max(4, int(num_stations))
    n_total = 0
    n_unknown = 0
    n_clear = 0
    clearances: List[float] = []

    for s_idx in range(stations):
        # frac=0 靠近果梗刀尖段（半径 corridor_radius_m），frac=1 靠近腕部/步进电机段（半径 wrist_radius_m）
        frac = s_idx / float(max(1, stations - 1))
        dist_back = frac * (z_stem - z_near)
        center_3d = stem_pt - dist_back * axis
        z_c = float(center_3d[2])
        if z_c <= min_depth_m:
            continue

        # 前段 60% 为剪刀刀片包络，后段平滑过渡到步进电机/腕部包络
        radius = corridor_radius_m if frac < 0.6 else (
            corridor_radius_m + (wrist_radius_m - corridor_radius_m) * ((frac - 0.6) / 0.4)
        )

        for rx, ry in ring_offsets:
            p3d = center_3d + (rx * radius) * e1 + (ry * radius) * e2
            pz = float(p3d[2])
            if pz <= 1e-4:
                continue
            u = int(round(float(p3d[0]) * fx / pz + cx))
            v = int(round(float(p3d[1]) * fy / pz + cy))
            n_total += 1
            if u < 0 or u >= w or v < 0 or v >= h:
                # 扫掠包络越出画面边界，按未知深度保守计入
                n_unknown += 1
                continue

            d_obs = float(depth_m[v, u])
            if (not math.isfinite(d_obs)) or d_obs <= min_depth_m or d_obs >= max_depth_m:
                n_unknown += 1
                continue

            # 正值表示观测表面在走廊点之后（无遮挡，越正越宽敞）；负值表示前景枝叶挡在走廊前方
            clr = d_obs - pz
            clearances.append(clr)
            if clr >= -float(depth_margin_m):
                n_clear += 1

    if n_total == 0:
        return {
            "corridor_clear_ratio": 0.0,
            "corridor_min_clearance_m": 0.0,
            "corridor_unknown_ratio": 1.0,
            "latency_ms": round((time.perf_counter() - t0) * 1000.0, 3),
        }

    clear_ratio = float(n_clear) / float(n_total)
    unknown_ratio = float(n_unknown) / float(n_total)
    if clearances:
        # 10th 百分位作为鲁棒最小净空，防单点飞点噪声干扰，同时如实反映真实前景碰撞
        min_clr = float(np.percentile(np.asarray(clearances, dtype=np.float64), 10.0))
        min_clr = max(0.0, min_clr)
    else:
        min_clr = 0.0

    return {
        "corridor_clear_ratio": round(clear_ratio, 4),
        "corridor_min_clearance_m": round(min_clr, 4),
        "corridor_unknown_ratio": round(unknown_ratio, 4),
        "latency_ms": round((time.perf_counter() - t0) * 1000.0, 3),
    }


def score_view_to_cut_candidates(
    records: List[Dict],
    weights: Optional[Dict[str, float]] = None,
    gates: Optional[Dict[str, float]] = None,
    enable_vtc: bool = True,
) -> Tuple[int, List[Dict]]:
    """
    对一组扇形候选视角执行 View-to-Cut 硬可行性门控与效用打分 U_VC(v, p)。

    每个 record 至少包含：
      - angle_deg: float
      - red_pixels: int
      - stem_roi_clear: float (0..1 或 <0 表示不可用)
      - corridor_clear_ratio: float (0..1)
      - corridor_min_clearance_m: float (>=0)
      - corridor_unknown_ratio: float (0..1)
      - motion_cost_rad: float (可选，关节位移代价)
      - ik_ok: bool (可选，默认 True)

    返回 (best_index, enriched_records)。
    """
    if not records:
        raise ValueError("records 不能为空")

    w_cfg = {
        "weight_visibility": 0.35,
        "weight_stem_clear": 0.20,
        "weight_corridor_clear": 0.30,
        "weight_clearance": 0.15,
        "weight_unknown_penalty": 0.25,
        "weight_motion_cost": 0.05,
    }
    if weights:
        w_cfg.update(weights)

    g_cfg = {
        "min_corridor_clear_ratio": 0.55,
        "max_corridor_unknown_ratio": 0.45,
        "min_corridor_clearance_m": 0.015,
        "min_visibility_pixels": 80,
    }
    if gates:
        g_cfg.update(gates)

    max_vis = max(1, max(int(r.get("red_pixels", 0)) for r in records))
    max_mot = max(1e-6, max(float(r.get("motion_cost_rad", 0.0)) for r in records))

    enriched: List[Dict] = []
    for rec in records:
        item = dict(rec)
        vis_px = int(item.get("red_pixels", 0))
        stem_clr = float(item.get("stem_roi_clear", 0.0))
        if stem_clr < 0.0:
            stem_clr = 0.0
        corr_clr = float(item.get("corridor_clear_ratio", 0.0))
        corr_unk = float(item.get("corridor_unknown_ratio", 1.0))
        min_clr_m = float(item.get("corridor_min_clearance_m", 0.0))
        mot_rad = float(item.get("motion_cost_rad", 0.0))
        ik_ok = bool(item.get("ik_ok", True))

        vis_norm = float(vis_px) / float(max_vis)
        clr_norm = min(1.0, max(0.0, min_clr_m / 0.10))
        mot_norm = mot_rad / max_mot if max_mot > 1e-5 else 0.0

        reasons: List[str] = []
        if not ik_ok:
            reasons.append("IK不可达")
        if vis_px < int(g_cfg["min_visibility_pixels"]):
            reasons.append(f"可见像素不足({vis_px}<{int(g_cfg['min_visibility_pixels'])})")
        if enable_vtc:
            if corr_clr < float(g_cfg["min_corridor_clear_ratio"]):
                reasons.append(f"走廊通透率不足({corr_clr:.2f}<{float(g_cfg['min_corridor_clear_ratio']):.2f})")
            if corr_unk > float(g_cfg["max_corridor_unknown_ratio"]):
                reasons.append(f"未知深度过高({corr_unk:.2f}>{float(g_cfg['max_corridor_unknown_ratio']):.2f})")
            if min_clr_m < float(g_cfg["min_corridor_clearance_m"]):
                reasons.append(f"最小净空不足({min_clr_m*100:.1f}cm<{float(g_cfg['min_corridor_clearance_m'])*100:.1f}cm)")

        feasible = len(reasons) == 0
        if enable_vtc:
            utility = (
                float(w_cfg["weight_visibility"]) * vis_norm
                + float(w_cfg["weight_stem_clear"]) * stem_clr
                + float(w_cfg["weight_corridor_clear"]) * corr_clr
                + float(w_cfg["weight_clearance"]) * clr_norm
                - float(w_cfg["weight_unknown_penalty"]) * corr_unk
                - float(w_cfg["weight_motion_cost"]) * mot_norm
            )
        else:
            # 消融模式：纯红像素基线
            utility = vis_norm

        item["feasible"] = feasible
        item["infeasible_reasons"] = reasons
        item["utility_vc"] = round(float(utility), 4)
        enriched.append(item)

    # 优先从通过全部硬门控的可行视点中选 utility_vc 最高者；若全部未过门控，按 utility_vc 软降级并保留 feasible=False
    feasible_indices = [i for i, it in enumerate(enriched) if it["feasible"]]
    pool = feasible_indices if feasible_indices else list(range(len(enriched)))
    best_idx = max(pool, key=lambda i: (enriched[i]["utility_vc"], int(enriched[i].get("red_pixels", 0))))
    return best_idx, enriched
