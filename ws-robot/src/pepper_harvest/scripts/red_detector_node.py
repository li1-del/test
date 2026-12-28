#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
D435i 单果 3D 锚点锁定、检测后端解耦与 View-to-Cut 扫掠走廊感知节点 (v6.0.0)

v6.0.0 核心升级：
1. 【3D 锚点重投影单果死锁 (enable_3d_target_lock)】：
   订阅 /pepper/lock_target_base (link00 3D 锚点) 与 /harvest/flange_pose (z1_sdk 50Hz FK)，
   实时将锁定辣椒重投影到当前相机画面 (u_lock, v_lock)，在门控半径与深度容差内精确匹配同一颗辣椒；
   若该辣椒在某视角完全被枝叶挡住，发布单果像素=0 且绝不跳票到旁边其他辣椒！
2. 【修复全图红像素污染与跨果链式合并 Bug】：
   /pepper/red_pixel_count 改为发布【锁定/选中单颗辣椒】的真实像素数（不再把画面里其他辣椒混在一起计数）；
   遮挡碎片合并改为严格以主种子为参考（禁止跨果链式传递合并），并加入单果物理尺寸上限 (16cm x 9cm)。
3. 【检测器后端解耦 (detector_backend: "color" | "yolo")】：
   保留高鲁棒 HSV+Lab+CLAHE 默认后端，同时预留标准 YOLO (.pt) 检测适配器，零侵入平滑接入自训练模型。
4. 【实时 19cm 扫掠物理工具走廊 (PTC) 评估】：
   调用 view_to_cut_corridor.evaluate_swept_tool_corridor() 实时发布
   /pepper/corridor_metrics ([clear_ratio, min_clearance_m, unknown_ratio, latency_ms]) 并在调试画面可视化。
"""

import math
import os
import sys
import time
from collections import deque

import cv2
import numpy as np
import rospy
import yaml
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped, PoseStamped
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32, Float32MultiArray, Int32

_SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if _SCRIPT_DIR in sys.path:
    sys.path.remove(_SCRIPT_DIR)
sys.path.insert(0, _SCRIPT_DIR)

from view_to_cut_corridor import evaluate_swept_tool_corridor


def _quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    return np.array(
        [
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
            [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
            [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
        ],
        dtype=np.float64,
    )


def _invert_se3(T: np.ndarray) -> np.ndarray:
    R = T[:3, :3]
    t = T[:3, 3]
    T_inv = np.eye(4, dtype=np.float64)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ t
    return T_inv


class RedDetectorNode:
    def __init__(self):
        rospy.init_node("red_detector_node", anonymous=False)
        self.bridge = CvBridge()

        self.rgb_topic = rospy.get_param("/vision/rgb_topic", "/camera/color/image_raw")
        self.depth_topic = rospy.get_param(
            "/vision/depth_topic", "/camera/aligned_depth_to_color/image_raw"
        )
        self.info_topic = rospy.get_param(
            "/vision/camera_info_topic", "/camera/color/camera_info"
        )
        self.flange_pose_topic = rospy.get_param("/robot/flange_pose_topic", "/harvest/flange_pose")

        # 检测后端解耦
        self.detector_backend = str(rospy.get_param("/vision/detector_backend", "color")).strip().lower()
        self.yolo_model_path = str(rospy.get_param("/vision/yolo_model_path", "")).strip()
        self.yolo_conf_threshold = float(rospy.get_param("/vision/yolo_conf_threshold", 0.35))
        self.yolo_target_class_ids = set(
            int(c) for c in rospy.get_param("/vision/yolo_target_class_ids", [0])
        )
        self.yolo_model = None
        if self.detector_backend == "yolo":
            self._init_yolo_backend()

        # 强红核心种子 HSV
        self.lower1 = np.array(rospy.get_param("/vision/hsv_red_lower_1", [0, 90, 55]), dtype=np.uint8)
        self.upper1 = np.array(rospy.get_param("/vision/hsv_red_upper_1", [9, 255, 255]), dtype=np.uint8)
        self.lower2 = np.array(rospy.get_param("/vision/hsv_red_lower_2", [168, 90, 55]), dtype=np.uint8)
        self.upper2 = np.array(rospy.get_param("/vision/hsv_red_upper_2", [180, 255, 255]), dtype=np.uint8)

        # 暗部宽松候选 HSV
        self.rel_lower1 = np.array(
            rospy.get_param("/vision/hsv_relaxed_lower_1", [0, 48, 25]), dtype=np.uint8
        )
        self.rel_upper1 = np.array(
            rospy.get_param("/vision/hsv_relaxed_upper_1", [10, 255, 255]), dtype=np.uint8
        )
        self.rel_lower2 = np.array(
            rospy.get_param("/vision/hsv_relaxed_lower_2", [166, 48, 25]), dtype=np.uint8
        )
        self.rel_upper2 = np.array(
            rospy.get_param("/vision/hsv_relaxed_upper_2", [180, 255, 255]), dtype=np.uint8
        )

        # CIE Lab + CLAHE + 红色优势门控
        self.enable_clahe = bool(rospy.get_param("/vision/enable_clahe", True))
        clahe_clip = float(rospy.get_param("/vision/clahe_clip_limit", 2.2))
        clahe_grid = int(rospy.get_param("/vision/clahe_tile_grid", 8))
        self.clahe = cv2.createCLAHE(clipLimit=clahe_clip, tileGridSize=(clahe_grid, clahe_grid))
        self.lab_a_core_min = int(rospy.get_param("/vision/lab_a_core_min", 148))
        self.lab_a_relaxed_min = int(rospy.get_param("/vision/lab_a_relaxed_min", 138))
        self.lab_l_min = int(rospy.get_param("/vision/lab_l_min", 18))
        self.red_rg_diff_min = int(rospy.get_param("/vision/red_rg_diff_min", 18))
        self.red_rb_diff_min = int(rospy.get_param("/vision/red_rb_diff_min", 12))
        self.red_rg_ratio_min = float(rospy.get_param("/vision/red_rg_ratio_min", 1.55))
        self.red_rb_ratio_min = float(rospy.get_param("/vision/red_rb_ratio_min", 1.45))

        self.min_red_pixels = int(rospy.get_param("/vision/min_red_pixels", 60))
        self.min_contour_area = float(rospy.get_param("/vision/min_contour_area", 25.0))
        self.min_depth_m = float(rospy.get_param("/vision/min_depth_m", 0.12))
        self.max_depth_m = float(rospy.get_param("/vision/max_depth_m", 0.90))

        # 光滑辣椒表皮白色高光反光空洞回填
        self.enable_specular_fill = bool(rospy.get_param("/vision/enable_specular_fill", True))
        self.specular_v_min = int(rospy.get_param("/vision/specular_v_min", 165))
        self.specular_s_max = int(rospy.get_param("/vision/specular_s_max", 105))
        self.specular_depth_tol_m = float(rospy.get_param("/vision/specular_depth_tol_m", 0.04))

        # 果梗先验兴趣区 (Stem-ROI) 与扫掠走廊 (PTC)
        self.stem_roi_h_ratio = float(rospy.get_param("/vision/stem_roi_height_ratio", 0.35))
        self.stem_roi_fg_margin_m = float(rospy.get_param("/vision/stem_roi_fg_margin_m", 0.025))
        self.corridor_eval_enabled = bool(rospy.get_param("/vision/corridor_eval_enabled", True))
        self.pre_cut_backoff_m = float(rospy.get_param("/robot/pre_cut_backoff_m", 0.06))
        tcp_off = rospy.get_param("/robot/tcp_offset_m", [0.19, 0.0, 0.0])
        self.tcp_length_m = float(tcp_off[0]) if isinstance(tcp_off, (list, tuple)) and tcp_off else 0.19
        self.corridor_radius_m = float(rospy.get_param("/view_to_cut/corridor_radius_m", 0.025))
        self.wrist_radius_m = float(rospy.get_param("/view_to_cut/wrist_radius_m", 0.045))
        self.corridor_depth_margin_m = float(rospy.get_param("/view_to_cut/corridor_depth_margin_m", 0.015))

        # 单果物理尺寸上限与 3D 锚点重投影锁定
        self.occlusion_merge_px = float(rospy.get_param("/vision/occlusion_merge_px", 45.0))
        self.occlusion_merge_depth_m = float(rospy.get_param("/vision/occlusion_merge_depth_m", 0.05))
        self.max_pepper_height_m = float(rospy.get_param("/vision/max_pepper_height_m", 0.16))
        self.max_pepper_width_m = float(rospy.get_param("/vision/max_pepper_width_m", 0.09))
        self.track_switch_ratio = float(rospy.get_param("/vision/track_switch_ratio", 1.5))
        self.enable_3d_target_lock = bool(rospy.get_param("/vision/enable_3d_target_lock", True))
        self.lock_reproj_gate_px = float(rospy.get_param("/vision/lock_reproj_gate_px", 85.0))
        self.lock_depth_gate_m = float(rospy.get_param("/vision/lock_depth_gate_m", 0.12))

        self.T_flange_cam = self._load_hand_eye_matrix()
        self.latest_T_base_flange = None
        self.locked_target_base = None

        # 黑匣子自动存帧
        self.snapshot_dir = str(rospy.get_param("/vision/snapshot_dir", "/tmp/ws_robot_snapshots"))
        self.snapshot_interval_s = float(rospy.get_param("/vision/snapshot_interval_s", 1.0))
        self._last_snapshot_ts = 0.0
        try:
            os.makedirs(self.snapshot_dir, exist_ok=True)
        except OSError:
            pass

        self.depth_erode_px = int(rospy.get_param("/vision/depth_erode_px", 2))
        self.depth_p_low = float(rospy.get_param("/vision/depth_percentile_low", 20.0))
        self.depth_p_high = float(rospy.get_param("/vision/depth_percentile_high", 60.0))

        self.temporal_window = int(rospy.get_param("/vision/temporal_window", 9))
        self.min_consistent = int(rospy.get_param("/vision/min_consistent_frames", 5))
        self.max_jump_m = float(rospy.get_param("/vision/max_jump_m", 0.06))
        self.outlier_reset_frames = int(rospy.get_param("/vision/outlier_reset_frames", 5))
        self.ema_alpha = float(rospy.get_param("/vision/ema_alpha", 0.25))
        self.deadband_m = float(rospy.get_param("/vision/deadband_m", 0.003))

        self.pt_history = deque(maxlen=self.temporal_window)
        self.ema_pt = None
        self.last_published_pt = None
        self.top_pt_history = deque(maxlen=self.temporal_window)
        self.top_ema_pt = None
        self.last_published_top_pt = None
        self.outlier_counter = 0
        self.top_outlier_counter = 0
        self.miss_counter = 0
        self.prev_uv = None
        self.prev_area = 0.0

        k_open = max(1, int(rospy.get_param("/vision/morph_open_kernel_size", 3)))
        k_close = max(1, int(rospy.get_param("/vision/morph_kernel_size", 5)))
        self.open_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_open, k_open))
        self.close_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_close, k_close))
        erode_k = max(1, 2 * self.depth_erode_px + 1)
        self.erode_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (erode_k, erode_k))

        self.fx = self.fy = self.cx = self.cy = None
        self.latest_depth = None

        self.pub_count = rospy.Publisher("/pepper/red_pixel_count", Int32, queue_size=5)
        self.pub_point = rospy.Publisher("/pepper/red_target_camera", PointStamped, queue_size=5)
        self.pub_top_point = rospy.Publisher("/pepper/red_top_camera", PointStamped, queue_size=5)
        self.pub_stem_clear = rospy.Publisher("/pepper/stem_roi_clear_ratio", Float32, queue_size=5)
        self.pub_corridor = rospy.Publisher("/pepper/corridor_metrics", Float32MultiArray, queue_size=5)
        self.pub_debug = rospy.Publisher("/pepper/debug_image", Image, queue_size=2)

        rospy.Subscriber(self.info_topic, CameraInfo, self._info_cb, queue_size=1)
        rospy.Subscriber(self.depth_topic, Image, self._depth_cb, queue_size=1)
        rospy.Subscriber(self.rgb_topic, Image, self._rgb_cb, queue_size=1)
        rospy.Subscriber(self.flange_pose_topic, PoseStamped, self._flange_pose_cb, queue_size=5)
        rospy.Subscriber("/pepper/lock_target_base", PointStamped, self._lock_target_cb, queue_size=5)

        rospy.loginfo(
            "[red_detector_node] v6.0.0 已启动 (backend=%s, 3d_lock=%s, ptc=%s, depth=[%.2f,%.2f]m)",
            self.detector_backend, self.enable_3d_target_lock, self.corridor_eval_enabled,
            self.min_depth_m, self.max_depth_m,
        )

    def _load_hand_eye_matrix(self) -> np.ndarray:
        raw = rospy.get_param("/hand_eye/T_flange_camera", None)
        if raw is None:
            raw = rospy.get_param("/T_flange_camera", None)
        if raw is None:
            pkg_dir = os.path.dirname(_SCRIPT_DIR)
            fpath = os.path.join(pkg_dir, "config", "hand_eye_calibration.yaml")
            if os.path.isfile(fpath):
                try:
                    with open(fpath, "r", encoding="utf-8") as fh:
                        data = yaml.safe_load(fh) or {}
                    raw = (data.get("hand_eye") or {}).get("T_flange_camera")
                except Exception:
                    raw = None
        if raw is not None:
            return np.asarray(raw, dtype=np.float64).reshape(4, 4)
        return np.eye(4, dtype=np.float64)

    def _init_yolo_backend(self):
        if not self.yolo_model_path or not os.path.isfile(self.yolo_model_path):
            rospy.logwarn(
                "[red_detector_node] detector_backend='yolo' 但模型路径无效 ('%s')，自动降级为 'color' 后端。",
                self.yolo_model_path,
            )
            self.detector_backend = "color"
            return
        try:
            from ultralytics import YOLO
            self.yolo_model = YOLO(self.yolo_model_path)
            rospy.loginfo("[red_detector_node] 成功加载 YOLO 检测模型: %s", self.yolo_model_path)
        except Exception as exc:
            rospy.logwarn("[red_detector_node] 加载 YOLO 失败 (%s)，自动降级为 'color' 后端。", exc)
            self.detector_backend = "color"

    def _flange_pose_cb(self, msg: PoseStamped):
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = _quat_to_rot(
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w,
        )
        T[:3, 3] = [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]
        self.latest_T_base_flange = T

    def _lock_target_cb(self, msg: PointStamped):
        if msg.point.z < -1.0:
            if self.locked_target_base is not None:
                rospy.loginfo("[red_detector_node] 收到解锁信号，已清除 3D 锚点单果锁定。")
            self.locked_target_base = None
            return
        self.locked_target_base = np.array([msg.point.x, msg.point.y, msg.point.z], dtype=np.float64)
        rospy.loginfo(
            "[red_detector_node] 已启用 3D 锚点单果锁定: base=%s m",
            np.round(self.locked_target_base, 4),
        )

    def _project_locked_target_to_uv(self):
        """将基坐标系 3D 锚点重投影到当前相机光学坐标与像素坐标。"""
        if (
            not self.enable_3d_target_lock
            or self.locked_target_base is None
            or self.latest_T_base_flange is None
            or self.fx is None
        ):
            return None
        T_base_cam = self.latest_T_base_flange @ self.T_flange_cam
        T_cam_base = _invert_se3(T_base_cam)
        pt_h = np.array(
            [self.locked_target_base[0], self.locked_target_base[1], self.locked_target_base[2], 1.0],
            dtype=np.float64,
        )
        pt_cam = (T_cam_base @ pt_h)[:3]
        if pt_cam[2] <= 0.05:
            return None
        u = float(pt_cam[0] * self.fx / pt_cam[2] + self.cx)
        v = float(pt_cam[1] * self.fy / pt_cam[2] + self.cy)
        return u, v, pt_cam

    def _info_cb(self, msg: CameraInfo):
        if self.fx is None:
            self.fx = float(msg.K[0])
            self.cx = float(msg.K[2])
            self.fy = float(msg.K[4])
            self.cy = float(msg.K[5])
            rospy.loginfo(
                "[red_detector_node] 已获取相机内参: fx=%.2f, fy=%.2f, cx=%.2f, cy=%.2f",
                self.fx, self.fy, self.cx, self.cy,
            )

    def _depth_cb(self, msg: Image):
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            if depth.dtype == np.uint16:
                self.latest_depth = depth.astype(np.float32) * 0.001
            else:
                self.latest_depth = depth.astype(np.float32)
        except CvBridgeError as exc:
            rospy.logwarn_throttle(5.0, "[red_detector_node] 深度图转换失败: %s", exc)

    def _reset_tracker(self):
        self.pt_history.clear()
        self.ema_pt = None
        self.last_published_pt = None
        self.top_pt_history.clear()
        self.top_ema_pt = None
        self.last_published_top_pt = None
        self.outlier_counter = 0
        self.top_outlier_counter = 0
        self.miss_counter = 0
        self.prev_uv = None
        self.prev_area = 0.0

    def _segment_red_mask(self, bgr: np.ndarray) -> np.ndarray:
        lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
        l_ch, a_ch, b_ch = cv2.split(lab)

        if self.enable_clahe:
            l_enh = self.clahe.apply(l_ch)
            bgr_enh = cv2.cvtColor(cv2.merge((l_enh, a_ch, b_ch)), cv2.COLOR_LAB2BGR)
        else:
            l_enh = l_ch
            bgr_enh = bgr

        b_i16 = bgr_enh[:, :, 0].astype(np.int16)
        g_i16 = bgr_enh[:, :, 1].astype(np.int16)
        r_i16 = bgr_enh[:, :, 2].astype(np.int16)
        rg_scale = int(round(self.red_rg_ratio_min * 100))
        rb_scale = int(round(self.red_rb_ratio_min * 100))
        red_guard = (
            ((r_i16 - g_i16) >= self.red_rg_diff_min)
            & ((r_i16 - b_i16) >= self.red_rb_diff_min)
            & (r_i16 * 100 >= (g_i16 + 1) * rg_scale)
            & (r_i16 * 100 >= (b_i16 + 1) * rb_scale)
            & (l_enh >= self.lab_l_min)
        )

        hsv_raw = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        hsv_core = cv2.bitwise_or(
            cv2.inRange(hsv_raw, self.lower1, self.upper1),
            cv2.inRange(hsv_raw, self.lower2, self.upper2),
        )
        lab_core = (a_ch >= self.lab_a_core_min) & red_guard
        core_mask = ((hsv_core > 0) & red_guard) | lab_core

        hsv_enh = cv2.cvtColor(bgr_enh, cv2.COLOR_BGR2HSV)
        hsv_rel = cv2.bitwise_or(
            cv2.inRange(hsv_enh, self.rel_lower1, self.rel_upper1),
            cv2.inRange(hsv_enh, self.rel_lower2, self.rel_upper2),
        )
        lab_rel = (a_ch >= self.lab_a_relaxed_min) & red_guard
        relaxed_u8 = np.where((((hsv_rel > 0) & red_guard) | lab_rel | core_mask), 255, 0).astype(np.uint8)

        num_labels, labels = cv2.connectedComponents(relaxed_u8, connectivity=8)
        if num_labels <= 1:
            return np.zeros(bgr.shape[:2], dtype=np.uint8)

        seed_labels = np.unique(labels[core_mask])
        seed_labels = seed_labels[seed_labels > 0]
        if seed_labels.size == 0:
            return np.zeros(bgr.shape[:2], dtype=np.uint8)

        keep_lut = np.zeros(num_labels, dtype=np.uint8)
        keep_lut[seed_labels] = 255
        return keep_lut[labels]

    def _fill_specular_holes(self, near_red_mask: np.ndarray, bgr: np.ndarray) -> np.ndarray:
        if (
            not self.enable_specular_fill
            or self.latest_depth is None
            or self.latest_depth.shape[:2] != near_red_mask.shape[:2]
        ):
            return near_red_mask
        if int(np.count_nonzero(near_red_mask)) < self.min_red_pixels // 2:
            return near_red_mask

        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        spec_cand = (hsv[:, :, 2] >= self.specular_v_min) & (hsv[:, :, 1] <= self.specular_s_max)
        if not np.any(spec_cand):
            return near_red_mask

        img_w = near_red_mask.shape[1]
        bridge_k = max(9, int(round(15 * max(1.0, img_w / 640.0))) | 1)
        bridge_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (bridge_k, bridge_k))
        bridged = cv2.morphologyEx(near_red_mask, cv2.MORPH_CLOSE, bridge_kernel)

        cnts, _ = cv2.findContours(bridged, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        filled = near_red_mask.copy()
        for cnt in cnts:
            if cv2.contourArea(cnt) < self.min_contour_area:
                continue
            hull = cv2.convexHull(cnt)
            hull_mask = np.zeros_like(near_red_mask)
            cv2.drawContours(hull_mask, [hull], -1, 255, -1)

            red_in_hull = (near_red_mask > 0) & (hull_mask > 0)
            d_red = self.latest_depth[red_in_hull]
            d_red = d_red[np.isfinite(d_red) & (d_red >= self.min_depth_m) & (d_red <= self.max_depth_m)]
            if d_red.size < 10:
                continue
            z_ref = float(np.median(d_red))

            d_match = np.isfinite(self.latest_depth) & (
                np.abs(self.latest_depth - z_ref) <= self.specular_depth_tol_m
            )
            add_spec = (hull_mask > 0) & spec_cand & d_match
            filled[add_spec] = 255

        filled = cv2.morphologyEx(filled, cv2.MORPH_CLOSE, self.close_kernel)
        return filled

    def _compute_stem_roi_clear_ratio(
        self, merged_bbox, core_z: float, top_uv=None, shoulder_w: float = 0.0, img_shape=None
    ):
        if self.latest_depth is None or core_z <= 0.0:
            return None, None
        if img_shape is not None and self.latest_depth.shape[:2] != tuple(img_shape[:2]):
            return None, None
        img_h, img_w = self.latest_depth.shape[:2]
        bx, by, bw, bh = merged_bbox
        if top_uv is not None:
            u_top, v_top = float(top_uv[0]), float(top_uv[1])
            ref_w = shoulder_w if shoulder_w >= 8.0 else min(float(bw), 0.45 * float(bh))
            half_w = max(14.0, min(0.85 * ref_w, 0.35 * max(float(bw), float(bh))))
            rx1 = max(0, int(round(u_top - half_w)))
            rx2 = min(img_w, int(round(u_top + half_w)))
            ry1 = max(0, int(round(v_top - self.stem_roi_h_ratio * bh)))
            ry2 = min(img_h, int(round(v_top + 0.05 * bh)))
        else:
            rx1 = max(0, int(round(bx + 0.15 * bw)))
            rx2 = min(img_w, int(round(bx + 0.85 * bw)))
            ry1 = max(0, int(round(by - self.stem_roi_h_ratio * bh)))
            ry2 = min(img_h, int(round(by + 0.05 * bh)))
        if rx2 - rx1 < 8 or ry2 - ry1 < 8:
            return None, None

        roi_d = self.latest_depth[ry1:ry2, rx1:rx2]
        valid = np.isfinite(roi_d) & (roi_d > 0.05)
        if int(np.count_nonzero(valid)) < 20:
            return None, (rx1, ry1, rx2, ry2)

        fg_occluded = valid & (roi_d < (core_z - self.stem_roi_fg_margin_m))
        clear_ratio = 1.0 - float(np.count_nonzero(fg_occluded)) / float(np.count_nonzero(valid))
        return max(0.0, min(1.0, clear_ratio)), (rx1, ry1, rx2, ry2)

    def _estimate_top_uv(self, near_red_mask: np.ndarray, merged_bbox):
        bx, by, bw, bh = merged_bbox
        img_h, img_w = near_red_mask.shape[:2]
        y_end = min(img_h, by + max(4, int(round(0.15 * bh))))
        x_end = min(img_w, bx + max(1, bw))
        strip = near_red_mask[max(0, by):y_end, max(0, bx):x_end]
        _, xs = np.nonzero(strip)
        if xs.size > 0:
            u_top = float(bx) + float(np.median(xs))
            shoulder_w = float(np.percentile(xs, 90) - np.percentile(xs, 10))
        else:
            u_top = float(bx) + 0.5 * float(bw)
            shoulder_w = min(float(bw), 0.45 * float(bh))
        v_top = float(by)
        return u_top, v_top, shoulder_w

    def _maybe_save_snapshot(self, debug_img: np.ndarray):
        now = time.time()
        if now - self._last_snapshot_ts < self.snapshot_interval_s:
            return
        self._last_snapshot_ts = now
        try:
            os.makedirs(self.snapshot_dir, exist_ok=True)
            tmp_path = os.path.join(self.snapshot_dir, ".latest_debug_tmp.jpg")
            dst_path = os.path.join(self.snapshot_dir, "latest_debug.jpg")
            if cv2.imwrite(tmp_path, debug_img, [int(cv2.IMWRITE_JPEG_QUALITY), 85]):
                os.replace(tmp_path, dst_path)
        except Exception:
            pass

    def _bbox_gap(self, box_a, box_b) -> float:
        ax1, ay1, aw, ah = box_a
        bx1, by1, bw, bh = box_b
        ax2, ay2 = ax1 + aw, ay1 + ah
        bx2, by2 = bx1 + bw, by1 + bh
        dx = max(0.0, max(ax1 - bx2, bx1 - ax2))
        dy = max(0.0, max(ay1 - by2, by1 - ay2))
        return float(np.hypot(dx, dy))

    def _estimate_core_depth(self, mask_shape, contours) -> float:
        if self.latest_depth is None or self.latest_depth.shape[:2] != tuple(mask_shape[:2]):
            return -1.0
        comp_mask = np.zeros(mask_shape, dtype=np.uint8)
        cv2.drawContours(comp_mask, contours, -1, 255, -1)

        if self.depth_erode_px > 0:
            eroded = cv2.erode(comp_mask, self.erode_kernel, iterations=1)
            use_mask = eroded if int(np.count_nonzero(eroded)) >= 15 else comp_mask
        else:
            use_mask = comp_mask

        depth_vals = self.latest_depth[use_mask > 0]
        valid = depth_vals[
            np.isfinite(depth_vals)
            & (depth_vals >= self.min_depth_m)
            & (depth_vals <= self.max_depth_m)
        ]
        if valid.size == 0:
            return -1.0

        if valid.size >= 10:
            lo = float(np.percentile(valid, self.depth_p_low))
            hi = float(np.percentile(valid, self.depth_p_high))
            trimmed = valid[(valid >= lo) & (valid <= hi)]
            if trimmed.size > 0:
                return float(np.median(trimmed))
        return float(np.median(valid))

    def _cluster_pepper_instances(self, near_red_mask: np.ndarray, contours):
        """
        v6.0.0 多实例同株聚类（防跨果链式合并 + 物理尺寸上限）：
        每个碎片仅与主种子比对间隙与深度，且合并后物理宽高不超过 max_pepper_width_m / max_pepper_height_m。
        """
        mask_shape = near_red_mask.shape[:2]
        img_h, img_w = mask_shape
        res_scale = max(1.0, float(img_w) / 640.0)
        merge_gap_px = self.occlusion_merge_px * res_scale

        items = []
        for cnt in contours:
            area = float(cv2.contourArea(cnt))
            if area < self.min_contour_area:
                continue
            M = cv2.moments(cnt)
            if M["m00"] <= 0:
                continue
            u = float(M["m10"] / M["m00"])
            v = float(M["m01"] / M["m00"])
            bbox = cv2.boundingRect(cnt)
            z_i = self._estimate_core_depth(mask_shape, [cnt])
            if z_i <= 0.0:
                continue
            items.append({"cnt": cnt, "area": area, "u": u, "v": v, "bbox": bbox, "z": z_i})

        if not items:
            return []

        items.sort(key=lambda it: it["area"], reverse=True)
        used = [False] * len(items)
        instances = []

        for idx, seed in enumerate(items):
            if used[idx]:
                continue
            used[idx] = True
            cluster = [seed]
            sx1, sy1, sw, sh = seed["bbox"]
            cur_x1, cur_y1, cur_x2, cur_y2 = sx1, sy1, sx1 + sw, sy1 + sh
            seed_z = seed["z"]

            for j in range(idx + 1, len(items)):
                if used[j]:
                    continue
                cand = items[j]
                if abs(cand["z"] - seed_z) > self.occlusion_merge_depth_m:
                    continue
                # 仅与主种子比较间隙（禁止 A->B->C 跨果链式蔓延）
                if self._bbox_gap(cand["bbox"], seed["bbox"]) > merge_gap_px:
                    continue
                cx1, cy1, cw, ch = cand["bbox"]
                nx1 = min(cur_x1, cx1)
                ny1 = min(cur_y1, cy1)
                nx2 = max(cur_x2, cx1 + cw)
                ny2 = max(cur_y2, cy1 + ch)
                if self.fx and self.fy:
                    phys_w = (nx2 - nx1) * seed_z / self.fx
                    phys_h = (ny2 - ny1) * seed_z / self.fy
                    if phys_w > self.max_pepper_width_m or phys_h > self.max_pepper_height_m:
                        continue
                used[j] = True
                cluster.append(cand)
                cur_x1, cur_y1, cur_x2, cur_y2 = nx1, ny1, nx2, ny2

            merged_cnts = [it["cnt"] for it in cluster]
            total_area = sum(it["area"] for it in cluster)
            u_w = sum(it["u"] * it["area"] for it in cluster) / total_area
            v_w = sum(it["v"] * it["area"] for it in cluster) / total_area
            merged_bbox = (cur_x1, cur_y1, cur_x2 - cur_x1, cur_y2 - cur_y1)
            core_z = self._estimate_core_depth(mask_shape, merged_cnts)
            if core_z <= 0.0:
                core_z = seed_z

            # 计算该单颗辣椒真实红像素数（不再把全图其他辣椒混进来！）
            inst_mask = np.zeros(mask_shape, dtype=np.uint8)
            cv2.drawContours(inst_mask, merged_cnts, -1, 255, -1)
            pixel_count = int(np.count_nonzero((inst_mask > 0) & (near_red_mask > 0)))
            if pixel_count < self.min_red_pixels:
                continue

            instances.append(
                {
                    "contours": merged_cnts,
                    "area": total_area,
                    "pixel_count": pixel_count,
                    "u": u_w,
                    "v": v_w,
                    "bbox": merged_bbox,
                    "z": core_z,
                }
            )
        return instances

    def _extract_candidates_yolo(self, bgr: np.ndarray, near_red_mask: np.ndarray):
        """标准 YOLO 后端适配器（保持与 color 后端完全一致的输出结构）。"""
        if self.yolo_model is None or self.latest_depth is None:
            return []
        results = self.yolo_model.predict(bgr, conf=self.yolo_conf_threshold, verbose=False)
        if not results:
            return []
        instances = []
        mask_shape = near_red_mask.shape[:2]
        img_h, img_w = mask_shape
        for box in results[0].boxes:
            cls_id = int(box.cls[0])
            if self.yolo_target_class_ids and cls_id not in self.yolo_target_class_ids:
                continue
            x1, y1, x2, y2 = [int(round(float(v))) for v in box.xyxy[0].tolist()]
            x1, y1 = max(0, x1), max(0, y1)
            x2, y2 = min(img_w, x2), min(img_h, y2)
            if x2 - x1 < 4 or y2 - y1 < 4:
                continue
            cnt = np.array([[[x1, y1]], [[x2, y1]], [[x2, y2]], [[x1, y2]]], dtype=np.int32)
            core_z = self._estimate_core_depth(mask_shape, [cnt])
            if core_z <= 0.0:
                continue
            roi_red = near_red_mask[y1:y2, x1:x2]
            px_cnt = int(np.count_nonzero(roi_red)) if roi_red.size > 0 else (x2 - x1) * (y2 - y1)
            instances.append(
                {
                    "contours": [cnt],
                    "area": float((x2 - x1) * (y2 - y1)),
                    "pixel_count": max(px_cnt, self.min_red_pixels),
                    "u": 0.5 * (x1 + x2),
                    "v": 0.5 * (y1 + y2),
                    "bbox": (x1, y1, x2 - x1, y2 - y1),
                    "z": core_z,
                }
            )
        return instances

    def _select_target_instance(self, instances, img_w: int, reproj_info):
        """
        单果目标选择器：
        - 若启用 3D 锚点锁定且重投影可用：严格仅在门控半径与深度容差内选最近目标，失锁即返回 None（绝不跳果！）；
        - 否则：沿用滞回面积跟踪器选主目标。
        """
        res_scale = max(1.0, float(img_w) / 640.0)
        if reproj_info is not None:
            u_lock, v_lock, pt_cam_lock = reproj_info
            gate_px = self.lock_reproj_gate_px * res_scale
            matched = []
            for inst in instances:
                dist_px = float(np.hypot(inst["u"] - u_lock, inst["v"] - v_lock))
                dist_z = abs(float(inst["z"]) - float(pt_cam_lock[2]))
                if dist_px <= gate_px and dist_z <= self.lock_depth_gate_m:
                    matched.append((dist_px, inst))
            if not matched:
                return None
            matched.sort(key=lambda pair: pair[0])
            return matched[0][1]

        if not instances:
            return None

        largest = max(instances, key=lambda it: it["area"])
        if self.prev_uv is not None:
            pu, pv = self.prev_uv
            track_radius_px = 80.0 * res_scale
            near_prev = [it for it in instances if np.hypot(it["u"] - pu, it["v"] - pv) <= track_radius_px]
            if near_prev:
                tracked = max(near_prev, key=lambda it: it["area"])
                if largest["area"] < tracked["area"] * self.track_switch_ratio:
                    return tracked
        return largest

    def _rgb_cb(self, msg: Image):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            rospy.logwarn_throttle(5.0, "[red_detector_node] RGB 图转换失败: %s", exc)
            return

        red_mask = self._segment_red_mask(bgr)
        if self.latest_depth is not None and self.latest_depth.shape[:2] == red_mask.shape[:2]:
            depth_valid = (
                np.isfinite(self.latest_depth)
                & (self.latest_depth >= self.min_depth_m)
                & (self.latest_depth <= self.max_depth_m)
            )
            near_red_mask = np.where(depth_valid, red_mask, 0).astype(np.uint8)
        else:
            near_red_mask = red_mask

        near_red_mask = cv2.morphologyEx(near_red_mask, cv2.MORPH_OPEN, self.open_kernel)
        near_red_mask = cv2.morphologyEx(near_red_mask, cv2.MORPH_CLOSE, self.close_kernel)
        near_red_mask = self._fill_specular_holes(near_red_mask, bgr)

        debug_img = bgr.copy()
        reproj_info = self._project_locked_target_to_uv()

        instances = []
        if self.latest_depth is not None and self.fx is not None:
            if self.detector_backend == "yolo" and self.yolo_model is not None:
                instances = self._extract_candidates_yolo(bgr, near_red_mask)
            else:
                contours, _ = cv2.findContours(near_red_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                instances = self._cluster_pepper_instances(near_red_mask, contours)

        selected = self._select_target_instance(instances, bgr.shape[1], reproj_info)

        # 绘制非选中的其他辣椒候选（暗橙细框），彻底区分主目标与旁果
        other_idx = 0
        for inst in instances:
            if inst is selected:
                continue
            other_idx += 1
            ox, oy, ow, oh = inst["bbox"]
            cv2.rectangle(debug_img, (ox, oy), (ox + ow, oy + oh), (80, 140, 200), 1)
            cv2.putText(
                debug_img, f"Other #{other_idx}", (ox, max(16, oy - 4)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, (80, 140, 200), 1,
            )

        # 绘制 3D 锚点重投影十字准星
        if reproj_info is not None:
            ul, vl, _ = reproj_info
            uli, vli = int(round(ul)), int(round(vl))
            if 0 <= uli < bgr.shape[1] and 0 <= vli < bgr.shape[0]:
                cv2.drawMarker(
                    debug_img, (uli, vli), (0, 255, 255),
                    markerType=cv2.MARKER_TILTED_CROSS, markerSize=16, thickness=2,
                )

        # 单果红像素数（3D 锁定时未匹配则发布 0，绝不把旁果像素混入）
        single_red_pixels = int(selected["pixel_count"]) if selected is not None else 0
        self.pub_count.publish(Int32(data=single_red_pixels))

        lock_tag = "LOCKED" if reproj_info is not None else "FREE"
        cv2.putText(
            debug_img,
            f"Single Pepper Px [{lock_tag}] ({self.min_depth_m:.2f}-{self.max_depth_m:.2f}m): {single_red_pixels}",
            (15, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.58,
            (0, 255, 255),
            2,
        )

        got_valid_sample = False
        ptc_stem_cam = None

        if selected is not None:
            merged_cnts = selected["contours"]
            total_area = selected["area"]
            u_f, v_f = selected["u"], selected["v"]
            merged_bbox = selected["bbox"]
            z = selected["z"]
            u, v = int(round(u_f)), int(round(v_f))
            u_top_f, v_top_f, shoulder_w = self._estimate_top_uv(near_red_mask, merged_bbox)
            u_top, v_top = int(round(u_top_f)), int(round(v_top_f))

            cv2.drawContours(debug_img, merged_cnts, -1, (0, 255, 0), 2)
            bx, by, bw, bh = merged_bbox
            cv2.rectangle(debug_img, (bx, by), (bx + bw, by + bh), (255, 255, 0), 2)
            label_txt = f"{lock_tag} ({len(merged_cnts)}f)" if len(merged_cnts) > 1 else lock_tag
            cv2.putText(
                debug_img, label_txt, (bx, max(20, by - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 0), 2,
            )
            cv2.circle(debug_img, (u, v), 5, (255, 0, 0), -1)
            cv2.drawMarker(
                debug_img, (u_top, v_top), (0, 180, 255),
                markerType=cv2.MARKER_CROSS, markerSize=14, thickness=2,
            )
            cv2.putText(
                debug_img, "Top", (u_top + 6, max(16, v_top - 4)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 180, 255), 2,
            )

            stem_clear, roi_box = self._compute_stem_roi_clear_ratio(
                merged_bbox, z, top_uv=(u_top_f, v_top_f), shoulder_w=shoulder_w, img_shape=bgr.shape[:2]
            )
            if roi_box is not None:
                rx1, ry1, rx2, ry2 = roi_box
                cv2.rectangle(debug_img, (rx1, ry1), (rx2, ry2), (255, 0, 255), 1)
            if stem_clear is not None:
                self.pub_stem_clear.publish(Float32(data=float(stem_clear)))
                cv2.putText(
                    debug_img, f"StemROI Clear: {stem_clear * 100.0:.0f}%",
                    (15, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 100, 255), 2,
                )

            if z > 0.0:
                got_valid_sample = True
                self.miss_counter = 0
                self.prev_uv = (u_f, v_f)
                self.prev_area = total_area

                x = (u_f - self.cx) * z / self.fx
                y = (v_f - self.cy) * z / self.fy
                cur_pt = np.array([x, y, z], dtype=np.float64)

                x_top = (u_top_f - self.cx) * z / self.fx
                y_top = (v_top_f - self.cy) * z / self.fy
                cur_top_pt = np.array([x_top, y_top, z], dtype=np.float64)
                ptc_stem_cam = cur_top_pt + np.array([0.0, -0.01, 0.0], dtype=np.float64)

                ref_pt = (
                    self.ema_pt
                    if self.ema_pt is not None
                    else (np.median(np.asarray(self.pt_history), axis=0) if len(self.pt_history) > 0 else None)
                )
                if ref_pt is not None and float(np.linalg.norm(cur_pt - ref_pt)) > self.max_jump_m:
                    self.outlier_counter += 1
                    if self.outlier_counter >= self.outlier_reset_frames:
                        self.pt_history.clear()
                        self.ema_pt = None
                        self.last_published_pt = None
                        self.top_pt_history.clear()
                        self.top_ema_pt = None
                        self.last_published_top_pt = None
                        self.outlier_counter = 0
                        self.top_outlier_counter = 0
                        self.pt_history.append(cur_pt)
                        self.top_pt_history.append(cur_top_pt)
                else:
                    self.outlier_counter = 0
                    self.pt_history.append(cur_pt)
                    ref_top = (
                        self.top_ema_pt
                        if self.top_ema_pt is not None
                        else (
                            np.median(np.asarray(self.top_pt_history), axis=0)
                            if len(self.top_pt_history) > 0
                            else None
                        )
                    )
                    if ref_top is not None and float(np.linalg.norm(cur_top_pt - ref_top)) > self.max_jump_m:
                        self.top_outlier_counter += 1
                        if self.top_outlier_counter >= self.outlier_reset_frames:
                            self.top_pt_history.clear()
                            self.top_ema_pt = None
                            self.last_published_top_pt = None
                            self.top_outlier_counter = 0
                            self.top_pt_history.append(cur_top_pt)
                    else:
                        self.top_outlier_counter = 0
                        self.top_pt_history.append(cur_top_pt)

                if len(self.pt_history) >= self.min_consistent:
                    med_pt = np.median(np.asarray(self.pt_history), axis=0)
                    if self.ema_pt is None:
                        self.ema_pt = med_pt.copy()
                    else:
                        self.ema_pt = self.ema_alpha * med_pt + (1.0 - self.ema_alpha) * self.ema_pt

                    if (
                        self.last_published_pt is None
                        or float(np.linalg.norm(self.ema_pt - self.last_published_pt)) >= self.deadband_m
                    ):
                        self.last_published_pt = self.ema_pt.copy()

                    out_pt = self.last_published_pt
                    pt = PointStamped()
                    pt.header = msg.header
                    pt.point.x = float(out_pt[0])
                    pt.point.y = float(out_pt[1])
                    pt.point.z = float(out_pt[2])
                    self.pub_point.publish(pt)

                    if len(self.top_pt_history) >= self.min_consistent:
                        med_top = np.median(np.asarray(self.top_pt_history), axis=0)
                        if self.top_ema_pt is None:
                            self.top_ema_pt = med_top.copy()
                        else:
                            self.top_ema_pt = self.ema_alpha * med_top + (1.0 - self.ema_alpha) * self.top_ema_pt
                        if (
                            self.last_published_top_pt is None
                            or float(np.linalg.norm(self.top_ema_pt - self.last_published_top_pt)) >= self.deadband_m
                        ):
                            self.last_published_top_pt = self.top_ema_pt.copy()

                        out_top = self.last_published_top_pt
                        top_msg = PointStamped()
                        top_msg.header = msg.header
                        top_msg.point.x = float(out_top[0])
                        top_msg.point.y = float(out_top[1])
                        top_msg.point.z = float(out_top[2])
                        self.pub_top_point.publish(top_msg)

                    cv2.putText(
                        debug_img,
                        f"3D(stable): ({out_pt[0]:.3f}, {out_pt[1]:.3f}, {out_pt[2]:.3f})m",
                        (15, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (0, 255, 0), 2,
                    )
                else:
                    cv2.putText(
                        debug_img,
                        f"3D(locking {len(self.pt_history)}/{self.min_consistent})...",
                        (15, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (0, 200, 255), 2,
                    )
        elif reproj_info is not None:
            # 锁定目标在本视角完全被遮挡：用重投影近似果梗点继续评估真实遮挡走廊
            _, _, pt_cam_lock = reproj_info
            ptc_stem_cam = pt_cam_lock + np.array([0.0, -0.04, 0.0], dtype=np.float64)
            self.pub_stem_clear.publish(Float32(data=0.0))
            cv2.putText(
                debug_img, "LOCKED TARGET OCCLUDED (0 px)",
                (15, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (0, 80, 255), 2,
            )

        # 实时 19 cm 扫掠物理工具走廊 (PTC) 评估与可视化
        if (
            self.corridor_eval_enabled
            and ptc_stem_cam is not None
            and self.latest_depth is not None
            and self.fx is not None
        ):
            ptc = evaluate_swept_tool_corridor(
                depth_m=self.latest_depth,
                fx=self.fx,
                fy=self.fy,
                cx=self.cx,
                cy=self.cy,
                stem_cam_pt=ptc_stem_cam,
                pre_cut_backoff_m=self.pre_cut_backoff_m,
                tcp_length_m=self.tcp_length_m,
                corridor_radius_m=self.corridor_radius_m,
                wrist_radius_m=self.wrist_radius_m,
                depth_margin_m=self.corridor_depth_margin_m,
                min_depth_m=self.min_depth_m,
                max_depth_m=self.max_depth_m + 0.30,
            )
            arr = Float32MultiArray()
            arr.data = [
                float(ptc["corridor_clear_ratio"]),
                float(ptc["corridor_min_clearance_m"]),
                float(ptc["corridor_unknown_ratio"]),
                float(ptc["latency_ms"]),
            ]
            self.pub_corridor.publish(arr)
            cv2.putText(
                debug_img,
                f"PTC: clr={ptc['corridor_clear_ratio']*100:.0f}% unk={ptc['corridor_unknown_ratio']*100:.0f}% "
                f"dmin={ptc['corridor_min_clearance_m']*100:.1f}cm ({ptc['latency_ms']:.1f}ms)",
                (15, 118),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.52,
                (100, 255, 255),
                2,
            )

        if not got_valid_sample:
            self.miss_counter += 1
            if self.miss_counter >= self.outlier_reset_frames:
                self._reset_tracker()

        self._maybe_save_snapshot(debug_img)

        try:
            self.pub_debug.publish(self.bridge.cv2_to_imgmsg(debug_img, encoding="bgr8"))
        except CvBridgeError:
            pass


if __name__ == "__main__":
    try:
        RedDetectorNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
