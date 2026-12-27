#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
D435i 近景红色像素粗定位节点 (v5.0: 发布红辣椒最顶端 /pepper/red_top_camera + 黑匣子自动存帧)

v5.0 核心升级：
1. 新增 /pepper/red_top_camera (PointStamped) 话题：基于合并辣椒外框最顶边 + 顶部 15% 红像素中位水平中心
   + 已腐蚀核深度，稳定解算【红辣椒最顶端 3D 坐标】，为阶段 3 下剪刀 (+1.0cm 果梗中段) 提供精确语义锚点，
   彻底避免用“质心 +1cm”把辣椒拦腰剪断！
2. 新增黑匣子自动存帧：每 3.0 秒原子写入 /tmp/ws_robot_snapshots/latest_debug.jpg，
   由 pack_lab_report.sh 一键打包带回，100% 还原实验室真实相机视野。
3. 完整保留 v4.7 的暗光 Lab+CLAHE、光滑表皮高光空洞回填、枝叶遮挡聚类、Stem-ROI 通透率与 4 层抗跳变滤波。
"""

import os
import time
from collections import deque

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32, Int32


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

        # 强红核心种子 HSV
        self.lower1 = np.array(rospy.get_param("/vision/hsv_red_lower_1", [0, 90, 55]), dtype=np.uint8)
        self.upper1 = np.array(rospy.get_param("/vision/hsv_red_upper_1", [9, 255, 255]), dtype=np.uint8)
        self.lower2 = np.array(rospy.get_param("/vision/hsv_red_lower_2", [168, 90, 55]), dtype=np.uint8)
        self.upper2 = np.array(rospy.get_param("/vision/hsv_red_upper_2", [180, 255, 255]), dtype=np.uint8)

        # 暗部宽松候选 HSV（运行在 CLAHE 提亮图上）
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
        self.max_depth_m = float(rospy.get_param("/vision/max_depth_m", 0.75))

        # 光滑辣椒表皮白色高光反光空洞回填
        self.enable_specular_fill = bool(rospy.get_param("/vision/enable_specular_fill", True))
        self.specular_v_min = int(rospy.get_param("/vision/specular_v_min", 165))
        self.specular_s_max = int(rospy.get_param("/vision/specular_s_max", 105))
        self.specular_depth_tol_m = float(rospy.get_param("/vision/specular_depth_tol_m", 0.04))

        # 果梗先验兴趣区 (Stem-ROI) 通透率指标
        self.stem_roi_h_ratio = float(rospy.get_param("/vision/stem_roi_height_ratio", 0.35))
        self.stem_roi_fg_margin_m = float(rospy.get_param("/vision/stem_roi_fg_margin_m", 0.025))

        # v5.0 黑匣子自动存帧目录与间隔
        self.snapshot_dir = str(rospy.get_param("/vision/snapshot_dir", "/tmp/ws_robot_snapshots"))
        self.snapshot_interval_s = float(rospy.get_param("/vision/snapshot_interval_s", 1.0))
        self._last_snapshot_ts = 0.0
        try:
            os.makedirs(self.snapshot_dir, exist_ok=True)
        except OSError:
            pass

        self.occlusion_merge_px = float(rospy.get_param("/vision/occlusion_merge_px", 45.0))
        self.occlusion_merge_depth_m = float(rospy.get_param("/vision/occlusion_merge_depth_m", 0.05))
        self.track_switch_ratio = float(rospy.get_param("/vision/track_switch_ratio", 1.5))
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
        self.pub_debug = rospy.Publisher("/pepper/debug_image", Image, queue_size=2)

        rospy.Subscriber(self.info_topic, CameraInfo, self._info_cb, queue_size=1)
        rospy.Subscriber(self.depth_topic, Image, self._depth_cb, queue_size=1)
        rospy.Subscriber(self.rgb_topic, Image, self._rgb_cb, queue_size=1)

        rospy.loginfo(
            "[red_detector_node] v5.0.1 已启动 (质心+顶端3D双发布 + 暗光Lab+CLAHE + 高光回填 + 黑匣子存帧, 深度:[%.2f,%.2f]m)",
            self.min_depth_m, self.max_depth_m,
        )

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
        if not self.enable_specular_fill or self.latest_depth is None:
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
        self, merged_bbox, core_z: float, top_uv=None, shoulder_w: float = 0.0
    ):
        """
        计算果梗兴趣区 (Stem-ROI) 通透率 (v5.0.1)：
        水平中心直接锚定到红辣椒最顶端 (u_top, v_top)，宽度按顶部果肩宽自适应，
        彻底解决弯曲/斜长辣椒导致紫色 Stem-ROI 框整体偏离真实果梗的问题。
        """
        if self.latest_depth is None or core_z <= 0.0:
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
        """
        估算合并辣椒最顶端的 (u_top, v_top, shoulder_w)：
        取外接框最顶边 by 作为 v_top，取顶部 15% 区域内红色像素的水平中位数作为 u_top，
        并用 10%~90% 分位跨度估算果肩宽 shoulder_w（适配弯曲/斜长辣椒）。
        """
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
        """每 snapshot_interval_s 秒原子写入黑匣子调试帧，供 pack_lab_report.sh 一键带回。"""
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
        if self.latest_depth is None:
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

    def _select_and_merge_occluded_pepper(self, contours, mask_shape):
        img_h, img_w = mask_shape
        res_scale = max(1.0, float(img_w) / 640.0)
        track_radius_px = 80.0 * res_scale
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
            return None

        largest = max(items, key=lambda it: it["area"])
        anchor = largest
        if self.prev_uv is not None:
            pu, pv = self.prev_uv
            near_prev = [it for it in items if np.hypot(it["u"] - pu, it["v"] - pv) <= track_radius_px]
            if near_prev:
                tracked = max(near_prev, key=lambda it: it["area"])
                if largest["area"] < tracked["area"] * self.track_switch_ratio:
                    anchor = tracked

        cluster = [anchor]
        remaining = [it for it in items if it is not anchor]
        anchor_z = anchor["z"]

        changed = True
        while changed and remaining:
            changed = False
            next_rem = []
            for cand in remaining:
                if abs(cand["z"] - anchor_z) > self.occlusion_merge_depth_m:
                    next_rem.append(cand)
                    continue
                if any(self._bbox_gap(cand["bbox"], mem["bbox"]) <= merge_gap_px for mem in cluster):
                    cluster.append(cand)
                    changed = True
                else:
                    next_rem.append(cand)
            remaining = next_rem

        merged_cnts = [it["cnt"] for it in cluster]
        total_area = sum(it["area"] for it in cluster)
        u_w = sum(it["u"] * it["area"] for it in cluster) / total_area
        v_w = sum(it["v"] * it["area"] for it in cluster) / total_area

        x1 = min(it["bbox"][0] for it in cluster)
        y1 = min(it["bbox"][1] for it in cluster)
        x2 = max(it["bbox"][0] + it["bbox"][2] for it in cluster)
        y2 = max(it["bbox"][1] + it["bbox"][3] for it in cluster)
        merged_bbox = (x1, y1, x2 - x1, y2 - y1)

        core_z = self._estimate_core_depth(mask_shape, merged_cnts)
        if core_z <= 0.0:
            core_z = anchor_z

        return merged_cnts, total_area, u_w, v_w, merged_bbox, core_z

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

        red_pixel_count = int(np.count_nonzero(near_red_mask))
        self.pub_count.publish(Int32(data=red_pixel_count))

        debug_img = bgr.copy()
        cv2.putText(
            debug_img,
            f"Near Red Pixels ({self.min_depth_m:.2f}-{self.max_depth_m:.2f}m): {red_pixel_count}",
            (15, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (0, 255, 255),
            2,
        )

        got_valid_sample = False
        if red_pixel_count >= self.min_red_pixels and self.latest_depth is not None and self.fx is not None:
            contours, _ = cv2.findContours(near_red_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            selected = self._select_and_merge_occluded_pepper(contours, near_red_mask.shape)
            if selected is not None:
                merged_cnts, total_area, u_f, v_f, merged_bbox, z = selected
                u, v = int(round(u_f)), int(round(v_f))
                u_top_f, v_top_f, shoulder_w = self._estimate_top_uv(near_red_mask, merged_bbox)
                u_top, v_top = int(round(u_top_f)), int(round(v_top_f))

                cv2.drawContours(debug_img, merged_cnts, -1, (0, 255, 0), 2)
                bx, by, bw, bh = merged_bbox
                cv2.rectangle(debug_img, (bx, by), (bx + bw, by + bh), (255, 255, 0), 2)
                if len(merged_cnts) > 1:
                    cv2.putText(
                        debug_img,
                        f"Occluded Pepper ({len(merged_cnts)} frags)",
                        (bx, max(20, by - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        (255, 255, 0),
                        2,
                    )
                # 质心（蓝点）与最顶端（橙青十字，果梗锚点）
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
                    merged_bbox, z, top_uv=(u_top_f, v_top_f), shoulder_w=shoulder_w
                )
                if roi_box is not None:
                    rx1, ry1, rx2, ry2 = roi_box
                    cv2.rectangle(debug_img, (rx1, ry1), (rx2, ry2), (255, 0, 255), 1)
                if stem_clear is not None:
                    self.pub_stem_clear.publish(Float32(data=float(stem_clear)))
                    cv2.putText(
                        debug_img,
                        f"StemROI Clear: {stem_clear * 100.0:.0f}%",
                        (15, 90),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.60,
                        (255, 100, 255),
                        2,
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
                            self.pt_history.append(cur_pt)
                            self.top_pt_history.append(cur_top_pt)
                    else:
                        self.outlier_counter = 0
                        self.pt_history.append(cur_pt)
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

                        # 同步滤波发布红辣椒最顶端 3D 点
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
                            (15, 60),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.65,
                            (0, 255, 0),
                            2,
                        )
                    else:
                        cv2.putText(
                            debug_img,
                            f"3D(locking {len(self.pt_history)}/{self.min_consistent})...",
                            (15, 60),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.65,
                            (0, 200, 255),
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
