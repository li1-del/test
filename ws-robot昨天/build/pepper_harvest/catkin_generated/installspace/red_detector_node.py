#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
D435i 近景红色像素粗定位节点 (v4: 暗光 Lab+CLAHE 多特征分割 + 枝叶遮挡同株聚类 + 4层抗跳变滤波)

v4 核心升级（专治“光线暗识别不到”与“被枝叶遮挡后绿框很小/分割残缺”）：
1. 亮度解耦多特征融合（暗光不漏、背景不误报）：
   - 对 CIE Lab 的 L* 通道做 CLAHE 局部自适应提亮，拉出树叶阴影中的暗红辣椒；
   - 结合【强特征种子】(高置信 HSV 或强 Lab a*) + 【暗部宽松候选】(CLAHE-HSV 或中强 Lab a*)，
     并用红色优势门控 (R-G、R-B) 拦截暗灰/深棕/绿叶误报；
   - 通过滞回区域生长（仅保留与强红种子连通或邻近的暗部红像素），把暗光辣椒完整轮廓补全！
2. 细缝保护形态学：
   - 3x3 椭圆开运算去噪同时保住枝叶缝隙里的细长红条，5x5 椭圆闭运算桥接细枝与高光断口。
3. 深度感知的枝叶遮挡碎片同株聚类：
   - 当树叶把同一颗辣椒切成 2~3 块红斑时，自动按分辨率缩放的距离阈值 (occlusion_merge_px)
     与深度一致性阈值 (occlusion_merge_depth_m=5cm) 将同株碎片合并为一个整体目标；
   - 绿线勾出每块真实红像素轮廓 + 青色外框框出整颗遮挡辣椒，3D 质心与核深度基于合并整体解算，
     不再只框一小角，同时完整保留 v3 的 4 层抗跳变 3D(stable) 滤波！
"""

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

        # 果梗先验兴趣区 (Stem-ROI) 通透率指标（只读，为阶段 2 RL 奖励提供实测数据）
        self.stem_roi_h_ratio = float(rospy.get_param("/vision/stem_roi_height_ratio", 0.35))
        self.stem_roi_fg_margin_m = float(rospy.get_param("/vision/stem_roi_fg_margin_m", 0.025))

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
        self.pub_stem_clear = rospy.Publisher("/pepper/stem_roi_clear_ratio", Float32, queue_size=5)
        self.pub_debug = rospy.Publisher("/pepper/debug_image", Image, queue_size=2)

        rospy.Subscriber(self.info_topic, CameraInfo, self._info_cb, queue_size=1)
        rospy.Subscriber(self.depth_topic, Image, self._depth_cb, queue_size=1)
        rospy.Subscriber(self.rgb_topic, Image, self._rgb_cb, queue_size=1)

        rospy.loginfo(
            "[red_detector_node] v4.7 已启动 (暗光Lab+CLAHE + 高光空洞回填 + 遮挡聚类 + StemROI通透率, 深度:[%.2f,%.2f]m, EMA=%.2f, 死区=%.1fmm)",
            self.min_depth_m, self.max_depth_m, self.ema_alpha, self.deadband_m * 1000.0,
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
        self.outlier_counter = 0
        self.prev_uv = None
        self.prev_area = 0.0

    def _segment_red_mask(self, bgr: np.ndarray) -> np.ndarray:
        """
        暗光鲁棒 + 枝叶抗干扰红色分割：
        1. CIE Lab 亮度解耦：对 L* 做 CLAHE 局部提亮，a* 通道天然抗暗光并抑制绿叶；
        2. 红色优势门控 (R-G, R-B)：过滤灰黑/深棕阴影误报；
        3. 双阈值滞回区域生长：用高置信核心种子去激活相连的暗部辣椒边缘像素。
        """
        lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
        l_ch, a_ch, b_ch = cv2.split(lab)

        if self.enable_clahe:
            l_enh = self.clahe.apply(l_ch)
            bgr_enh = cv2.cvtColor(cv2.merge((l_enh, a_ch, b_ch)), cv2.COLOR_LAB2BGR)
        else:
            l_enh = l_ch
            bgr_enh = bgr

        # 红色优势门控（使用 int16 避免溢出且零浮点除法开销）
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

        # 强红核心种子（原图 HSV 强红 OR Lab 强 a*，均需过红优势门控）
        hsv_raw = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        hsv_core = cv2.bitwise_or(
            cv2.inRange(hsv_raw, self.lower1, self.upper1),
            cv2.inRange(hsv_raw, self.lower2, self.upper2),
        )
        lab_core = (a_ch >= self.lab_a_core_min) & red_guard
        core_mask = ((hsv_core > 0) & red_guard) | lab_core

        # 暗部宽松候选（CLAHE 提亮图 HSV 宽松红 OR Lab 中强 a*，均需过红优势门控）
        hsv_enh = cv2.cvtColor(bgr_enh, cv2.COLOR_BGR2HSV)
        hsv_rel = cv2.bitwise_or(
            cv2.inRange(hsv_enh, self.rel_lower1, self.rel_upper1),
            cv2.inRange(hsv_enh, self.rel_lower2, self.rel_upper2),
        )
        lab_rel = (a_ch >= self.lab_a_relaxed_min) & red_guard
        relaxed_u8 = np.where((((hsv_rel > 0) & red_guard) | lab_rel | core_mask), 255, 0).astype(np.uint8)

        # 滞回区域生长：仅保留内部包含至少 1 个强红种子的宽松连通域（补全暗边但不引入暗背景误报）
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
        """
        光滑红辣椒表面白色高光反光空洞回填：
        - 仅在红斑轮廓的凸包（或紧邻闭合区）内，把亮度高(V>=specular_v_min)、低饱和度(S<=specular_s_max)
          且与红斑同深度(|d - z_red| <= specular_depth_tol_m)的反光像素补回掩码；
        - 严格限定在凸包与同深度内，绝不误吞背景白墙或树叶！
        """
        if not self.enable_specular_fill or self.latest_depth is None:
            return near_red_mask
        if int(np.count_nonzero(near_red_mask)) < self.min_red_pixels // 2:
            return near_red_mask

        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        spec_cand = (hsv[:, :, 2] >= self.specular_v_min) & (hsv[:, :, 1] <= self.specular_s_max)
        if not np.any(spec_cand):
            return near_red_mask

        # 先做一次小范围闭运算桥接被高光切开的两段同椒红斑，仅用于生成安全凸包范围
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

            # 取该红斑本身的真实中值深度作为基准
            red_in_hull = (near_red_mask > 0) & (hull_mask > 0)
            d_red = self.latest_depth[red_in_hull]
            d_red = d_red[np.isfinite(d_red) & (d_red >= self.min_depth_m) & (d_red <= self.max_depth_m)]
            if d_red.size < 10:
                continue
            z_ref = float(np.median(d_red))

            # 仅回填位于凸包内、满足高光条件且深度与辣椒本体一致（±4cm）的像素
            d_match = np.isfinite(self.latest_depth) & (
                np.abs(self.latest_depth - z_ref) <= self.specular_depth_tol_m
            )
            add_spec = (hull_mask > 0) & spec_cand & d_match
            filled[add_spec] = 255

        # 顺手填平被红像素完全包围的极小内部高光孔洞
        filled = cv2.morphologyEx(filled, cv2.MORPH_CLOSE, self.close_kernel)
        return filled

    def _compute_stem_roi_clear_ratio(self, merged_bbox, core_z: float):
        """
        计算辣椒正上方【果梗先验兴趣区 (Stem-ROI)】的前景无遮挡通透率 (0.0~1.0)：
        - 统计 Stem-ROI 内深度未显著近于辣椒 (非前景叶片遮挡) 的有效像素比例；
        - 为阶段 2 RL 精定位的 Stem-ROI 遮挡率下降奖励提供零侵入实测数据。
        """
        if self.latest_depth is None or core_z <= 0.0:
            return None, None
        img_h, img_w = self.latest_depth.shape[:2]
        bx, by, bw, bh = merged_bbox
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

        # 深度比辣椒更近超过 stem_roi_fg_margin_m 的像素视为前景树叶/枝条遮挡
        fg_occluded = valid & (roi_d < (core_z - self.stem_roi_fg_margin_m))
        clear_ratio = 1.0 - float(np.count_nonzero(fg_occluded)) / float(np.count_nonzero(valid))
        return max(0.0, min(1.0, clear_ratio)), (rx1, ry1, rx2, ry2)

    def _bbox_gap(self, box_a, box_b) -> float:
        """计算两个轴对齐外接框 (x, y, w, h) 之间的最短像素间隙（重叠则为 0）。"""
        ax1, ay1, aw, ah = box_a
        bx1, by1, bw, bh = box_b
        ax2, ay2 = ax1 + aw, ay1 + ah
        bx2, by2 = bx1 + bw, by1 + bh
        dx = max(0.0, max(ax1 - bx2, bx1 - ax2))
        dy = max(0.0, max(ay1 - by2, by1 - ay2))
        return float(np.hypot(dx, dy))

    def _estimate_core_depth(self, mask_shape, contours) -> float:
        """
        对单个或合并后的红斑轮廓向内腐蚀去掉边缘叶/背景穿帮像素，再取 [p_low, p_high] 分位段中值深度。
        """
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
        """
        目标锁定 + 枝叶遮挡碎片同株聚类：
        1. 用位置滞回选出稳定的主锚点红块（防不同辣椒之间跳变）；
        2. 以主锚点为种子，把空间间隙 <= occlusion_merge_px * scale 且深度差 <= occlusion_merge_depth_m
           的相邻碎片全部合并为同一颗辣椒；
        3. 返回 (merged_contours, total_area, weighted_u, weighted_v, merged_bbox, core_z)。
        """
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

        # 选定主锚点（带滞回锁定）
        largest = max(items, key=lambda it: it["area"])
        anchor = largest
        if self.prev_uv is not None:
            pu, pv = self.prev_uv
            near_prev = [it for it in items if np.hypot(it["u"] - pu, it["v"] - pv) <= track_radius_px]
            if near_prev:
                tracked = max(near_prev, key=lambda it: it["area"])
                if largest["area"] < tracked["area"] * self.track_switch_ratio:
                    anchor = tracked

        # 迭代聚类同株遮挡碎片（既满足 2D 间隙小，又满足 3D 深度一致，防止合并前后两颗不同辣椒）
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

        # 1. 暗光鲁棒 Lab+CLAHE+HSV 多特征红色分割
        red_mask = self._segment_red_mask(bgr)

        # 2. 深度优先掩码：先屏蔽远处红色背景
        if self.latest_depth is not None and self.latest_depth.shape[:2] == red_mask.shape[:2]:
            depth_valid = (
                np.isfinite(self.latest_depth)
                & (self.latest_depth >= self.min_depth_m)
                & (self.latest_depth <= self.max_depth_m)
            )
            near_red_mask = np.where(depth_valid, red_mask, 0).astype(np.uint8)
        else:
            near_red_mask = red_mask

        # 3. 细缝保护形态学 + 光滑表皮高光空洞回填
        near_red_mask = cv2.morphologyEx(near_red_mask, cv2.MORPH_OPEN, self.open_kernel)
        near_red_mask = cv2.morphologyEx(near_red_mask, cv2.MORPH_CLOSE, self.close_kernel)
        near_red_mask = self._fill_specular_holes(near_red_mask, bgr)

        # /pepper/red_pixel_count 保持实时发布，供扇形视角打分使用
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

                # 绿线勾出同一颗辣椒的全部有效红斑轮廓，青色外框圈出整颗被遮挡的辣椒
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
                cv2.circle(debug_img, (u, v), 5, (255, 0, 0), -1)

                # 计算并发布果梗先验兴趣区 (Stem-ROI) 通透率（只读指标）
                stem_clear, roi_box = self._compute_stem_roi_clear_ratio(merged_bbox, z)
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

                    # 4. 异常帧拒绝 + 9帧中值 + EMA + 3mm 死区（完整保留 v3 抗跳变能力）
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
                            self.outlier_counter = 0
                            self.pt_history.append(cur_pt)
                    else:
                        self.outlier_counter = 0
                        self.pt_history.append(cur_pt)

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
