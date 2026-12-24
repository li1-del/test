#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
D435i 近景红色像素粗定位节点 (v3: 目标锁定 + 内核分位深度 + 抗飞点 EMA/死区滤波)

解决 3D(stable) 数值乱跳的 4 层联合滤波（且不影响下游 /pepper/red_pixel_count 实时性）：
1. 深度优先掩码：先用 [min_depth_m, max_depth_m] (0.12~0.60m) 屏蔽远处红背景；
2. 轮廓锁定滞回：当叶片把辣椒分成多个红块时，优先追踪上一帧锁定位置附近的红块，
   只有新红块面积达到旧块的 track_switch_ratio 倍（默认 1.5x）才切换，防止两块红斑来回抢焦点；
3. 内核腐蚀 + 分位深度：对选中红斑向内腐蚀去掉边缘叶/背景穿帮像素，再取 20%~60% 分位段中值；
4. 异常帧拒绝 + 中值 + EMA + 3mm 死区：单帧深度飞点直接丢弃（不再清空窗口导致闪烁），
   仅当连续 outlier_reset_frames 帧都处于新位置（例如机械臂移动后）才平滑重锁。
"""

from collections import deque

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32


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

        self.lower1 = np.array(rospy.get_param("/vision/hsv_red_lower_1", [0, 100, 70]), dtype=np.uint8)
        self.upper1 = np.array(rospy.get_param("/vision/hsv_red_upper_1", [10, 255, 255]), dtype=np.uint8)
        self.lower2 = np.array(rospy.get_param("/vision/hsv_red_lower_2", [170, 100, 70]), dtype=np.uint8)
        self.upper2 = np.array(rospy.get_param("/vision/hsv_red_upper_2", [180, 255, 255]), dtype=np.uint8)

        self.min_red_pixels = int(rospy.get_param("/vision/min_red_pixels", 80))
        self.min_contour_area = float(rospy.get_param("/vision/min_contour_area", 50.0))
        self.min_depth_m = float(rospy.get_param("/vision/min_depth_m", 0.12))
        self.max_depth_m = float(rospy.get_param("/vision/max_depth_m", 0.60))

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

        ksize = int(rospy.get_param("/vision/morph_kernel_size", 5))
        self.kernel = np.ones((ksize, ksize), np.uint8)
        erode_k = max(1, 2 * self.depth_erode_px + 1)
        self.erode_kernel = np.ones((erode_k, erode_k), np.uint8)

        self.fx = self.fy = self.cx = self.cy = None
        self.latest_depth = None

        self.pub_count = rospy.Publisher("/pepper/red_pixel_count", Int32, queue_size=5)
        self.pub_point = rospy.Publisher("/pepper/red_target_camera", PointStamped, queue_size=5)
        self.pub_debug = rospy.Publisher("/pepper/debug_image", Image, queue_size=2)

        rospy.Subscriber(self.info_topic, CameraInfo, self._info_cb, queue_size=1)
        rospy.Subscriber(self.depth_topic, Image, self._depth_cb, queue_size=1)
        rospy.Subscriber(self.rgb_topic, Image, self._rgb_cb, queue_size=1)

        rospy.loginfo(
            "[red_detector_node] v3 已启动，近景深度: [%.2f, %.2f]m, EMA=%.2f, 死区=%.1fmm",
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

    def _select_stable_contour(self, contours):
        """
        带位置滞回的轮廓选择：
        - 过滤面积小于 min_contour_area 的微小噪点；
        - 若上一帧已锁定某红块，优先继续追踪距离该中心 80px 以内的红块，
          只有其他红块面积 >= track_switch_ratio * 追踪块面积 时才切换，防止两块红斑交替抢焦点。
        """
        candidates = []
        for cnt in contours:
            area = float(cv2.contourArea(cnt))
            if area < self.min_contour_area:
                continue
            M = cv2.moments(cnt)
            if M["m00"] <= 0:
                continue
            u = float(M["m10"] / M["m00"])
            v = float(M["m01"] / M["m00"])
            candidates.append((cnt, area, u, v))

        if not candidates:
            return None

        largest = max(candidates, key=lambda item: item[1])
        if self.prev_uv is None:
            return largest

        pu, pv = self.prev_uv
        near_prev = [
            item for item in candidates if np.hypot(item[2] - pu, item[3] - pv) <= 80.0
        ]
        if near_prev:
            tracked = max(near_prev, key=lambda item: item[1])
            if largest[1] < tracked[1] * self.track_switch_ratio:
                return tracked
        return largest

    def _estimate_core_depth(self, near_red_mask: np.ndarray, contour) -> float:
        """
        对选中红斑向内腐蚀去掉边缘叶/背景穿帮像素，再取 [p_low, p_high] 分位段中值深度。
        """
        comp_mask = np.zeros_like(near_red_mask)
        cv2.drawContours(comp_mask, [contour], -1, 255, -1)

        # 向内腐蚀：若腐蚀后仍有足够有效像素，则只用内核像素测深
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

    def _rgb_cb(self, msg: Image):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            rospy.logwarn_throttle(5.0, "[red_detector_node] RGB 图转换失败: %s", exc)
            return

        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask1 = cv2.inRange(hsv, self.lower1, self.upper1)
        mask2 = cv2.inRange(hsv, self.lower2, self.upper2)
        red_mask = cv2.bitwise_or(mask1, mask2)

        # 1. 深度优先掩码：先屏蔽远处红色背景
        if self.latest_depth is not None and self.latest_depth.shape[:2] == red_mask.shape[:2]:
            depth_valid = (
                np.isfinite(self.latest_depth)
                & (self.latest_depth >= self.min_depth_m)
                & (self.latest_depth <= self.max_depth_m)
            )
            near_red_mask = np.where(depth_valid, red_mask, 0).astype(np.uint8)
        else:
            near_red_mask = red_mask

        near_red_mask = cv2.morphologyEx(near_red_mask, cv2.MORPH_OPEN, self.kernel)
        near_red_mask = cv2.morphologyEx(near_red_mask, cv2.MORPH_CLOSE, self.kernel)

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
            selected = self._select_stable_contour(contours)
            if selected is not None:
                cnt, area, u_f, v_f = selected
                u, v = int(round(u_f)), int(round(v_f))
                cv2.drawContours(debug_img, [cnt], -1, (0, 255, 0), 2)
                cv2.circle(debug_img, (u, v), 5, (255, 0, 0), -1)

                z = self._estimate_core_depth(near_red_mask, cnt)
                if z > 0.0:
                    got_valid_sample = True
                    self.miss_counter = 0
                    self.prev_uv = (u_f, v_f)
                    self.prev_area = area

                    x = (u_f - self.cx) * z / self.fx
                    y = (v_f - self.cy) * z / self.fy
                    cur_pt = np.array([x, y, z], dtype=np.float64)

                    # 异常帧拒绝 + 连续多帧才重置（杜绝单帧深度毛刺清零闪烁）
                    ref_pt = (
                        self.ema_pt
                        if self.ema_pt is not None
                        else (np.median(np.asarray(self.pt_history), axis=0) if len(self.pt_history) > 0 else None)
                    )
                    if ref_pt is not None and float(np.linalg.norm(cur_pt - ref_pt)) > self.max_jump_m:
                        self.outlier_counter += 1
                        if self.outlier_counter >= self.outlier_reset_frames:
                            # 目标确实移动到了新位置（例如机械臂换了视角），重新锁定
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

                        # 3mm 死区：微小量化噪声不更新末位数字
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
