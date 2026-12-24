#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
D435i 近景红色像素粗定位节点 (v2: 先深度过滤再找轮廓 + 时序抗跳变滤波)

改进点（针对实验室出现的远处 0.8~1.2m 红背景干扰）：
1. 先按 [min_depth_m, max_depth_m] (默认 0.12~0.60m) 对深度图做有效掩码，
   与 HSV 红色掩码取交集，彻底屏蔽远处红色物体/背景；
2. 仅统计近景工作空间内的红色像素数 /pepper/red_pixel_count（避免远背景干扰扇形视角打分）；
3. 增加滑动窗口时序中值 + 跳变剔除滤波，连续稳定后才发布 /pepper/red_target_camera。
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
        self.min_depth_m = float(rospy.get_param("/vision/min_depth_m", 0.12))
        self.max_depth_m = float(rospy.get_param("/vision/max_depth_m", 0.60))

        self.temporal_window = int(rospy.get_param("/vision/temporal_window", 5))
        self.min_consistent = int(rospy.get_param("/vision/min_consistent_frames", 3))
        self.max_jump_m = float(rospy.get_param("/vision/max_jump_m", 0.08))
        self.pt_history = deque(maxlen=self.temporal_window)

        ksize = int(rospy.get_param("/vision/morph_kernel_size", 5))
        self.kernel = np.ones((ksize, ksize), np.uint8)

        self.fx = self.fy = self.cx = self.cy = None
        self.latest_depth = None

        self.pub_count = rospy.Publisher("/pepper/red_pixel_count", Int32, queue_size=5)
        self.pub_point = rospy.Publisher("/pepper/red_target_camera", PointStamped, queue_size=5)
        self.pub_debug = rospy.Publisher("/pepper/debug_image", Image, queue_size=2)

        rospy.Subscriber(self.info_topic, CameraInfo, self._info_cb, queue_size=1)
        rospy.Subscriber(self.depth_topic, Image, self._depth_cb, queue_size=1)
        rospy.Subscriber(self.rgb_topic, Image, self._rgb_cb, queue_size=1)

        rospy.loginfo(
            "[red_detector_node] 已启动，近景深度范围: [%.2f, %.2f] m",
            self.min_depth_m, self.max_depth_m,
        )

    def _info_cb(self, msg: CameraInfo):
        if self.fx is None:
            self.fx = msg.K[0]
            self.cx = msg.K[2]
            self.fy = msg.K[4]
            self.cy = msg.K[5]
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

        # 【关键改动】先用近景深度掩码过滤，彻底剔除远处红色背景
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

        if red_pixel_count >= self.min_red_pixels:
            contours, _ = cv2.findContours(near_red_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                largest = max(contours, key=cv2.contourArea)
                M = cv2.moments(largest)
                if M["m00"] > 0 and self.latest_depth is not None and self.fx is not None:
                    u = int(M["m10"] / M["m00"])
                    v = int(M["m01"] / M["m00"])
                    cv2.drawContours(debug_img, [largest], -1, (0, 255, 0), 2)
                    cv2.circle(debug_img, (u, v), 5, (255, 0, 0), -1)

                    comp_mask = np.zeros_like(near_red_mask)
                    cv2.drawContours(comp_mask, [largest], -1, 255, -1)
                    depth_vals = self.latest_depth[comp_mask > 0]
                    valid = depth_vals[
                        np.isfinite(depth_vals)
                        & (depth_vals >= self.min_depth_m)
                        & (depth_vals <= self.max_depth_m)
                    ]
                    if valid.size > 0:
                        z = float(np.median(valid))
                        x = (u - self.cx) * z / self.fx
                        y = (v - self.cy) * z / self.fy
                        cur_pt = np.array([x, y, z], dtype=np.float64)

                        # 时序跳变过滤：与历史窗口中值差距过大则重置窗口，连续稳定才发布
                        if len(self.pt_history) > 0:
                            hist_med = np.median(np.asarray(self.pt_history), axis=0)
                            if np.linalg.norm(cur_pt - hist_med) > self.max_jump_m:
                                self.pt_history.clear()
                        self.pt_history.append(cur_pt)

                        if len(self.pt_history) >= self.min_consistent:
                            stable_pt = np.median(np.asarray(self.pt_history), axis=0)
                            pt = PointStamped()
                            pt.header = msg.header
                            pt.point.x = float(stable_pt[0])
                            pt.point.y = float(stable_pt[1])
                            pt.point.z = float(stable_pt[2])
                            self.pub_point.publish(pt)

                            cv2.putText(
                                debug_img,
                                f"3D(stable): ({stable_pt[0]:.2f}, {stable_pt[1]:.2f}, {stable_pt[2]:.2f})m",
                                (15, 60),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.65,
                                (0, 255, 0),
                                2,
                            )
        else:
            self.pt_history.clear()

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
