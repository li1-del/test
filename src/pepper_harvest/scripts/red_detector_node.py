#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
D435i 红色像素粗定位节点 (Phase 0/1)
- 提取画面中的红色像素掩码（HSV 双区间 + 形态学去噪）
- 发布当前红色像素总数 /pepper/red_pixel_count（供扇形圆弧扫描对比视角）
- 利用对齐深度图的中值深度反投影，发布辣椒红色区域质心的 3D 坐标 /pepper/red_target_camera
"""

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

        # 读取视觉参数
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
        self.max_depth_m = float(rospy.get_param("/vision/max_depth_m", 1.50))
        ksize = int(rospy.get_param("/vision/morph_kernel_size", 5))
        self.kernel = np.ones((ksize, ksize), np.uint8)

        self.fx = self.fy = self.cx = self.cy = None
        self.latest_depth = None

        # 发布者
        self.pub_count = rospy.Publisher("/pepper/red_pixel_count", Int32, queue_size=5)
        self.pub_point = rospy.Publisher("/pepper/red_target_camera", PointStamped, queue_size=5)
        self.pub_debug = rospy.Publisher("/pepper/debug_image", Image, queue_size=2)

        # 订阅者
        rospy.Subscriber(self.info_topic, CameraInfo, self._info_cb, queue_size=1)
        rospy.Subscriber(self.depth_topic, Image, self._depth_cb, queue_size=1)
        rospy.Subscriber(self.rgb_topic, Image, self._rgb_cb, queue_size=1)

        rospy.loginfo("[red_detector_node] 已启动，等待 D435i 图像...")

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
            # RealSense 常见 16UC1 (毫米) 或 32FC1 (米)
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
        mask = cv2.bitwise_or(mask1, mask2)

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)

        red_pixel_count = int(np.count_nonzero(mask))
        self.pub_count.publish(Int32(data=red_pixel_count))

        debug_img = bgr.copy()
        cv2.putText(
            debug_img,
            f"Red Pixels: {red_pixel_count}",
            (15, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 255, 255),
            2,
        )

        if red_pixel_count >= self.min_red_pixels:
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            largest = max(contours, key=cv2.contourArea)
            M = cv2.moments(largest)
            if M["m00"] > 0:
                u = int(M["m10"] / M["m00"])
                v = int(M["m01"] / M["m00"])
                cv2.drawContours(debug_img, [largest], -1, (0, 255, 0), 2)
                cv2.circle(debug_img, (u, v), 5, (255, 0, 0), -1)

                # 计算最大红色连通域内的有效中值深度
                if self.latest_depth is not None and self.fx is not None:
                    comp_mask = np.zeros_like(mask)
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

                        pt = PointStamped()
                        pt.header = msg.header
                        pt.point.x = x
                        pt.point.y = y
                        pt.point.z = z
                        self.pub_point.publish(pt)

                        cv2.putText(
                            debug_img,
                            f"3D: ({x:.2f}, {y:.2f}, {z:.2f})m",
                            (15, 60),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.7,
                            (0, 255, 0),
                            2,
                        )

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
