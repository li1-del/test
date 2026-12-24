#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
辣椒采摘主控状态机 (Phase 0/1 最小闭环)

严格串联你的四阶段思路：
  IDLE
   -> DETECT_RED_CORNER          (读取 D435i 红色像素 3D 点，结合手眼标定转到基坐标系)
   -> COARSE_FAN_SCAN            (围绕辣椒一角生成 5 个扇形圆弧点，逐点记录红像素数，选最多点)
   -> FINE_RL_HOOK               (预留接口：Phase 3 接入强化学习局部精定位策略)
   -> COMPUTE_STEM_AND_PRE_CUT   (基于辣椒位置 + 向上偏置算果梗，结合 20cm TCP 算预剪切与剪切位姿)
   -> APPROACH_WITH_VEL_MONITOR  (张开剪刀，开启关节角速度监测，直线慢速推进；若触发回退则实时急停并回原位)
   -> TRIGGER_SCISSOR_CUT        (调用 /scissor/trigger_cut 剪切)
   -> RETURN_HOME                (回原位，支持二次剪切)
"""

import time

import numpy as np
import rospy
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool, Int32

from fan_arc_planner import compute_flange_poses_for_stem, generate_fan_arc_viewpoints
from pepper_harvest.srv import TriggerCut
from z1_controller_adapter import Z1ControllerAdapter


class HarvestFSMNode:
    def __init__(self):
        rospy.init_node("harvest_fsm_node", anonymous=False)

        self.mock_mode = bool(rospy.get_param("~mock_mode", True))
        self.T_flange_cam = np.asarray(
            rospy.get_param("/hand_eye/T_flange_camera", np.eye(4).tolist()), dtype=np.float64
        )
        self.hand_eye_calibrated = bool(rospy.get_param("/hand_eye/calibrated", False))

        self.tcp_offset = np.asarray(rospy.get_param("/robot/tcp_offset_m", [0.0, 0.0, 0.20]), dtype=np.float64)
        self.stem_offset_z = float(rospy.get_param("/robot/stem_offset_z_m", 0.04))
        self.pre_cut_backoff = float(rospy.get_param("/robot/pre_cut_backoff_m", 0.06))
        self.max_cut_attempts = int(rospy.get_param("/robot/max_cut_attempts", 2))

        self.fan_num_points = int(rospy.get_param("/fan_arc/num_points", 5))
        self.fan_angle_span = float(rospy.get_param("/fan_arc/angle_span_deg", 60.0))
        self.fan_min_r = float(rospy.get_param("/fan_arc/min_radius_m", 0.18))
        self.fan_max_r = float(rospy.get_param("/fan_arc/max_radius_m", 0.45))

        self.arm = Z1ControllerAdapter(mock_mode=self.mock_mode)

        self.latest_red_count = 0
        self.latest_red_cam_pt = None
        self.safety_retreat_flag = False
        self.busy = False

        self.pub_monitor_active = rospy.Publisher("/harvest/monitor_active", Bool, queue_size=5)
        rospy.Subscriber("/pepper/red_pixel_count", Int32, self._count_cb, queue_size=5)
        rospy.Subscriber("/pepper/red_target_camera", PointStamped, self._pt_cb, queue_size=5)
        rospy.Subscriber("/harvest/safety_retreat", Bool, self._retreat_cb, queue_size=5)
        rospy.Subscriber("/harvest/start", Bool, self._start_cb, queue_size=1)
        rospy.on_shutdown(self.arm.shutdown)

        rospy.wait_for_service("/scissor/trigger_cut", timeout=10.0)
        self.scissor_srv = rospy.ServiceProxy("/scissor/trigger_cut", TriggerCut)

        if not self.hand_eye_calibrated:
            rospy.logwarn(
                "[harvest_fsm_node] 注意: hand_eye_calibration.yaml 仍为默认单位阵，"
                "上真机前请填入你的 4x4 手眼标定矩阵并将 calibrated 设为 true！"
            )
        rospy.loginfo("[harvest_fsm_node] 主控状态机已就绪，发布 /harvest/start=True 开始流程。")

    def _count_cb(self, msg: Int32):
        self.latest_red_count = int(msg.data)

    def _pt_cb(self, msg: PointStamped):
        self.latest_red_cam_pt = np.array([msg.point.x, msg.point.y, msg.point.z], dtype=np.float64)

    def _retreat_cb(self, msg: Bool):
        if msg.data:
            self.safety_retreat_flag = True

    def _start_cb(self, msg: Bool):
        if msg.data and not self.busy:
            self.busy = True
            try:
                self.run_harvest_cycle()
            finally:
                self.pub_monitor_active.publish(Bool(data=False))
                self.busy = False

    def _camera_point_to_base(self, pt_cam: np.ndarray) -> np.ndarray:
        """将相机坐标系下的 3D 点转换到机械臂基坐标系（Phase 0 简化版，后续可直接接 TF2）。"""
        pt_hom = np.array([pt_cam[0], pt_cam[1], pt_cam[2], 1.0], dtype=np.float64)
        pt_flange = (self.T_flange_cam @ pt_hom)[:3]
        return self.arm.get_current_flange_pos() + pt_flange

    def _call_scissor(self, cmd: str) -> bool:
        try:
            resp = self.scissor_srv(command=cmd)
            rospy.loginfo("[harvest_fsm_node] 剪刀指令 '%s' -> %s (%s)", cmd, resp.success, resp.message)
            return resp.success
        except rospy.ServiceException as exc:
            rospy.logerr("[harvest_fsm_node] 调用剪刀服务失败: %s", exc)
            return False

    def _fine_rl_refinement_hook(self, best_coarse_vp: dict) -> dict:
        """
        Phase 3 强化学习局部精定位预留接口。
        输入：粗定位红像素最多的扇形视点 best_coarse_vp
        输出：经 RL 策略微调后的最佳观测/进给视点（当前 Phase 0 直接透传粗定位结果）
        """
        rospy.loginfo("[harvest_fsm_node] [FINE_RL_HOOK] 当前为 Phase 0 透传，后续接入 RL 精定位。")
        return best_coarse_vp

    def run_harvest_cycle(self):
        rospy.loginfo("================ 开始辣椒采摘闭环 ================")

        # 1. 获取初始红色像素 3D 目标点
        if self.latest_red_cam_pt is not None:
            pepper_base = self._camera_point_to_base(self.latest_red_cam_pt)
        elif self.mock_mode:
            pepper_base = np.array([0.55, 0.05, 0.28], dtype=np.float64)
            rospy.loginfo("[harvest_fsm_node][MOCK] 使用模拟辣椒坐标: %s", np.round(pepper_base, 3))
        else:
            rospy.logwarn("[harvest_fsm_node] 未检测到红色像素 3D 坐标，中止本次任务。")
            return

        # 2. 扇形圆弧粗定位扫描
        ee_now = self.arm.get_current_flange_pos()
        viewpoints = generate_fan_arc_viewpoints(
            pepper_center=pepper_base,
            current_ee_pos=ee_now,
            num_points=self.fan_num_points,
            angle_span_deg=self.fan_angle_span,
            min_radius=self.fan_min_r,
            max_radius=self.fan_max_r,
        )

        best_vp = viewpoints[0]
        best_red_pixels = -1
        for idx, vp in enumerate(viewpoints):
            rospy.loginfo(
                "[harvest_fsm_node] 扇形探索 %d/%d (角度 %+5.1f°)",
                idx + 1, len(viewpoints), vp["angle_deg"],
            )
            self.arm.move_to_pose(vp["position"], vp["quaternion"], linear=False)
            time.sleep(0.3)
            count = self.latest_red_count if not self.mock_mode else int(1000 - abs(vp["angle_deg"]) * 10)
            rospy.loginfo("    -> 当前红色像素数: %d", count)
            if count > best_red_pixels:
                best_red_pixels = count
                best_vp = vp

        rospy.loginfo(
            "[harvest_fsm_node] 粗定位完成，最佳视角: %+5.1f° (红像素=%d)",
            best_vp["angle_deg"], best_red_pixels,
        )

        # 3. 强化学习精定位钩子
        refined_vp = self._fine_rl_refinement_hook(best_vp)
        self.arm.move_to_pose(refined_vp["position"], refined_vp["quaternion"], linear=False)

        # 4. 计算果梗坐标（辣椒上方偏移）与 20cm 剪刀 TCP 对应的法兰位姿
        stem_pos = pepper_base + np.array([0.0, 0.0, self.stem_offset_z], dtype=np.float64)
        pre_cut_pose, cut_pose = compute_flange_poses_for_stem(
            stem_pos=stem_pos,
            approach_from_pos=refined_vp["position"],
            tcp_offset=self.tcp_offset,
            pre_cut_backoff=self.pre_cut_backoff,
        )

        # 5. 支持最多 max_cut_attempts 次剪切（含实时角速度安全回退监测）
        for attempt in range(1, self.max_cut_attempts + 1):
            rospy.loginfo("[harvest_fsm_node] 第 %d/%d 次剪切尝试...", attempt, self.max_cut_attempts)
            self._call_scissor("open")
            self.arm.move_to_pose(pre_cut_pose["position"], pre_cut_pose["quaternion"], linear=False)

            # 开启关节角速度下降监测，直线慢速推进到果梗位置（支持推进中途实时急停）
            self.safety_retreat_flag = False
            self.pub_monitor_active.publish(Bool(data=True))
            reached = self.arm.move_to_pose(
                cut_pose["position"],
                cut_pose["quaternion"],
                linear=True,
                abort_check=lambda: self.safety_retreat_flag,
            )
            self.pub_monitor_active.publish(Bool(data=False))

            if self.safety_retreat_flag or not reached:
                rospy.logwarn("[harvest_fsm_node] 推进被安全回退中断或规划未达！立即退回原位。")
                self.arm.move_home()
                return

            # 到达果梗，触发剪切并退回原位
            self._call_scissor("cut")
            self.arm.move_to_pose(pre_cut_pose["position"], pre_cut_pose["quaternion"], linear=True)
            self.arm.move_home()

            if self.mock_mode:
                rospy.loginfo("[harvest_fsm_node][MOCK] 模拟剪切完成，结束闭环。")
                break

        rospy.loginfo("================ 辣椒采摘闭环结束 ================")


if __name__ == "__main__":
    try:
        HarvestFSMNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
