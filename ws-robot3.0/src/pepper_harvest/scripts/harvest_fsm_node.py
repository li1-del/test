#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
辣椒采摘主控状态机 (v2: 修复完整 4x4 坐标旋转、扇形 IK 预检、停留在红像素最多视角)

当前阶段 (scan_only_mode: true) 流程：
  1. 展开机械臂到安全观测姿态 (避免折叠零位奇异)
  2. 采集近景稳定红像素 3D 坐标，严格按 T_base_flange @ T_flange_camera 转换到基坐标系
  3. 校验辣椒是否在 Z1 可达工作空间内 (<= max_pepper_reach_m)
  4. 生成 N 个均匀扇形圆弧视点（相机光轴精确对准辣椒），逐点做 IK/奇异点预检
  5. 用 MoveJ (非阻塞+超时保护) 依次遍历所有可达扇形点，统计每个视角的近景红色像素均值
  6. 移动并【停留在红色像素最多的视角】，打印所有视角的对比表
  7. 若 scan_only_mode=false，则继续衔接后续 15cm 剪刀果梗剪切流程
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
        self.scan_only_mode = bool(rospy.get_param("/robot/scan_only_mode", True))

        # 兼容 /hand_eye/T_flange_camera 与误缩进的 /T_flange_camera，绝不静默退回单位阵
        raw_T_fc = rospy.get_param("/hand_eye/T_flange_camera", None)
        if raw_T_fc is None:
            raw_T_fc = rospy.get_param("/T_flange_camera", None)
        if raw_T_fc is None:
            rospy.logerr("[harvest_fsm_node] 未加载到 T_flange_camera！将使用单位阵（仅限模拟）。")
            self.T_flange_cam = np.eye(4, dtype=np.float64)
        else:
            self.T_flange_cam = np.asarray(raw_T_fc, dtype=np.float64)
            rospy.loginfo("[harvest_fsm_node] 已成功加载 4x4 手眼标定矩阵 T_flange_camera。")

        self.R_flange_cam = self.T_flange_cam[:3, :3].copy()
        self.tcp_offset = np.asarray(rospy.get_param("/robot/tcp_offset_m", [0.15, 0.0, 0.0]), dtype=np.float64)
        self.stem_offset_z = float(rospy.get_param("/robot/stem_offset_z_m", 0.04))
        self.pre_cut_backoff = float(rospy.get_param("/robot/pre_cut_backoff_m", 0.06))
        self.max_cut_attempts = int(rospy.get_param("/robot/max_cut_attempts", 2))
        self.max_pepper_reach = float(rospy.get_param("/robot/max_pepper_reach_m", 0.65))

        self.fan_num_points = int(rospy.get_param("/fan_arc/num_points", 5))
        self.fan_angle_span = float(rospy.get_param("/fan_arc/angle_span_deg", 50.0))
        self.fan_min_r = float(rospy.get_param("/fan_arc/min_radius_m", 0.16))
        self.fan_max_r = float(rospy.get_param("/fan_arc/max_radius_m", 0.32))
        self.fan_min_z = float(rospy.get_param("/fan_arc/min_z_m", 0.18))
        self.fan_max_z = float(rospy.get_param("/fan_arc/max_z_m", 0.40))
        self.fan_settle_s = float(rospy.get_param("/fan_arc/settle_time_s", 0.5))

        self.arm = Z1ControllerAdapter(mock_mode=self.mock_mode)

        self.latest_red_count = 0
        self.red_count_samples = []
        self.latest_red_cam_pt = None
        self.cam_pt_samples = []
        self.safety_retreat_flag = False
        self.busy = False

        self.pub_monitor_active = rospy.Publisher("/harvest/monitor_active", Bool, queue_size=5)
        rospy.Subscriber("/pepper/red_pixel_count", Int32, self._count_cb, queue_size=10)
        rospy.Subscriber("/pepper/red_target_camera", PointStamped, self._pt_cb, queue_size=10)
        rospy.Subscriber("/harvest/safety_retreat", Bool, self._retreat_cb, queue_size=5)
        rospy.Subscriber("/harvest/start", Bool, self._start_cb, queue_size=1)
        rospy.on_shutdown(self.arm.shutdown)

        self.scissor_srv = None
        if not self.scan_only_mode:
            rospy.wait_for_service("/scissor/trigger_cut", timeout=10.0)
            self.scissor_srv = rospy.ServiceProxy("/scissor/trigger_cut", TriggerCut)

        rospy.loginfo(
            "[harvest_fsm_node] 主控状态机就绪 (scan_only_mode=%s, mock_mode=%s)，发布 /harvest/start=True 启动。",
            self.scan_only_mode, self.mock_mode,
        )

    def _count_cb(self, msg: Int32):
        self.latest_red_count = int(msg.data)
        self.red_count_samples.append(int(msg.data))

    def _pt_cb(self, msg: PointStamped):
        pt = np.array([msg.point.x, msg.point.y, msg.point.z], dtype=np.float64)
        self.latest_red_cam_pt = pt
        self.cam_pt_samples.append(pt)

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
        """严格齐次坐标转换: P_base = T_base_flange @ T_flange_camera @ P_camera"""
        T_base_flange = self.arm.get_current_flange_transform()
        pt_hom = np.array([pt_cam[0], pt_cam[1], pt_cam[2], 1.0], dtype=np.float64)
        pt_base = (T_base_flange @ self.T_flange_cam @ pt_hom)[:3]
        return pt_base

    def _measure_red_pixels(self, duration_s: float) -> int:
        """在当前视角稳定采样 duration_s 秒，返回近景红色像素中位数，抗单帧抖动。"""
        self.red_count_samples = []
        time.sleep(duration_s)
        if not self.red_count_samples:
            return self.latest_red_count
        return int(np.median(self.red_count_samples))

    def _call_scissor(self, cmd: str) -> bool:
        if self.scissor_srv is None:
            rospy.loginfo("[harvest_fsm_node] 当前为 scan_only_mode，跳过剪刀指令 '%s'", cmd)
            return True
        try:
            resp = self.scissor_srv(command=cmd)
            rospy.loginfo("[harvest_fsm_node] 剪刀指令 '%s' -> %s (%s)", cmd, resp.success, resp.message)
            return resp.success
        except rospy.ServiceException as exc:
            rospy.logerr("[harvest_fsm_node] 调用剪刀服务失败: %s", exc)
            return False

    def _fine_rl_refinement_hook(self, best_coarse_vp: dict) -> dict:
        rospy.loginfo("[harvest_fsm_node] [FINE_RL_HOOK] Phase 3 精定位预留接口，当前透传最佳粗定位视角。")
        return best_coarse_vp

    def run_harvest_cycle(self):
        rospy.loginfo("================ 开始辣椒主动视角探索 ================")

        # 0. 确保机械臂先从折叠零位展开到安全观测姿态
        self.arm.ensure_ready_state()

        # 1. 稳定采集 1.0 秒内的近景红像素 3D 目标点，取中位数作为扇形圆心
        self.cam_pt_samples = []
        time.sleep(1.0)
        if len(self.cam_pt_samples) > 0:
            cam_med = np.median(np.asarray(self.cam_pt_samples), axis=0)
            pepper_base = self._camera_point_to_base(cam_med)
            rospy.loginfo(
                "[harvest_fsm_node] 锁定近景辣椒 3D 点: cam=%s -> base=%s (样本数=%d)",
                np.round(cam_med, 3), np.round(pepper_base, 3), len(self.cam_pt_samples),
            )
        elif self.mock_mode:
            pepper_base = np.array([0.380, 0.175, 0.166], dtype=np.float64)
            rospy.loginfo("[harvest_fsm_node][MOCK] 使用模拟辣椒坐标: %s", np.round(pepper_base, 3))
        else:
            rospy.logwarn("[harvest_fsm_node] 1.0s 内未检测到近景有效红色像素，中止本次探索。")
            return

        # 工作空间可达距离校验，防止远景红背景误触发
        reach_xy = float(np.hypot(pepper_base[0], pepper_base[1]))
        if reach_xy > self.max_pepper_reach:
            rospy.logwarn(
                "[harvest_fsm_node] 目标距离基座过远 (r_xy=%.3fm > %.2fm)，判定为远背景误检，中止！",
                reach_xy, self.max_pepper_reach,
            )
            return

        # 2. 生成以辣椒一角为圆心的均匀扇形圆弧视点（相机光轴精确对准辣椒）
        ee_now = self.arm.get_current_flange_pos()
        viewpoints = generate_fan_arc_viewpoints(
            pepper_center=pepper_base,
            current_ee_pos=ee_now,
            num_points=self.fan_num_points,
            angle_span_deg=self.fan_angle_span,
            min_radius=self.fan_min_r,
            max_radius=self.fan_max_r,
            min_z=self.fan_min_z,
            max_z=self.fan_max_z,
            R_flange_cam=self.R_flange_cam,
        )

        # 3. 逐点做 IK 预检 + MoveJ 顺畅遍历，记录每个可达视角的红色像素数
        scan_records = []
        for idx, vp in enumerate(viewpoints):
            ok_ik, reason, _ = self.arm.check_pose_reachable(vp["position"], vp["quaternion"])
            rospy.loginfo(
                "[harvest_fsm_node] 扇形点 %d/%d (角 %+5.1f°, pos=%s) 预检: %s",
                idx + 1, len(viewpoints), vp["angle_deg"], np.round(vp["position"], 3), reason,
            )
            if not ok_ik:
                continue

            moved = self.arm.move_to_pose(vp["position"], vp["quaternion"], linear=False)
            if not moved:
                rospy.logwarn("    -> 扇形点 %d 移动未到位，跳过该点。", idx + 1)
                continue

            count = (
                self._measure_red_pixels(self.fan_settle_s)
                if not self.mock_mode
                else int(1200 - abs(vp["angle_deg"]) * 12)
            )
            rospy.loginfo("    -> 稳定近景红色像素数: %d", count)
            scan_records.append((count, vp))

        if not scan_records:
            rospy.logerr("[harvest_fsm_node] 所有扇形点均不可达，请检查辣椒位置或 fan_arc 半径/高度配置！")
            return

        # 4. 选出红色像素最多的视角，移动并停留在最佳视角
        best_count, best_vp = max(scan_records, key=lambda item: item[0])
        rospy.loginfo("---------------- 扇形扫描结果汇总 ----------------")
        for cnt, vp in scan_records:
            mark = "  <-- 最佳视角" if vp is best_vp else ""
            rospy.loginfo("  角度 %+5.1f° | 红像素=%5d | pos=%s%s", vp["angle_deg"], cnt, np.round(vp["position"], 3), mark)

        rospy.loginfo(
            "[harvest_fsm_node] 正在移动并停留在红像素最多的视角 (%+5.1f°, 红像素=%d)...",
            best_vp["angle_deg"], best_count,
        )
        self.arm.move_to_pose(best_vp["position"], best_vp["quaternion"], linear=False)

        if self.scan_only_mode:
            rospy.loginfo("================ 扇形探索完成，已停留在最佳视角 ================")
            return

        # 5. 后续阶段：强化学习精定位 + 15cm 剪刀果梗剪切
        refined_vp = self._fine_rl_refinement_hook(best_vp)
        self.arm.move_to_pose(refined_vp["position"], refined_vp["quaternion"], linear=False)

        stem_pos = pepper_base + np.array([0.0, 0.0, self.stem_offset_z], dtype=np.float64)
        pre_cut_pose, cut_pose = compute_flange_poses_for_stem(
            stem_pos=stem_pos,
            approach_from_pos=refined_vp["position"],
            tcp_offset=self.tcp_offset,
            pre_cut_backoff=self.pre_cut_backoff,
        )

        for attempt in range(1, self.max_cut_attempts + 1):
            rospy.loginfo("[harvest_fsm_node] 第 %d/%d 次剪切尝试...", attempt, self.max_cut_attempts)
            self._call_scissor("open")
            if not self.arm.move_to_pose(pre_cut_pose["position"], pre_cut_pose["quaternion"], linear=False):
                rospy.logwarn("[harvest_fsm_node] 预剪切点不可达，中止。")
                return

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
                rospy.logwarn("[harvest_fsm_node] 推进触发安全回退或未达，退回原位。")
                self.arm.move_home()
                return

            self._call_scissor("cut")
            self.arm.move_to_pose(pre_cut_pose["position"], pre_cut_pose["quaternion"], linear=True)
            self.arm.move_home()
            if self.mock_mode:
                break


if __name__ == "__main__":
    try:
        HarvestFSMNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
