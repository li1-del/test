#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
辣椒采摘主控状态机 (v4.1: 明确区分 MOCK 模拟像素与真机实测像素 + 相机光心居中扇形 + 防爆红自愈)

v4.1 改进：
1. 在 mock_mode=true（无硬件软件干跑）下，明确标注 “[MOCK 模拟假数据，真机未动]”，
   避免与真机实测像素混淆；mock_mode=false 时严格等待真机到位 + 稳定采样后再读取真实相机像素。
2. 保留 v4 全部升级：相机光心居中扇形 + 完整手眼平移 t_flange_cam 反推法兰、
   max_pepper_reach_m=0.95m、3.0s 智能锁定、自动兜底加载 YAML 与异常防崩溃保护。
"""

import os
import sys
import time
import traceback

import numpy as np
import rospy
import yaml
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool, Float32, Int32

# 强制将源码 scripts 目录置顶到 sys.path[0]，防止 roslaunch/rosrun 经由
# devel/lib/pepper_harvest/ 中继桩启动时误导入旧版同名桩文件导致 ImportError
_SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if _SCRIPT_DIR in sys.path:
    sys.path.remove(_SCRIPT_DIR)
sys.path.insert(0, _SCRIPT_DIR)

from fan_arc_planner import compute_flange_poses_for_stem, generate_fan_arc_viewpoints
from pepper_harvest.srv import TriggerCut
from z1_controller_adapter import Z1ControllerAdapter


class HarvestFSMNode:
    def __init__(self):
        rospy.init_node("harvest_fsm_node", anonymous=False)

        # 若用户直接 python harvest_fsm_node.py 启动而未通过 roslaunch 加载参数，自动从本地 YAML 兜底加载
        self._ensure_yaml_params_loaded()

        self.mock_mode = bool(rospy.get_param("~mock_mode", True))
        self.scan_only_mode = bool(rospy.get_param("/robot/scan_only_mode", True))

        # 兼容 /hand_eye/T_flange_camera 与误缩进的 /T_flange_camera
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
        self.t_flange_cam = self.T_flange_cam[:3, 3].copy()
        self.tcp_offset = np.asarray(rospy.get_param("/robot/tcp_offset_m", [0.20, 0.0, 0.0]), dtype=np.float64)
        self.stem_offset_z = float(rospy.get_param("/robot/stem_offset_z_m", 0.04))
        self.pre_cut_backoff = float(rospy.get_param("/robot/pre_cut_backoff_m", 0.06))
        self.max_cut_attempts = int(rospy.get_param("/robot/max_cut_attempts", 2))
        self.max_pepper_reach = float(rospy.get_param("/robot/max_pepper_reach_m", 1.05))
        self.target_lock_timeout_s = float(rospy.get_param("/robot/target_lock_timeout_s", 3.0))

        self.fan_num_points = int(rospy.get_param("/fan_arc/num_points", 5))
        self.fan_angle_span = float(rospy.get_param("/fan_arc/angle_span_deg", 44.0))
        self.fan_min_r = float(rospy.get_param("/fan_arc/min_radius_m", 0.36))
        self.fan_max_r = float(rospy.get_param("/fan_arc/max_radius_m", 0.48))
        self.fan_min_z = float(rospy.get_param("/fan_arc/min_z_m", 0.18))
        self.fan_max_z = float(rospy.get_param("/fan_arc/max_z_m", 0.52))
        self.fan_settle_s = float(rospy.get_param("/fan_arc/settle_time_s", 0.5))

        self.arm = Z1ControllerAdapter(mock_mode=self.mock_mode)

        self.latest_red_count = 0
        self.red_count_samples = []
        self.latest_stem_clear = -1.0
        self.stem_clear_samples = []
        self.latest_red_cam_pt = None
        self.cam_pt_samples = []
        self.safety_retreat_flag = False
        self.busy = False

        self.pub_monitor_active = rospy.Publisher("/harvest/monitor_active", Bool, queue_size=5)
        rospy.Subscriber("/pepper/red_pixel_count", Int32, self._count_cb, queue_size=10)
        rospy.Subscriber("/pepper/stem_roi_clear_ratio", Float32, self._stem_clear_cb, queue_size=10)
        rospy.Subscriber("/pepper/red_target_camera", PointStamped, self._pt_cb, queue_size=10)
        rospy.Subscriber("/harvest/safety_retreat", Bool, self._retreat_cb, queue_size=5)
        rospy.Subscriber("/harvest/start", Bool, self._start_cb, queue_size=1)
        rospy.on_shutdown(self.arm.shutdown)

        self.scissor_srv = None
        if not self.scan_only_mode:
            try:
                rospy.wait_for_service("/scissor/trigger_cut", timeout=10.0)
                self.scissor_srv = rospy.ServiceProxy("/scissor/trigger_cut", TriggerCut)
            except rospy.ROSException:
                rospy.logwarn("[harvest_fsm_node] 未检测到 /scissor/trigger_cut 服务，剪切动作将被跳过。")

        mode_hint = "（纯软件模拟：机械臂不会真动，像素数为演示假数据）" if self.mock_mode else "（真机模式）"
        rospy.loginfo(
            "[harvest_fsm_node] v4.7 主控状态机就绪 (scan_only_mode=%s, mock_mode=%s, traj_mode=%s, max_reach=%.2fm)%s，发布 /harvest/start=True 启动。",
            self.scan_only_mode, self.mock_mode, self.arm.z1_traj_mode, self.max_pepper_reach, mode_hint,
        )

    def _ensure_yaml_params_loaded(self):
        """防止直接运行 python harvest_fsm_node.py 时缺少参数导致配置错乱。"""
        if rospy.has_param("/hand_eye/T_flange_camera") and rospy.has_param("/robot/z1_traj_mode"):
            return
        pkg_dir = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
        cfg_dir = os.path.join(pkg_dir, "config")
        rospy.logwarn(
            "[harvest_fsm_node] 检测到参数服务器缺少配置（建议用 roslaunch pepper_harvest bringup_minimal.launch 启动），"
            "正在自动从 %s 兜底加载 YAML...",
            cfg_dir,
        )
        for fname in ("hand_eye_calibration.yaml", "robot_params.yaml"):
            fpath = os.path.join(cfg_dir, fname)
            if os.path.isfile(fpath):
                with open(fpath, "r", encoding="utf-8") as fh:
                    data = yaml.safe_load(fh) or {}
                for ns, val in data.items():
                    if not rospy.has_param(f"/{ns}"):
                        rospy.set_param(f"/{ns}", val)

    def _count_cb(self, msg: Int32):
        self.latest_red_count = int(msg.data)
        self.red_count_samples.append(int(msg.data))

    def _stem_clear_cb(self, msg: Float32):
        self.latest_stem_clear = float(msg.data)
        self.stem_clear_samples.append(float(msg.data))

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
            except Exception as exc:
                rospy.logerr("[harvest_fsm_node] 本次探索发生未预期异常: %s\n%s", exc, traceback.format_exc())
            finally:
                self.pub_monitor_active.publish(Bool(data=False))
                self.busy = False

    def _camera_point_to_base(self, pt_cam: np.ndarray) -> np.ndarray:
        """严格齐次坐标转换: P_base = T_base_flange @ T_flange_camera @ P_camera"""
        T_base_flange = self.arm.get_current_flange_transform()
        pt_hom = np.array([pt_cam[0], pt_cam[1], pt_cam[2], 1.0], dtype=np.float64)
        pt_base = (T_base_flange @ self.T_flange_cam @ pt_hom)[:3]
        return pt_base

    def _get_current_cam_pos(self) -> np.ndarray:
        """计算当前相机光心在基坐标系下的真实 3D 位置。"""
        T_base_flange = self.arm.get_current_flange_transform()
        return (T_base_flange @ self.T_flange_cam)[:3, 3].copy()

    def _wait_for_stable_cam_point(self, timeout_s: float, min_samples: int = 10):
        """智能等待稳定 3D 坐标：采满 min_samples 帧立刻返回，最长等待 timeout_s 秒。"""
        self.cam_pt_samples = []
        t0 = time.time()
        while not rospy.is_shutdown() and (time.time() - t0) < timeout_s:
            if len(self.cam_pt_samples) >= min_samples:
                break
            time.sleep(0.05)
        if len(self.cam_pt_samples) > 0:
            return np.median(np.asarray(self.cam_pt_samples), axis=0), len(self.cam_pt_samples)
        return None, 0

    def _measure_view_metrics(self, duration_s: float):
        """在当前视角稳定采样 duration_s 秒，返回 (近景红像素中位数, 果梗区通透率中位数)。"""
        self.red_count_samples = []
        self.stem_clear_samples = []
        time.sleep(duration_s)
        red_med = int(np.median(self.red_count_samples)) if self.red_count_samples else self.latest_red_count
        stem_med = float(np.median(self.stem_clear_samples)) if self.stem_clear_samples else self.latest_stem_clear
        return red_med, stem_med

    def _call_scissor(self, cmd: str) -> bool:
        if self.scissor_srv is None:
            rospy.loginfo("[harvest_fsm_node] 当前为 scan_only_mode 或未接剪刀服务，跳过 '%s'", cmd)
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
        tag = "[MOCK纯软件模拟]" if self.mock_mode else "[真机]"
        rospy.loginfo("================ 开始辣椒主动视角探索 %s ================", tag)

        # 0. 确保机械臂先从折叠零位展开到安全观测姿态
        self.arm.ensure_ready_state()

        # 1. 智能采集稳定近景红像素 3D 坐标
        if self.mock_mode:
            pepper_base = np.array([0.703, 0.270, 0.459], dtype=np.float64)
            rospy.loginfo("[harvest_fsm_node][MOCK] 使用模拟辣椒坐标(未连真机): %s", np.round(pepper_base, 3))
        else:
            cam_med, sample_cnt = self._wait_for_stable_cam_point(self.target_lock_timeout_s, min_samples=10)
            if cam_med is None:
                rospy.logwarn(
                    "[harvest_fsm_node] %.1fs 内未检测到近景稳定红色像素（请检查 rqt_image_view 是否出现绿色 3D(stable)），中止本次探索。",
                    self.target_lock_timeout_s,
                )
                return
            pepper_base = self._camera_point_to_base(cam_med)
            rospy.loginfo(
                "[harvest_fsm_node] 锁定近景辣椒 3D 点: cam=%s (距相机 %.2fm) -> base=%s (样本数=%d)",
                np.round(cam_med, 3), float(cam_med[2]), np.round(pepper_base, 3), sample_cnt,
            )

        # 工作空间粗筛
        reach_xy = float(np.hypot(pepper_base[0], pepper_base[1]))
        if reach_xy > self.max_pepper_reach:
            rospy.logwarn(
                "[harvest_fsm_node] 辣椒距底座过远 (r_xy=%.3fm > %.2fm)，请把辣椒往机械臂底座方向挪近 10~15cm！",
                reach_xy, self.max_pepper_reach,
            )
            return

        # 2. 生成以辣椒一角为圆心的均匀扇形圆弧视点（相机光心居中 + 完整手眼平移反推法兰）
        ee_now = self.arm.get_current_flange_pos()
        cam_now = self._get_current_cam_pos()
        viewpoints = generate_fan_arc_viewpoints(
            pepper_center=pepper_base,
            current_ee_pos=ee_now,
            current_cam_pos=cam_now,
            num_points=self.fan_num_points,
            angle_span_deg=self.fan_angle_span,
            min_radius=self.fan_min_r,
            max_radius=self.fan_max_r,
            min_z=self.fan_min_z,
            max_z=self.fan_max_z,
            R_flange_cam=self.R_flange_cam,
            t_flange_cam=self.t_flange_cam,
        )

        # 3. 动臂前先做【链式全弧段预检】
        rospy.loginfo("---------------- 扇形全弧段离线预检 ----------------")
        q_chain = self.arm.get_current_joint_positions()
        planned_vps = []
        for idx, vp in enumerate(viewpoints):
            ok_ik, reason, q_sol = self.arm.check_pose_reachable(
                vp["position"], vp["quaternion"], q_ref=q_chain
            )
            rospy.loginfo(
                "  扇形点 %d/%d (角 %+5.1f°, flange=%s) -> %s",
                idx + 1, len(viewpoints), vp["angle_deg"], np.round(vp["position"], 3), reason,
            )
            if ok_ik:
                vp_copy = dict(vp)
                vp_copy["q_sol"] = q_sol
                planned_vps.append((idx + 1, vp_copy))
                if q_sol is not None:
                    q_chain = q_sol

        if not planned_vps:
            rospy.logerr("[harvest_fsm_node] 所有扇形点均未通过全路径预检，机械臂保持静止！请调整辣椒位置或 fan_arc 参数。")
            return

        # 4. 依次遍历所有通过预检的扇形点，到位后再统计该视角的近景红色像素中位数
        scan_records = []
        for orig_idx, vp in planned_vps:
            rospy.loginfo(
                "[harvest_fsm_node] %s 前往扇形点 %d (角 %+5.1f°, flange=%s)...",
                tag, orig_idx, vp["angle_deg"], np.round(vp["position"], 3),
            )
            moved = self.arm.move_to_pose(
                vp["position"], vp["quaternion"], linear=False, q_hint=vp.get("q_sol")
            )
            if not moved:
                rospy.logwarn("    -> 扇形点 %d 移动未到位，跳过该点。", orig_idx)
                continue

            if self.mock_mode:
                count = int(1200 - abs(vp["angle_deg"]) * 12)
                stem_clear = max(0.2, 0.90 - abs(vp["angle_deg"]) * 0.015)
                rospy.loginfo("    -> [MOCK 模拟假数据，真机未动] 红像素=%d, 果梗区通透率=%.0f%%", count, stem_clear * 100.0)
            else:
                count, stem_clear = self._measure_view_metrics(self.fan_settle_s)
                clear_str = f"{stem_clear * 100.0:.0f}%" if stem_clear >= 0 else "N/A"
                rospy.loginfo("    -> 真机到位后实测: 近景红像素=%d, 果梗区通透率=%s", count, clear_str)
            scan_records.append((count, stem_clear, vp))

        if not scan_records:
            rospy.logerr("[harvest_fsm_node] 未成功采集到任何扇形点画面。")
            return

        # 5. 选出红色像素最多的视角（同时记录果梗区通透率供阶段 2 RL 对比），返回并停留在最佳视角
        best_count, best_clear, best_vp = max(scan_records, key=lambda item: item[0])
        rospy.loginfo("---------------- 扇形扫描结果汇总 %s ----------------", tag)
        for cnt, s_clr, vp in scan_records:
            mark = "  <-- 最佳视角" if vp is best_vp else ""
            clr_str = f"{s_clr * 100.0:3.0f}%" if s_clr >= 0 else " N/A"
            rospy.loginfo(
                "  角度 %+5.1f° | 红像素=%5d | 果梗区通透率=%s | flange=%s%s",
                vp["angle_deg"], cnt, clr_str, np.round(vp["position"], 3), mark,
            )

        rospy.loginfo(
            "[harvest_fsm_node] %s 正在返回并停留在红像素最多的视角 (%+5.1f°, 红像素=%d)...",
            tag, best_vp["angle_deg"], best_count,
        )
        self.arm.move_to_pose(best_vp["position"], best_vp["quaternion"], linear=False)

        if self.scan_only_mode:
            rospy.loginfo("================ 扇形探索完成 %s，已停留在最佳视角 ================", tag)
            return

        # 6. 后续阶段：强化学习精定位 + 20cm 剪刀果梗剪切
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
    except Exception as exc:
        rospy.logfatal("[harvest_fsm_node] 启动失败: %s\n%s", exc, traceback.format_exc())
