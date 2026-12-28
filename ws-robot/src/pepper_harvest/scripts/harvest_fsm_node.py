#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
辣椒采摘主控状态机 (v6.0.0: View-to-Cut 视-物耦合主动感知 + 3D 单果锁定 + 直达 overview + 阶段 3 闭环预留)

v6.0.0 核心升级：
1. 【3D 锚点单果死锁】：在 overview 锁到目标辣椒 3D 坐标后，立即发布 /pepper/lock_target_base (link00)，
   确保 ±30° 扇形扫描全程只统计并追踪这一颗辣椒，本轮结束自动解锁；
2. 【View-to-Cut 扫掠物理工具走廊 (PTC) 联合打分】：
   在每个扇形视点同步采集单果可见像素、Stem-ROI 通透率与 19cm 剪刀 PTC 走廊三指标
   (corridor_clear_ratio, corridor_min_clearance_m, corridor_unknown_ratio)，
   通过 score_view_to_cut_candidates() 执行硬可行性门控与效用打分 U_VC(v, p)；
   支持 YAML 一键切换 enable_view_to_cut_scoring=false 做论文纯红像素消融对比；
3. 【粗到精残差优化与阶段 3 闭环预留】：
   升级 _fine_residual_optimization_hook() (支持 none/bo/cma_es/rl 后端，保留 _fine_rl_refinement_hook 兼容别名)，
   新增推进中 look-while-inserting 复检与剪后消失验证钩子；
4. 【黑匣子全面升级】：last_scan_summary.json 完整记录全部 View-to-Cut 指标、耗时与可行性原因。
"""

import json
import math
import os
import shutil
import sys
import time
import traceback

import numpy as np
import rospy
import yaml
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int32

_SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if _SCRIPT_DIR in sys.path:
    sys.path.remove(_SCRIPT_DIR)
sys.path.insert(0, _SCRIPT_DIR)

from fan_arc_planner import compute_flange_poses_for_stem, generate_fan_arc_viewpoints
from pepper_harvest.srv import TriggerCut
from view_to_cut_corridor import score_view_to_cut_candidates
from z1_controller_adapter import Z1ControllerAdapter, quaternion_to_rotation_matrix


class HarvestFSMNode:
    def __init__(self):
        rospy.init_node("harvest_fsm_node", anonymous=False)
        self._ensure_yaml_params_loaded()

        self.mock_mode = bool(rospy.get_param("~mock_mode", True))
        self.scan_only_mode = bool(rospy.get_param("/robot/scan_only_mode", True))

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
        self.base_frame = str(rospy.get_param("/robot/base_frame", "link00"))
        self.tcp_offset = np.asarray(rospy.get_param("/robot/tcp_offset_m", [0.19, 0.0, 0.0]), dtype=np.float64)
        self.stem_offset_z = float(rospy.get_param("/robot/stem_offset_z_m", 0.01))
        self.pre_cut_backoff = float(rospy.get_param("/robot/pre_cut_backoff_m", 0.06))
        self.max_cut_attempts = int(rospy.get_param("/robot/max_cut_attempts", 2))
        self.max_pepper_reach = float(rospy.get_param("/robot/max_pepper_reach_m", 1.05))
        self.target_lock_timeout_s = float(rospy.get_param("/robot/target_lock_timeout_s", 3.5))
        self.recommended_trunk_dist_m = float(rospy.get_param("/robot/recommended_trunk_dist_m", 0.85))

        self.fan_num_points = int(rospy.get_param("/fan_arc/num_points", 7))
        self.fan_angle_span = float(rospy.get_param("/fan_arc/angle_span_deg", 60.0))
        self.fan_min_r = float(rospy.get_param("/fan_arc/min_radius_m", 0.34))
        self.fan_max_r = float(rospy.get_param("/fan_arc/max_radius_m", 0.48))
        self.fan_align_z = bool(rospy.get_param("/fan_arc/align_z_to_pepper", True))
        self.fan_min_z = float(rospy.get_param("/fan_arc/min_z_m", 0.22))
        self.fan_max_z = float(rospy.get_param("/fan_arc/max_z_m", 0.52))
        self.fan_settle_s = float(rospy.get_param("/fan_arc/settle_time_s", 0.6))
        self.snapshot_dir = str(rospy.get_param("/vision/snapshot_dir", "/tmp/ws_robot_snapshots"))

        # View-to-Cut 核心打分与消融参数
        self.enable_vtc_scoring = bool(rospy.get_param("/view_to_cut/enable_view_to_cut_scoring", True))
        self.enable_3d_target_lock = bool(rospy.get_param("/view_to_cut/enable_3d_target_lock", True))
        self.vtc_weights = {
            "weight_visibility": float(rospy.get_param("/view_to_cut/weight_visibility", 0.35)),
            "weight_stem_clear": float(rospy.get_param("/view_to_cut/weight_stem_clear", 0.20)),
            "weight_corridor_clear": float(rospy.get_param("/view_to_cut/weight_corridor_clear", 0.30)),
            "weight_clearance": float(rospy.get_param("/view_to_cut/weight_clearance", 0.15)),
            "weight_unknown_penalty": float(rospy.get_param("/view_to_cut/weight_unknown_penalty", 0.25)),
            "weight_motion_cost": float(rospy.get_param("/view_to_cut/weight_motion_cost", 0.05)),
        }
        self.vtc_gates = {
            "min_corridor_clear_ratio": float(rospy.get_param("/view_to_cut/min_corridor_clear_ratio", 0.55)),
            "max_corridor_unknown_ratio": float(rospy.get_param("/view_to_cut/max_corridor_unknown_ratio", 0.45)),
            "min_corridor_clearance_m": float(rospy.get_param("/view_to_cut/min_corridor_clearance_m", 0.015)),
            "min_visibility_pixels": int(rospy.get_param("/view_to_cut/min_visibility_pixels", 80)),
        }
        self.fine_opt_backend = str(rospy.get_param("/view_to_cut/fine_opt_backend", "none")).strip().lower()
        self.enable_look_while_inserting = bool(
            rospy.get_param("/view_to_cut/enable_look_while_inserting", True)
        )
        self.enable_post_cut_verify = bool(rospy.get_param("/view_to_cut/enable_post_cut_verify", True))

        self.arm = Z1ControllerAdapter(mock_mode=self.mock_mode)

        self.latest_red_count = 0
        self.red_count_samples = []
        self.latest_stem_clear = -1.0
        self.stem_clear_samples = []
        self.latest_corridor = (0.0, 0.0, 1.0, 0.0)
        self.corridor_samples = []
        self.latest_red_cam_pt = None
        self.cam_pt_samples = []
        self.latest_top_cam_pt = None
        self.top_pt_samples = []
        self.safety_retreat_flag = False
        self.busy = False

        self.pub_monitor_active = rospy.Publisher("/harvest/monitor_active", Bool, queue_size=5)
        self.pub_lock_target = rospy.Publisher("/pepper/lock_target_base", PointStamped, queue_size=5, latch=True)
        rospy.Subscriber("/pepper/red_pixel_count", Int32, self._count_cb, queue_size=10)
        rospy.Subscriber("/pepper/stem_roi_clear_ratio", Float32, self._stem_clear_cb, queue_size=10)
        rospy.Subscriber("/pepper/corridor_metrics", Float32MultiArray, self._corridor_cb, queue_size=10)
        rospy.Subscriber("/pepper/red_target_camera", PointStamped, self._pt_cb, queue_size=10)
        rospy.Subscriber("/pepper/red_top_camera", PointStamped, self._top_pt_cb, queue_size=10)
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

        mode_hint = "（纯软件模拟：机械臂不会真动）" if self.mock_mode else "（真机模式）"
        rospy.loginfo(
            "[harvest_fsm_node] v6.0.0 View-to-Cut 主控状态机就绪 (scan_only=%s, mock=%s, vtc=%s, 3d_lock=%s, "
            "fan=%d点/±%.0f°)%s，发布 /harvest/start=True 启动。",
            self.scan_only_mode, self.mock_mode, self.enable_vtc_scoring, self.enable_3d_target_lock,
            self.fan_num_points, self.fan_angle_span * 0.5, mode_hint,
        )

    def _ensure_yaml_params_loaded(self):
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

    def _corridor_cb(self, msg: Float32MultiArray):
        if len(msg.data) >= 4:
            vals = (float(msg.data[0]), float(msg.data[1]), float(msg.data[2]), float(msg.data[3]))
            self.latest_corridor = vals
            self.corridor_samples.append(vals)

    def _pt_cb(self, msg: PointStamped):
        pt = np.array([msg.point.x, msg.point.y, msg.point.z], dtype=np.float64)
        self.latest_red_cam_pt = pt
        self.cam_pt_samples.append(pt)

    def _top_pt_cb(self, msg: PointStamped):
        pt = np.array([msg.point.x, msg.point.y, msg.point.z], dtype=np.float64)
        self.latest_top_cam_pt = pt
        self.top_pt_samples.append(pt)

    def _retreat_cb(self, msg: Bool):
        if msg.data:
            self.safety_retreat_flag = True

    def _publish_lock_target(self, target_base: np.ndarray = None):
        msg = PointStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.base_frame
        if target_base is None:
            msg.point.x, msg.point.y, msg.point.z = 0.0, 0.0, -99.0
        else:
            msg.point.x, msg.point.y, msg.point.z = (
                float(target_base[0]), float(target_base[1]), float(target_base[2])
            )
        self.pub_lock_target.publish(msg)

    def _start_cb(self, msg: Bool):
        if msg.data and not self.busy:
            self.busy = True
            try:
                self.run_harvest_cycle()
            except Exception as exc:
                rospy.logerr("[harvest_fsm_node] 本次探索发生未预期异常: %s\n%s", exc, traceback.format_exc())
            finally:
                self.pub_monitor_active.publish(Bool(data=False))
                self._publish_lock_target(None)
                self.busy = False

    def _camera_point_to_base(self, pt_cam: np.ndarray) -> np.ndarray:
        T_base_flange = self.arm.get_current_flange_transform()
        pt_hom = np.array([pt_cam[0], pt_cam[1], pt_cam[2], 1.0], dtype=np.float64)
        return (T_base_flange @ self.T_flange_cam @ pt_hom)[:3]

    def _get_current_cam_pos(self) -> np.ndarray:
        T_base_flange = self.arm.get_current_flange_transform()
        return (T_base_flange @ self.T_flange_cam)[:3, 3].copy()

    def _wait_for_stable_cam_points(self, timeout_s: float, min_samples: int = 10):
        self.cam_pt_samples = []
        self.top_pt_samples = []
        t0 = time.time()
        while not rospy.is_shutdown() and (time.time() - t0) < timeout_s:
            if len(self.cam_pt_samples) >= min_samples:
                break
            time.sleep(0.05)
        cam_med = np.median(np.asarray(self.cam_pt_samples), axis=0) if self.cam_pt_samples else None
        top_med = np.median(np.asarray(self.top_pt_samples), axis=0) if self.top_pt_samples else None
        return cam_med, top_med, len(self.cam_pt_samples)

    def _measure_view_metrics(self, duration_s: float):
        """在当前视角稳定采样 duration_s 秒，返回单果像素、果梗通透率与 PTC 走廊指标中位数。"""
        self.red_count_samples = []
        self.stem_clear_samples = []
        self.corridor_samples = []
        time.sleep(duration_s)
        red_med = int(np.median(self.red_count_samples)) if self.red_count_samples else self.latest_red_count
        stem_med = float(np.median(self.stem_clear_samples)) if self.stem_clear_samples else self.latest_stem_clear
        if self.corridor_samples:
            arr = np.asarray(self.corridor_samples, dtype=np.float64)
            corr_med = tuple(float(x) for x in np.median(arr, axis=0))
        else:
            corr_med = self.latest_corridor
        return red_med, stem_med, corr_med

    def _save_scan_blackbox(self, summary: dict, min_snapshot_ts: float = 0.0, wait_timeout_s: float = 2.5):
        try:
            os.makedirs(self.snapshot_dir, exist_ok=True)
            latest_jpg = os.path.join(self.snapshot_dir, "latest_debug.jpg")
            best_jpg = os.path.join(self.snapshot_dir, "best_view_debug.jpg")

            snapshot_fresh = False
            if min_snapshot_ts > 0.0 and not self.mock_mode:
                t_wait = time.time()
                while not rospy.is_shutdown() and (time.time() - t_wait) < wait_timeout_s:
                    if os.path.isfile(latest_jpg) and os.path.getmtime(latest_jpg) >= min_snapshot_ts:
                        snapshot_fresh = True
                        break
                    time.sleep(0.1)
                if not snapshot_fresh:
                    rospy.logwarn(
                        "[harvest_fsm_node] 等待最佳视角新快照超时 (%.1fs)，best_view_debug.jpg 将回退拷贝当前最新帧。",
                        wait_timeout_s,
                    )
            elif os.path.isfile(latest_jpg):
                snapshot_fresh = True

            summary["best_view_snapshot_fresh"] = bool(snapshot_fresh)
            json_path = os.path.join(self.snapshot_dir, "last_scan_summary.json")
            with open(json_path, "w", encoding="utf-8") as fh:
                json.dump(summary, fh, ensure_ascii=False, indent=2)
            if os.path.isfile(latest_jpg):
                shutil.copy2(latest_jpg, best_jpg)
        except Exception as exc:
            rospy.logwarn("[harvest_fsm_node] 保存黑匣子快照/报告失败: %s", exc)

    def _call_scissor(self, cmd: str) -> bool:
        if self.scissor_srv is None:
            if self.scan_only_mode:
                rospy.loginfo("[harvest_fsm_node] 当前为 scan_only_mode，跳过剪刀指令 '%s'", cmd)
                return True
            rospy.logerr("[harvest_fsm_node] 剪刀服务离线，拒绝假装执行 '%s'！", cmd)
            return False
        try:
            resp = self.scissor_srv(command=cmd)
            rospy.loginfo("[harvest_fsm_node] 剪刀指令 '%s' -> %s (%s)", cmd, resp.success, resp.message)
            return resp.success
        except rospy.ServiceException as exc:
            rospy.logerr("[harvest_fsm_node] 调用剪刀服务失败: %s", exc)
            return False

    def _fine_residual_optimization_hook(self, best_coarse_vp: dict, scan_records: list) -> dict:
        """粗到精局部残差优化接口（支持后续无缝接入 BO / CMA-ES / Residual RL）。"""
        rospy.loginfo(
            "[harvest_fsm_node] [FINE_OPT_HOOK] backend='%s' (候选=%d)，当前透传最佳粗定位 View-to-Cut 方案。",
            self.fine_opt_backend, len(scan_records),
        )
        return best_coarse_vp

    def _fine_rl_refinement_hook(self, best_coarse_vp: dict) -> dict:
        """向后兼容别名。"""
        return self._fine_residual_optimization_hook(best_coarse_vp, [])

    def _look_while_inserting_check(self) -> bool:
        """阶段 3 入刀推进前/中途的轻量视觉复检钩子（检测到走廊被新遮挡物严重阻断时返回 False）。"""
        if not self.enable_look_while_inserting or self.mock_mode:
            return True
        corr_clr, _, corr_unk, _ = self.latest_corridor
        if corr_clr < 0.25 and corr_unk < 0.85:
            rospy.logwarn(
                "[harvest_fsm_node] [LOOK_WHILE_INSERTING] 预剪切点实时走廊通透率骤降至 %.0f%%，触发安全拦截！",
                corr_clr * 100.0,
            )
            return False
        return True

    def _post_cut_verify_hook(self, pre_cut_pixels: int) -> bool:
        """阶段 3 剪后复检钩子：退回预剪切位后检查目标红像素是否显著下降/消失。"""
        if not self.enable_post_cut_verify or self.mock_mode:
            return True
        post_px, _, _ = self._measure_view_metrics(0.5)
        dropped = (pre_cut_pixels > 0) and (post_px < 0.35 * pre_cut_pixels)
        rospy.loginfo(
            "[harvest_fsm_node] [POST_CUT_VERIFY] 剪前单果像素=%d -> 剪后单果像素=%d (判定=%s)",
            pre_cut_pixels, post_px, "疑似已脱离成功" if dropped else "画面仍残留目标",
        )
        return dropped

    def run_harvest_cycle(self):
        tag = "[MOCK纯软件模拟]" if self.mock_mode else "[真机]"
        rospy.loginfo("================ 开始 View-to-Cut 主动视角探索 v6.0.0 %s ================", tag)

        # 确保起步前先清除旧锁
        self._publish_lock_target(None)

        # 0. 直达安全展开到 overview + 2.5s 相机止抖静置
        self.arm.ensure_ready_state()

        # 1. 智能采集稳定近景单果 3D 坐标（质心 + 最顶端）
        pepper_top_base = None
        if self.mock_mode:
            pepper_base = np.array([0.650, 0.024, 0.315], dtype=np.float64)
            pepper_top_base = np.array([0.650, 0.024, 0.365], dtype=np.float64)
            rospy.loginfo(
                "[harvest_fsm_node][MOCK] 使用模拟辣椒坐标(未连真机): 质心=%s, 顶端=%s",
                np.round(pepper_base, 3), np.round(pepper_top_base, 3),
            )
        else:
            cam_med, top_med, sample_cnt = self._wait_for_stable_cam_points(
                self.target_lock_timeout_s, min_samples=10
            )
            if cam_med is None:
                rospy.logwarn(
                    "[harvest_fsm_node] %.1fs 内未检测到近景稳定红色像素（请检查 rqt_image_view 是否出现绿色 3D(stable)），中止本次探索。",
                    self.target_lock_timeout_s,
                )
                return
            pepper_base = self._camera_point_to_base(cam_med)
            if top_med is not None:
                pepper_top_base = self._camera_point_to_base(top_med)
            rospy.loginfo(
                "[harvest_fsm_node] 锁定目标单果 3D 点: cam=%s (距相机 %.2fm) -> base=%s (离地 %.1fcm, 样本数=%d)",
                np.round(cam_med, 3), float(cam_med[2]), np.round(pepper_base, 3),
                33.5 + pepper_base[2] * 100.0, sample_cnt,
            )
            if pepper_top_base is not None:
                rospy.loginfo(
                    "[harvest_fsm_node] 同步锁定红辣椒最顶端 base=%s -> 果梗中段目标 Z=%.3fm (顶端+%.1fcm)",
                    np.round(pepper_top_base, 3), pepper_top_base[2] + self.stem_offset_z, self.stem_offset_z * 100.0,
                )

        # 发布 3D 锚点单果锁定，防止扫描时跳到旁果
        if self.enable_3d_target_lock:
            self._publish_lock_target(pepper_base)

        reach_xy = float(np.hypot(pepper_base[0], pepper_base[1]))
        if reach_xy > self.max_pepper_reach:
            rospy.logwarn(
                "[harvest_fsm_node] 辣椒距底座过远 (r_xy=%.3fm > %.2fm)，请把树干正对 RGB 光心摆在 +X=%.0fcm 处！",
                reach_xy, self.max_pepper_reach, self.recommended_trunk_dist_m * 100.0,
            )
            return

        # 2. 生成以目标单果为圆心的 ±30° 扇形圆弧视点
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
            align_z_to_pepper=self.fan_align_z,
        )

        # 3. 链式全弧段离线 IK 预检
        rospy.loginfo(
            "---------------- 扇形 %d 点 (±%.0f°) 离线预检 (align_z=%s) ----------------",
            len(viewpoints), self.fan_angle_span * 0.5, self.fan_align_z,
        )
        q_chain = self.arm.get_current_joint_positions()
        planned_vps = []
        blackbox_vps = []
        for idx, vp in enumerate(viewpoints):
            ok_ik, reason, q_sol = self.arm.check_pose_reachable(
                vp["position"], vp["quaternion"], q_ref=q_chain
            )
            R_bf = quaternion_to_rotation_matrix(vp["quaternion"])
            tip_pos = np.asarray(vp["position"], dtype=np.float64) + R_bf @ self.tcp_offset
            tip_clear = float(np.linalg.norm(tip_pos - pepper_base))
            mot_cost = (
                float(np.linalg.norm(q_sol - q_chain))
                if (ok_ik and q_sol is not None)
                else abs(math.radians(float(vp["angle_deg"])))
            )
            rospy.loginfo(
                "  扇形点 %d/%d (角 %+5.1f°, flange=%s, 剪刀尖距辣椒=%.2fm) -> %s",
                idx + 1, len(viewpoints), vp["angle_deg"], np.round(vp["position"], 3), tip_clear, reason,
            )
            vp_entry = {
                "index": idx + 1,
                "angle_deg": float(vp["angle_deg"]),
                "flange_m": [round(float(x), 4) for x in vp["position"]],
                "cam_m": [round(float(x), 4) for x in vp["cam_position"]],
                "tip_clearance_m": round(tip_clear, 4),
                "motion_cost_rad": round(mot_cost, 4),
                "ik_ok": bool(ok_ik),
                "ik_reason": reason,
                "red_pixels": None,
                "stem_roi_clear": None,
                "corridor_clear_ratio": None,
                "corridor_min_clearance_m": None,
                "corridor_unknown_ratio": None,
                "corridor_latency_ms": None,
                "utility_vc": None,
                "feasible": None,
                "infeasible_reasons": None,
            }
            blackbox_vps.append(vp_entry)
            if ok_ik:
                vp_copy = dict(vp)
                vp_copy["q_sol"] = q_sol
                vp_copy["motion_cost_rad"] = mot_cost
                vp_copy["_bb"] = vp_entry
                planned_vps.append((idx + 1, vp_copy))
                if q_sol is not None:
                    q_chain = q_sol

        if not planned_vps:
            rospy.logerr("[harvest_fsm_node] 所有扇形点均未通过全路径预检，机械臂保持静止！")
            return

        # 4. 遍历全部通过预检的扇形点，同步采集单果像素、Stem-ROI 与 19cm 扫掠物理走廊 (PTC)
        eval_records = []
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
                ang = abs(float(vp["angle_deg"]))
                count = int(max(120, 1500 - ang * 18))
                stem_clear = max(0.25, 0.92 - ang * 0.012)
                corr_clr = max(0.35, 0.90 - abs(vp["angle_deg"] - 10.0) * 0.015)
                corr_dmin = max(0.01, 0.06 - abs(vp["angle_deg"] - 10.0) * 0.0012)
                corr_unk = min(0.35, 0.05 + ang * 0.004)
                corr_ms = 0.8
                rospy.loginfo(
                    "    -> [MOCK] 单果像素=%d, StemROI=%.0f%%, PTC(clr=%.0f%%, dmin=%.1fcm, unk=%.0f%%)",
                    count, stem_clear * 100.0, corr_clr * 100.0, corr_dmin * 100.0, corr_unk * 100.0,
                )
            else:
                count, stem_clear, (corr_clr, corr_dmin, corr_unk, corr_ms) = self._measure_view_metrics(
                    self.fan_settle_s
                )
                clear_str = f"{stem_clear * 100.0:.0f}%" if stem_clear >= 0 else "N/A"
                rospy.loginfo(
                    "    -> 真机实测: 单果像素=%d, StemROI=%s, PTC(clr=%.0f%%, dmin=%.1fcm, unk=%.0f%%, %.1fms)",
                    count, clear_str, corr_clr * 100.0, corr_dmin * 100.0, corr_unk * 100.0, corr_ms,
                )

            vp["_bb"]["red_pixels"] = int(count)
            vp["_bb"]["stem_roi_clear"] = round(float(stem_clear), 3) if stem_clear >= 0 else None
            vp["_bb"]["corridor_clear_ratio"] = round(float(corr_clr), 4)
            vp["_bb"]["corridor_min_clearance_m"] = round(float(corr_dmin), 4)
            vp["_bb"]["corridor_unknown_ratio"] = round(float(corr_unk), 4)
            vp["_bb"]["corridor_latency_ms"] = round(float(corr_ms), 3)

            eval_records.append(
                {
                    "vp": vp,
                    "angle_deg": float(vp["angle_deg"]),
                    "red_pixels": int(count),
                    "stem_roi_clear": float(stem_clear),
                    "corridor_clear_ratio": float(corr_clr),
                    "corridor_min_clearance_m": float(corr_dmin),
                    "corridor_unknown_ratio": float(corr_unk),
                    "motion_cost_rad": float(vp.get("motion_cost_rad", 0.0)),
                    "ik_ok": True,
                }
            )

        if not eval_records:
            rospy.logerr("[harvest_fsm_node] 未成功采集到任何扇形点画面。")
            return

        # 5. View-to-Cut 硬可行性门控 + 效用打分 U_VC(v, p)
        best_idx, scored_records = score_view_to_cut_candidates(
            eval_records,
            weights=self.vtc_weights,
            gates=self.vtc_gates,
            enable_vtc=self.enable_vtc_scoring,
        )
        for rec in scored_records:
            bb = rec["vp"]["_bb"]
            bb["utility_vc"] = rec["utility_vc"]
            bb["feasible"] = rec["feasible"]
            bb["infeasible_reasons"] = rec["infeasible_reasons"]

        best_rec = scored_records[best_idx]
        best_vp = best_rec["vp"]
        best_count = int(best_rec["red_pixels"])

        rospy.loginfo(
            "---------------- View-to-Cut 扫描结果汇总 %s (vtc_scoring=%s) ----------------",
            tag, self.enable_vtc_scoring,
        )
        for i, rec in enumerate(scored_records):
            mark = "  <-- 最佳(v,p)" if i == best_idx else ""
            clr_str = f"{rec['stem_roi_clear'] * 100.0:3.0f}%" if rec["stem_roi_clear"] >= 0 else " N/A"
            feas_str = "PASS" if rec["feasible"] else f"WARN({','.join(rec['infeasible_reasons'])})"
            rospy.loginfo(
                "  角 %+5.1f° | 单果px=%5d | Stem=%s | PTC_clr=%3.0f%% | unk=%2.0f%% | dmin=%4.1fcm | U_VC=%+.3f | %s%s",
                rec["angle_deg"], rec["red_pixels"], clr_str,
                rec["corridor_clear_ratio"] * 100.0, rec["corridor_unknown_ratio"] * 100.0,
                rec["corridor_min_clearance_m"] * 100.0, rec["utility_vc"], feas_str, mark,
            )

        rospy.loginfo(
            "[harvest_fsm_node] %s 正在返回并停留在最佳视角 (%+5.1f°, U_VC=%.3f, 单果像素=%d, feasible=%s)...",
            tag, best_vp["angle_deg"], best_rec["utility_vc"], best_count, best_rec["feasible"],
        )
        returned_best = self.arm.move_to_pose(
            best_vp["position"], best_vp["quaternion"], linear=False, q_hint=best_vp.get("q_sol")
        )
        if not returned_best:
            rospy.logerr("[harvest_fsm_node] 返回最佳视角 (%+5.1f°) 失败，请检查机械臂状态！", best_vp["angle_deg"])

        min_snap_ts = 0.0
        if returned_best and not self.mock_mode:
            settle_best_s = max(self.fan_settle_s, 0.8)
            time.sleep(settle_best_s)
            min_snap_ts = time.time() - 0.1

        self._save_scan_blackbox(
            {
                "version": "v6.0.0",
                "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
                "mock_mode": self.mock_mode,
                "scan_only_mode": self.scan_only_mode,
                "enable_view_to_cut_scoring": self.enable_vtc_scoring,
                "enable_3d_target_lock": self.enable_3d_target_lock,
                "best_view_reached": bool(returned_best),
                "start_flange_m": [round(float(x), 4) for x in ee_now],
                "start_cam_m": [round(float(x), 4) for x in cam_now],
                "pepper_base_m": [round(float(x), 4) for x in pepper_base],
                "pepper_top_base_m": (
                    [round(float(x), 4) for x in pepper_top_base] if pepper_top_base is not None else None
                ),
                "best_angle_deg": float(best_vp["angle_deg"]),
                "best_red_pixels": int(best_count),
                "best_utility_vc": float(best_rec["utility_vc"]),
                "best_feasible": bool(best_rec["feasible"]),
                "viewpoints": blackbox_vps,
            },
            min_snapshot_ts=min_snap_ts,
        )

        if self.scan_only_mode:
            if returned_best:
                rospy.loginfo("================ View-to-Cut 探索完成 v6.0.0 %s，已停留在最佳视角 ================", tag)
            else:
                rospy.logwarn("================ View-to-Cut 探索结束 v6.0.0 %s，但返回最佳视角未到位 ================", tag)
            return

        if not returned_best:
            rospy.logerr("[harvest_fsm_node] 未成功到达最佳视角，中止后续阶段 3 剪切动作以保证安全。")
            return

        if not best_rec["feasible"]:
            rospy.logwarn(
                "[harvest_fsm_node] 警告：最佳视角未通过全部走廊硬门控 (%s)，阶段 3 仍将启用残差力矩与入刀复检保护。",
                ", ".join(best_rec["infeasible_reasons"]),
            )

        # 6. 粗到精残差优化 + 去遮挡最佳视角重测果顶 + 19cm 剪刀果梗中段剪切
        refined_vp = self._fine_residual_optimization_hook(best_vp, scored_records)
        if refined_vp is not best_vp:
            moved_refined = self.arm.move_to_pose(refined_vp["position"], refined_vp["quaternion"], linear=False)
            if not moved_refined:
                rospy.logerr("[harvest_fsm_node] 前往精定位视角失败，中止剪切以保证安全。")
                return
            if not self.mock_mode:
                time.sleep(max(self.fan_settle_s, 0.8))

        if not self.mock_mode:
            cam_best, top_best, best_cnt = self._wait_for_stable_cam_points(
                min(self.target_lock_timeout_s, 2.5), min_samples=6
            )
            if top_best is not None:
                pepper_top_base = self._camera_point_to_base(top_best)
                rospy.loginfo(
                    "[harvest_fsm_node] 已在去遮挡最佳视角刷新红辣椒最顶端 base=%s (样本数=%d)",
                    np.round(pepper_top_base, 3), best_cnt,
                )
            else:
                rospy.logwarn("[harvest_fsm_node] 最佳视角重测果顶超时，回退沿用 overview 阶段锁定的果顶坐标。")
            if cam_best is not None:
                pepper_base = self._camera_point_to_base(cam_best)

        if pepper_top_base is not None:
            stem_pos = pepper_top_base + np.array([0.0, 0.0, self.stem_offset_z], dtype=np.float64)
        else:
            rospy.logwarn("[harvest_fsm_node] 未获取到 /pepper/red_top_camera，兜底使用质心 +0.04m 估算果梗。")
            stem_pos = pepper_base + np.array([0.0, 0.0, 0.04], dtype=np.float64)

        pre_cut_pose, cut_pose = compute_flange_poses_for_stem(
            stem_pos=stem_pos,
            approach_from_pos=refined_vp["position"],
            tcp_offset=self.tcp_offset,
            pre_cut_backoff=self.pre_cut_backoff,
        )

        for attempt in range(1, self.max_cut_attempts + 1):
            rospy.loginfo("[harvest_fsm_node] 第 %d/%d 次剪切尝试...", attempt, self.max_cut_attempts)
            if not self._call_scissor("open"):
                rospy.logerr("[harvest_fsm_node] 剪刀张开确认失败，中止剪切以防闭刀撞株！")
                return
            if not self.arm.move_to_pose(pre_cut_pose["position"], pre_cut_pose["quaternion"], linear=False):
                rospy.logwarn("[harvest_fsm_node] 预剪切点不可达，中止。")
                return

            if not self._look_while_inserting_check():
                rospy.logwarn("[harvest_fsm_node] 预剪切点实时走廊被阻断，安全回撤。")
                self.arm.move_home()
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

            cut_ok = self._call_scissor("cut")
            self.arm.move_to_pose(pre_cut_pose["position"], pre_cut_pose["quaternion"], linear=True)
            self._post_cut_verify_hook(best_count)
            self.arm.move_home()
            if cut_ok:
                rospy.loginfo("[harvest_fsm_node] 第 %d 次剪切执行成功，结束本轮采摘。", attempt)
                break
            rospy.logwarn("[harvest_fsm_node] 第 %d/%d 次剪切未返回成功，准备重试...", attempt, self.max_cut_attempts)


if __name__ == "__main__":
    try:
        HarvestFSMNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    except Exception as exc:
        rospy.logfatal("[harvest_fsm_node] 启动失败: %s\n%s", exc, traceback.format_exc())
