#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
宇树 Z1 机械臂统一控制适配层 (v6.0.0: 舍弃前探 forward 直达 overview + 发布实时法兰位姿 + 起点限位裕度修复)

v6.0.0 核心升级：
1. 【舍弃会前探撞叶的 labelRun("forward")】：
   默认 use_forward_unfold=false，机械臂从折叠/PASSIVE 态直接以温和 JOINTCTRL 五次多项式 S 曲线
   平滑抬升到 overview 位姿 ([+20.0, 0.0, +26.0] cm，对应 D435i RGB 光心 [+23.25, +2.40, +33.40] cm，
   离地 66.9 cm)，全程 19 cm 剪刀尖最大前伸 <= 39.0 cm（85 cm 树干 + 40 cm 树冠最外叶 45 cm，净空 +6.0 cm）。
   仍保留 use_forward_unfold=true 作为一键回退开关。
2. 【修复折叠零位起点触发 J3 限位裕度误拒 Bug】：
   check_pose_reachable() 对终点 q_sol 严格执行 [q_min+margin, q_max-margin]，
   对中间路径点允许从靠近限位的 q_start（如 PASSIVE 零位 q2≈0, q3≈0）向安全区平滑离开，
   同时绝不允许向硬件限位外或未远离限位的方向越界。
3. 【实时发布 /harvest/flange_pose (PoseStamped, link00)】：
   基于 z1_sdk 官方 forwardKinematics(q, 6) 以 50 Hz 发布精确末端法兰位姿，
   为 red_detector_node 的 3D 锚点重投影单果锁定提供零误差实时位姿源。
"""

import math
import sys
import threading
import time
from typing import Callable, Optional, Tuple

import numpy as np
import rospy
from geometry_msgs.msg import Pose, PoseStamped
from sensor_msgs.msg import JointState


def quaternion_to_rotation_matrix(q: np.ndarray) -> np.ndarray:
    """[qx, qy, qz, qw] -> 3x3 旋转矩阵"""
    x, y, z, w = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def rotation_matrix_to_quaternion(R: np.ndarray) -> np.ndarray:
    """3x3 旋转矩阵 -> [qx, qy, qz, qw] 单位四元数"""
    trace = float(np.trace(R))
    if trace > 0.0:
        s = 0.5 / math.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w], dtype=np.float64)
    n = float(np.linalg.norm(q))
    return q / max(n, 1e-9)


def rotation_matrix_to_rpy(R: np.ndarray) -> Tuple[float, float, float]:
    """3x3 旋转矩阵 -> (roll, pitch, yaw) ZYX 欧拉角（仅在无 SDK homoToPosture 时兜底）"""
    roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
    pitch = math.atan2(float(-R[2, 0]), math.hypot(float(R[2, 1]), float(R[2, 2])))
    yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    return roll, pitch, yaw


class Z1ControllerAdapter:
    """宇树 Z1 统一运动控制、全路径 IK/奇异预检与五次多项式关节轨迹执行器 (v6.0.0)"""

    JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
    BASE_FLOOR_HEIGHT_CM = 33.5

    def __init__(self, mock_mode: bool = True):
        self.mock_mode = mock_mode
        self.backend = "mock" if mock_mode else rospy.get_param("/robot/control_backend", "z1_sdk")
        self.z1_traj_mode = str(rospy.get_param("/robot/z1_traj_mode", "jointctrl")).strip().lower()
        self.home_pose = np.asarray(
            rospy.get_param("/robot/home_pose", [0.20, 0.0, 0.260, 0.0, 0.0, 0.0]), dtype=np.float64
        )
        self.movej_speed = float(rospy.get_param("/robot/movej_speed", 0.45))
        self.movel_speed = float(rospy.get_param("/robot/movel_approach_speed", 0.08))
        self.move_timeout_s = float(rospy.get_param("/robot/move_timeout_s", 12.0))
        self.min_traj_duration_s = float(rospy.get_param("/robot/min_traj_duration_s", 1.0))
        self.max_joint_jump = float(rospy.get_param("/robot/max_joint_jump_rad", 1.8))
        self.joint_limit_margin = float(rospy.get_param("/robot/joint_limit_margin_rad", 0.05))
        self.path_check_samples = int(rospy.get_param("/robot/path_check_samples", 20))

        # v6.0.0 展开与全景观测止抖参数
        self.unfold_before_scan = bool(rospy.get_param("/robot/unfold_before_scan", True))
        self.use_forward_unfold = bool(rospy.get_param("/robot/use_forward_unfold", False))
        self.unfold_label = str(rospy.get_param("/robot/unfold_label", "forward"))
        self.unfold_max_speed = float(rospy.get_param("/robot/unfold_max_speed", 0.35))
        self.use_overview_pose = bool(rospy.get_param("/robot/use_overview_pose", True))
        self.overview_pose_flange = np.asarray(
            rospy.get_param("/robot/overview_pose_flange_m", [0.20, 0.0, 0.260]), dtype=np.float64
        )
        self.unfold_settle_s = float(rospy.get_param("/robot/unfold_settle_s", 2.5))
        self.recommended_trunk_dist_m = float(rospy.get_param("/robot/recommended_trunk_dist_m", 0.85))
        self.canopy_radius_m = float(rospy.get_param("/robot/canopy_radius_m", 0.40))
        self.tcp_offset = np.asarray(
            rospy.get_param("/robot/tcp_offset_m", [0.19, 0.0, 0.0]), dtype=np.float64
        )
        self.base_frame = str(rospy.get_param("/robot/base_frame", "link00"))
        self.flange_frame = str(rospy.get_param("/robot/flange_frame", "link06"))
        self.flange_pose_topic = str(rospy.get_param("/robot/flange_pose_topic", "/harvest/flange_pose"))

        self.current_T = np.eye(4, dtype=np.float64)
        self.current_T[:3, 3] = self.home_pose[:3]
        self.current_q_mock = np.zeros(6, dtype=np.float64)

        self.move_group = None
        self.z1_arm = None
        self.z1_mod = None
        self._stop_state_thread = False
        self._state_thread = None

        self.flange_pose_pub = rospy.Publisher(self.flange_pose_topic, PoseStamped, queue_size=10)

        if self.backend == "z1_sdk":
            self._init_z1_sdk()
        elif self.backend == "moveit":
            self._init_moveit()
        else:
            rospy.loginfo("[Z1ControllerAdapter] v6.0.0 运行在 MOCK 干跑模式。")
            self._publish_flange_pose(self.current_T)

    def _publish_flange_pose(self, T_bf: np.ndarray):
        try:
            q = rotation_matrix_to_quaternion(T_bf[:3, :3])
            msg = PoseStamped()
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = self.base_frame
            msg.pose.position.x = float(T_bf[0, 3])
            msg.pose.position.y = float(T_bf[1, 3])
            msg.pose.position.z = float(T_bf[2, 3])
            msg.pose.orientation.x = float(q[0])
            msg.pose.orientation.y = float(q[1])
            msg.pose.orientation.z = float(q[2])
            msg.pose.orientation.w = float(q[3])
            self.flange_pose_pub.publish(msg)
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Backend 1 (默认): Unitree z1_sdk (unitree_arm_interface)
    # ------------------------------------------------------------------
    def _init_z1_sdk(self):
        sdk_lib_path = rospy.get_param("/robot/z1_sdk_lib_path", "/home/mina/mina/z1_sdk/lib")
        if sdk_lib_path and sdk_lib_path not in sys.path:
            sys.path.insert(0, sdk_lib_path)

        try:
            import unitree_arm_interface
        except ImportError as exc:
            raise RuntimeError(
                f"无法导入 unitree_arm_interface (当前 z1_sdk_lib_path='{sdk_lib_path}')。\n"
                "提示：请确认已退出不兼容的 Conda 环境 (conda deactivate) 或检查 .so 路径。"
            ) from exc

        self.z1_mod = unitree_arm_interface
        self.z1_arm = unitree_arm_interface.ArmInterface(hasGripper=False)
        self.z1_arm.loopOn()

        t0 = time.time()
        connected = False
        while time.time() - t0 < 3.0:
            try:
                st = self.z1_arm.getCurrentState()
                if st != self.z1_mod.ArmFSMState.INVALID:
                    connected = True
                    break
            except Exception:
                pass
            time.sleep(0.1)

        if not connected:
            rospy.logwarn(
                "[Z1ControllerAdapter] 3.0s 内未收到 ./z1_ctrl 有效状态(当前 INVALID)！\n"
                "  请检查：① 终端 1 是否已启动 ./z1_ctrl；② 是否有旧的 harvest_fsm_node 进程未关掉抢占了 UDP 端口。"
            )

        joint_topic = rospy.get_param("/robot/joint_states_topic", "/joint_states")
        self.joint_pub = rospy.Publisher(joint_topic, JointState, queue_size=10)
        self._state_thread = threading.Thread(target=self._z1_state_publish_loop, daemon=True)
        self._state_thread.start()
        rospy.loginfo(
            "[Z1ControllerAdapter] v6.0.0 z1_sdk 后端已就绪 (traj_mode=%s, dt=%.4fs, state=%s)，"
            "正在发布 %s (100Hz) 与 %s (50Hz)",
            self.z1_traj_mode,
            float(self.z1_arm._ctrlComp.dt),
            self.z1_arm.getCurrentState(),
            joint_topic,
            self.flange_pose_topic,
        )

    def _z1_state_publish_loop(self):
        rate = rospy.Rate(100)
        tick = 0
        while not rospy.is_shutdown() and not self._stop_state_thread:
            try:
                q = list(self.z1_arm.lowstate.getQ())
                qd = list(self.z1_arm.lowstate.getQd())
                if hasattr(self.z1_arm.lowstate, "getQTau"):
                    tau = list(self.z1_arm.lowstate.getQTau())
                else:
                    tau = list(self.z1_arm.lowstate.getTau())
                msg = JointState()
                msg.header.stamp = rospy.Time.now()
                msg.name = self.JOINT_NAMES[: len(q)]
                msg.position = q
                msg.velocity = qd
                msg.effort = tau
                self.joint_pub.publish(msg)

                tick += 1
                if tick % 2 == 0 and len(q) == 6:
                    T_bf = np.asarray(
                        self.z1_arm._ctrlComp.armModel.forwardKinematics(np.asarray(q, dtype=np.float64), 6),
                        dtype=np.float64,
                    )
                    self._publish_flange_pose(T_bf)
            except Exception as exc:
                rospy.logwarn_throttle(5.0, "[Z1ControllerAdapter] 读取 z1_sdk lowstate 失败: %s", exc)
            rate.sleep()

    def _log_unfold_coordinate_briefing(self):
        """动臂前在终端清晰播报 link00 坐标系定义、直达 overview 目标位姿与 85 cm 树干摆放基准。"""
        ov = self.overview_pose_flange
        ov_cm = ov * 100.0
        tip_cm = (ov + self.tcp_offset) * 100.0
        ov_floor_cm = self.BASE_FLOOR_HEIGHT_CM + ov_cm[2]
        trunk_cm = self.recommended_trunk_dist_m * 100.0
        leaf_cm = (self.recommended_trunk_dist_m - self.canopy_radius_m) * 100.0
        unfold_mode_str = (
            f"两步展开: labelRun('{self.unfold_label}') -> overview"
            if self.use_forward_unfold
            else "直达观测位 (已舍弃前探 forward，JOINTCTRL 温和五次多项式平滑抬升)"
        )
        rospy.loginfo(
            "[Z1ControllerAdapter] ===== 展开前位姿与坐标系播报 (link00, v6.0.0) =====\n"
            "  坐标系定义: 原点=Z1底座中心(顶板离地 %.1f cm) | +X=机械臂正前方 | +Y=左侧 | +Z=竖直向上\n"
            "  推荐树干摆放: 树干正对 D435i RGB 光学中心(前视最右镜头, Y≈+2.4cm), 距底座 +X=%.0f cm (最外层枝叶约 %.0f cm)\n"
            "  展开模式: %s\n"
            "  全景观测位 (%s): 法兰 [%+.1f, %+.1f, %+.1f] cm (离地 %.1f cm), "
            "19cm剪刀尖 X=%+.1f cm (距最外叶净空 %+.1f cm)\n"
            "  止抖等待: 到位后强制静置 %.1f 秒，待机械臂与 D435i 相机完全止抖后再锁目标。",
            self.BASE_FLOOR_HEIGHT_CM,
            trunk_cm,
            leaf_cm,
            unfold_mode_str,
            "已启用" if self.use_overview_pose else "已关闭",
            ov_cm[0], ov_cm[1], ov_cm[2], ov_floor_cm,
            tip_cm[0], leaf_cm - tip_cm[0],
            self.unfold_settle_s,
        )

    def ensure_ready_state(self):
        """
        v6.0.0 安全展开：
        - 默认 use_forward_unfold=false：直接从折叠/PASSIVE 态以温和 JOINTCTRL S 曲线抬升至 overview，
          绝不向前探出超过 overview，彻底避免撞击 85cm 树干 / 40cm 树冠外叶；
        - 若手动将 use_forward_unfold=true：兼容旧版 labelRun("forward") -> overview 两步展开；
        - 到位后强制静置 unfold_settle_s (默认 2.5s) 止抖。
        """
        if not self.unfold_before_scan:
            return

        if self.backend == "mock":
            self._log_unfold_coordinate_briefing()
            if self.use_overview_pose:
                self.current_T = np.eye(4, dtype=np.float64)
                self.current_T[:3, 3] = self.overview_pose_flange.copy()
                self._publish_flange_pose(self.current_T)
                rospy.loginfo(
                    "[Z1ControllerAdapter][MOCK] 已模拟直达 overview 位姿 flange=%s m",
                    np.round(self.overview_pose_flange, 3),
                )
            return

        if self.backend != "z1_sdk" or self.z1_arm is None:
            return

        state = self.z1_arm.getCurrentState()
        if state == self.z1_mod.ArmFSMState.INVALID:
            raise RuntimeError("机械臂状态为 INVALID（未连上 ./z1_ctrl），请检查终端 1！")

        q = np.asarray(self.z1_arm.lowstate.getQ(), dtype=np.float64)
        is_passive = state == self.z1_mod.ArmFSMState.PASSIVE
        is_folded = float(np.linalg.norm(q[:3])) < 0.15

        if is_passive or is_folded:
            self._log_unfold_coordinate_briefing()
            if self.use_forward_unfold:
                rospy.loginfo(
                    "[Z1ControllerAdapter] (兼容模式) 检测到折叠/PASSIVE (state=%s, ||q1..3||=%.3f)，先执行 labelRun('%s')...",
                    state, float(np.linalg.norm(q[:3])), self.unfold_label,
                )
                self.z1_arm.setWait(True)
                self.z1_arm.labelRun(self.unfold_label)
                time.sleep(0.4)

            if self.use_overview_pose:
                rospy.loginfo(
                    "[Z1ControllerAdapter] 平滑抬升至 overview 全景观测位姿 flange=%s m (max_speed=%.2f rad/s)...",
                    np.round(self.overview_pose_flange, 3), self.unfold_max_speed,
                )
                ok_ov = self.move_to_pose(
                    self.overview_pose_flange,
                    np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64),
                    linear=False,
                    max_speed=self.unfold_max_speed,
                )
                if not ok_ov:
                    if self.use_forward_unfold:
                        rospy.logwarn(
                            "[Z1ControllerAdapter] overview 移动未成功，将安全保持在 '%s' 位姿继续观测。",
                            self.unfold_label,
                        )
                    else:
                        raise RuntimeError(
                            "直接从折叠态抬升至 overview 预检未通过，机械臂已保持静止以保安全！\n"
                            "一分钟恢复方案：在 robot_params.yaml 中临时将 use_forward_unfold 改为 true 后重试。"
                        )

            rospy.loginfo(
                "[Z1ControllerAdapter] 展开到位，强制静置 %.1f 秒等待机械臂与相机完全止抖...",
                self.unfold_settle_s,
            )
            time.sleep(max(0.0, self.unfold_settle_s))
            flange_now = self.get_current_flange_pos()
            rospy.loginfo(
                "[Z1ControllerAdapter] 止抖完成！当前实测法兰(link00)=[%.3f, %.3f, %.3f] m (离地 %.1f cm)",
                flange_now[0], flange_now[1], flange_now[2],
                self.BASE_FLOOR_HEIGHT_CM + flange_now[2] * 100.0,
            )
        else:
            flange_now = self.get_current_flange_pos()
            ov_err = float(np.linalg.norm(flange_now - self.overview_pose_flange))
            if self.use_overview_pose and ov_err > 0.03:
                rospy.loginfo(
                    "[Z1ControllerAdapter] 机械臂已展开但不在 overview 位姿 (偏差 %.3fm > 0.03m)，先平滑回到 overview 并止抖...",
                    ov_err,
                )
                ok_ov = self.move_to_pose(
                    self.overview_pose_flange,
                    np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64),
                    linear=False,
                )
                if ok_ov:
                    rospy.loginfo(
                        "[Z1ControllerAdapter] 已回到 overview，静置 %.1f 秒等待相机止抖...",
                        self.unfold_settle_s,
                    )
                    time.sleep(max(0.0, self.unfold_settle_s))
                else:
                    rospy.logwarn("[Z1ControllerAdapter] 回 overview 位姿未成功，将在当前位置继续。")
                    time.sleep(0.3)
            else:
                rospy.loginfo(
                    "[Z1ControllerAdapter] 机械臂已处于 overview 展开位姿 (state=%s, 法兰=[%.3f, %.3f, %.3f] m)，跳过重复展开。",
                    state, flange_now[0], flange_now[1], flange_now[2],
                )
                time.sleep(0.3)

    # ------------------------------------------------------------------
    # Backend 2 (可选): ROS 1 MoveIt
    # ------------------------------------------------------------------
    def _init_moveit(self):
        try:
            import moveit_commander
        except ImportError as exc:
            raise RuntimeError("未找到 moveit_commander") from exc

        group_name = rospy.get_param("/robot/moveit_group_name", "manipulator")
        vel_scale = float(rospy.get_param("/robot/moveit_vel_scale", 0.25))
        acc_scale = float(rospy.get_param("/robot/moveit_acc_scale", 0.25))

        moveit_commander.roscpp_initialize(sys.argv)
        self.move_group = moveit_commander.MoveGroupCommander(group_name)
        self.move_group.set_max_velocity_scaling_factor(vel_scale)
        self.move_group.set_max_acceleration_scaling_factor(acc_scale)
        rospy.loginfo("[Z1ControllerAdapter] MoveIt 后端已就绪 (group=%s)", group_name)

    # ------------------------------------------------------------------
    # 公共状态读取与全路径 IK/限位/奇异预检接口
    # ------------------------------------------------------------------
    def get_current_joint_positions(self) -> np.ndarray:
        if self.backend == "z1_sdk" and self.z1_arm is not None:
            return np.asarray(self.z1_arm.lowstate.getQ(), dtype=np.float64).reshape(6)
        return self.current_q_mock.copy()

    def get_current_flange_transform(self) -> np.ndarray:
        if self.backend == "z1_sdk" and self.z1_arm is not None:
            q = self.get_current_joint_positions()
            return np.asarray(
                self.z1_arm._ctrlComp.armModel.forwardKinematics(q, 6), dtype=np.float64
            )
        if self.backend == "moveit" and self.move_group is not None:
            p = self.move_group.get_current_pose().pose
            T = np.eye(4, dtype=np.float64)
            T[:3, :3] = quaternion_to_rotation_matrix(
                np.array([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])
            )
            T[:3, 3] = [p.position.x, p.position.y, p.position.z]
            return T
        return self.current_T.copy()

    def get_current_flange_pos(self) -> np.ndarray:
        return self.get_current_flange_transform()[:3, 3].copy()

    def _pose_to_homo(self, position: np.ndarray, quaternion: np.ndarray) -> np.ndarray:
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = quaternion_to_rotation_matrix(quaternion)
        T[:3, 3] = np.asarray(position, dtype=np.float64)
        return T

    def _homo_to_z1_posture(self, T: np.ndarray) -> np.ndarray:
        if self.z1_mod is not None and hasattr(self.z1_mod, "homoToPosture"):
            return np.asarray(self.z1_mod.homoToPosture(T), dtype=np.float64).reshape(6)
        r, p, y = rotation_matrix_to_rpy(T[:3, :3])
        return np.array([r, p, y, T[0, 3], T[1, 3], T[2, 3]], dtype=np.float64)

    def check_pose_reachable(
        self,
        position: np.ndarray,
        quaternion: np.ndarray,
        q_ref: Optional[np.ndarray] = None,
    ) -> Tuple[bool, str, Optional[np.ndarray]]:
        """
        下发运动前的严格 3 级离线预检 (v6.0.0)：
        1. 优先用 checkInWorkSpace=False 在 q_ref 附近求连续分支 IK，失败再用 True 兜底；
        2. 校验终点 q_sol 严格落在 [q_min_hw + margin, q_max_hw - margin] 且单关节跳变 <= max_joint_jump_rad；
        3. 沿 q_start -> q_sol 抽检 path_check_samples 个中间态：允许从贴近限位的 q_start（如 PASSIVE 零位）
           向安全区离开，但严禁任何点越出硬件限位或进入奇异区。
        """
        if self.backend != "z1_sdk" or self.z1_arm is None:
            return True, "OK(non-sdk)", None

        T = self._pose_to_homo(position, quaternion)
        model = self.z1_arm._ctrlComp.armModel
        q_start = (
            np.asarray(q_ref, dtype=np.float64).reshape(6)
            if q_ref is not None
            else self.get_current_joint_positions()
        )

        ik_branch = "连续分支"
        ok, q_sol = model.inverseKinematics(T, q_start, False)
        if not ok:
            ik_branch = "全空间兜底"
            ok, q_sol = model.inverseKinematics(T, q_start, True)
        if not ok:
            return False, "IK无解(超出工作空间或姿态不可达)", None

        q_sol = np.asarray(q_sol, dtype=np.float64).reshape(6)

        dq_max = float(np.max(np.abs(q_sol - q_start)))
        if dq_max > self.max_joint_jump:
            return False, f"关节跳变过大(dq={dq_max:.2f}rad > {self.max_joint_jump:.2f})", q_sol

        q_min_hw = np.asarray(model.getJointQMin(), dtype=np.float64).reshape(6)
        q_max_hw = np.asarray(model.getJointQMax(), dtype=np.float64).reshape(6)
        q_min_safe = q_min_hw + self.joint_limit_margin
        q_max_safe = q_max_hw - self.joint_limit_margin

        # 终点必须严格处于安全裕度内
        if np.any(q_sol < q_min_safe) or np.any(q_sol > q_max_safe):
            bad_j = int(np.argmax((q_sol < q_min_safe) | (q_sol > q_max_safe))) + 1
            return False, f"终点触发 J{bad_j} 关节限位安全裕度", q_sol

        # 中间路径允许从贴边起点（如 PASSIVE q2=0, q3=0）向安全区平滑离开，但不得越过硬件限位
        q_min_path = np.maximum(q_min_hw, np.minimum(q_min_safe, q_start - 0.005))
        q_max_path = np.minimum(q_max_hw, np.maximum(q_max_safe, q_start + 0.005))
        samples = max(2, self.path_check_samples)

        for i in range(1, samples + 1):
            alpha = i / float(samples)
            q_mid = (1.0 - alpha) * q_start + alpha * q_sol
            if np.any(q_mid < q_min_path) or np.any(q_mid > q_max_path):
                bad_j = int(np.argmax((q_mid < q_min_path) | (q_mid > q_max_path))) + 1
                return False, f"路径点 {i}/{samples} 触发 J{bad_j} 关节限位保护", q_sol
            if bool(model.checkInSingularity(q_mid)):
                return False, f"路径点 {i}/{samples} 进入 J1/J5 共轴奇异区", q_sol

        return True, f"OK({ik_branch}, dq={dq_max:.2f}rad, 全路径{samples}点通过)", q_sol

    # ------------------------------------------------------------------
    # 公共运动执行接口
    # ------------------------------------------------------------------
    def move_to_joint_positions(
        self,
        q_target: np.ndarray,
        max_speed: Optional[float] = None,
        abort_check: Optional[Callable[[], bool]] = None,
    ) -> bool:
        """基于宇树官方 highcmd_development.cpp 的 JOINTCTRL 五次多项式 S 曲线关节轨迹执行。"""
        q_goal = np.asarray(q_target, dtype=np.float64).reshape(6)

        if self.backend == "mock":
            rospy.loginfo("[Z1ControllerAdapter][MOCK] JOINTCTRL S曲线 -> q=%s", np.round(q_goal, 3))
            time.sleep(0.15)
            self.current_q_mock = q_goal.copy()
            return True

        if self.backend != "z1_sdk" or self.z1_arm is None:
            rospy.logerr("[Z1ControllerAdapter] move_to_joint_positions 仅支持 z1_sdk 后端")
            return False

        model = self.z1_arm._ctrlComp.armModel
        q_start = self.get_current_joint_positions()
        delta_q = q_goal - q_start
        max_delta = float(np.max(np.abs(delta_q)))
        if max_delta < 1e-3:
            return True

        hw_speed_max = float(np.min(np.asarray(model.getJointSpeedMax(), dtype=np.float64)))
        v_limit = min(float(max_speed or self.movej_speed), 0.5 * hw_speed_max)
        v_limit = max(v_limit, 0.1)
        duration = max(self.min_traj_duration_s, 1.875 * max_delta / v_limit)
        if duration > self.move_timeout_s:
            rospy.logerr(
                "[Z1ControllerAdapter] 所需安全轨迹时长 %.2fs 超过 move_timeout_s=%.2fs "
                "(max_delta=%.2f rad, v_limit=%.2f rad/s)，拒绝超速执行！",
                duration, self.move_timeout_s, max_delta, v_limit,
            )
            return False

        dt = max(float(self.z1_arm._ctrlComp.dt), 0.002)
        steps = max(1, int(math.ceil(duration / dt)))
        zero_tau = np.zeros(6, dtype=np.float64)

        self.z1_arm.startTrack(self.z1_mod.ArmFSMState.JOINTCTRL)
        t_start = time.perf_counter()

        for i in range(1, steps + 1):
            if rospy.is_shutdown():
                return False
            if abort_check is not None and abort_check():
                q_hold = self.get_current_joint_positions()
                self.z1_arm.q = q_hold
                self.z1_arm.qd = zero_tau
                self.z1_arm.setArmCmd(q_hold, zero_tau, zero_tau)
                rospy.logwarn("[Z1ControllerAdapter] JOINTCTRL 收到安全中断，已立即悬停!")
                return False

            tau = i / float(steps)
            s = 10.0 * (tau ** 3) - 15.0 * (tau ** 4) + 6.0 * (tau ** 5)
            s_dot = (30.0 * (tau ** 2) - 60.0 * (tau ** 3) + 30.0 * (tau ** 4)) / duration

            q_cmd = q_start + s * delta_q
            qd_cmd = s_dot * delta_q

            self.z1_arm.q = q_cmd
            self.z1_arm.qd = qd_cmd
            self.z1_arm.setArmCmd(q_cmd, qd_cmd, zero_tau)

            next_t = t_start + i * dt
            sleep_s = next_t - time.perf_counter()
            if sleep_s > 0.0:
                time.sleep(sleep_s)

        for _ in range(10):
            self.z1_arm.q = q_goal
            self.z1_arm.qd = zero_tau
            self.z1_arm.setArmCmd(q_goal, zero_tau, zero_tau)
            time.sleep(0.005)

        q_err = float(np.max(np.abs(self.get_current_joint_positions() - q_goal)))
        if q_err > 0.08:
            rospy.logwarn("[Z1ControllerAdapter] JOINTCTRL 到位关节误差偏大: %.3f rad", q_err)
        return True

    def move_to_pose(
        self,
        position: np.ndarray,
        quaternion: np.ndarray,
        linear: bool = False,
        abort_check: Optional[Callable[[], bool]] = None,
        q_hint: Optional[np.ndarray] = None,
        max_speed: Optional[float] = None,
    ) -> bool:
        pos = np.asarray(position, dtype=np.float64)
        quat = np.asarray(quaternion, dtype=np.float64)

        if self.backend == "mock":
            mode_str = "MoveL(直线)" if linear else f"{self.z1_traj_mode.upper()}(关节空间)"
            rospy.loginfo(
                "[Z1ControllerAdapter][MOCK] %s -> pos=(%.3f, %.3f, %.3f)",
                mode_str, pos[0], pos[1], pos[2],
            )
            steps = 6 if linear else 3
            for _ in range(steps):
                if abort_check is not None and abort_check():
                    rospy.logwarn("[Z1ControllerAdapter][MOCK] 收到安全中断，立即停止!")
                    return False
                time.sleep(0.04)
            self.current_T[:3, :3] = quaternion_to_rotation_matrix(quat)
            self.current_T[:3, 3] = pos.copy()
            self._publish_flange_pose(self.current_T)
            return True

        if self.backend == "z1_sdk":
            return self._move_z1_sdk(
                pos, quat, linear=linear, abort_check=abort_check, q_hint=q_hint, max_speed=max_speed
            )

        if self.backend == "moveit":
            return self._move_moveit(pos, quat, linear=linear, abort_check=abort_check)

        rospy.logerr("[Z1ControllerAdapter] 未知后端: %s", self.backend)
        return False

    def _exec_z1_nonblocking(
        self,
        posture: np.ndarray,
        use_linear: bool,
        target_pos: np.ndarray,
        abort_check: Optional[Callable[[], bool]],
    ) -> bool:
        target_vec = np.asarray(posture, dtype=np.float64).reshape(6)
        armState = self.z1_mod.ArmFSMState

        if float(np.linalg.norm(self.get_current_flange_pos() - target_pos)) < 0.002:
            return True

        self.z1_arm.setWait(False)
        if use_linear:
            ok = bool(self.z1_arm.MoveL(target_vec, self.movel_speed))
            moving_state = armState.MOVEL
        else:
            ok = bool(self.z1_arm.MoveJ(target_vec, self.movej_speed))
            moving_state = armState.MOVEJ

        if not ok:
            rospy.logwarn(
                "[Z1ControllerAdapter] %s 下发返回 False (IK 不可达或状态拒绝)",
                "MoveL" if use_linear else "MoveJ",
            )
            return False

        t0 = time.time()
        entered_moving = False
        rate = rospy.Rate(50)
        while not rospy.is_shutdown():
            if abort_check is not None and abort_check():
                rospy.logwarn("[Z1ControllerAdapter] 收到安全回退信号，立即切换 JOINTCTRL 停止当前运动!")
                self.z1_arm.setFsm(armState.JOINTCTRL)
                return False

            st = self.z1_arm.getCurrentState()
            if st == moving_state:
                entered_moving = True

            cur_pos = self.get_current_flange_pos()
            pos_err = float(np.linalg.norm(cur_pos - target_pos))

            if (entered_moving and st == armState.JOINTCTRL) or (entered_moving and pos_err < 0.002):
                return True

            if time.time() - t0 > self.move_timeout_s:
                rospy.logwarn(
                    "[Z1ControllerAdapter] 运动超时 (%.1fs, state=%s, pos_err=%.3fm)，主动停止避免卡死!",
                    self.move_timeout_s, st, pos_err,
                )
                self.z1_arm.setFsm(armState.JOINTCTRL)
                return pos_err < 0.025

            rate.sleep()
        return False

    def _move_z1_sdk(
        self,
        pos: np.ndarray,
        quat: np.ndarray,
        linear: bool,
        abort_check,
        q_hint: Optional[np.ndarray] = None,
        max_speed: Optional[float] = None,
    ) -> bool:
        if q_hint is not None:
            q_sol = np.asarray(q_hint, dtype=np.float64).reshape(6)
        else:
            ok_ik, reason, q_sol = self.check_pose_reachable(pos, quat)
            if not ok_ik or q_sol is None:
                rospy.logwarn("[Z1ControllerAdapter] 预检跳过不可达目标 pos=%s: %s", np.round(pos, 3), reason)
                return False

        if not linear and self.z1_traj_mode == "jointctrl":
            return self.move_to_joint_positions(q_sol, max_speed=max_speed, abort_check=abort_check)

        T = self._pose_to_homo(pos, quat)
        posture = self._homo_to_z1_posture(T)
        return self._exec_z1_nonblocking(posture, linear, pos, abort_check)

    def _move_moveit(self, pos: np.ndarray, quat: np.ndarray, linear: bool, abort_check) -> bool:
        target = Pose()
        target.position.x, target.position.y, target.position.z = float(pos[0]), float(pos[1]), float(pos[2])
        target.orientation.x, target.orientation.y, target.orientation.z, target.orientation.w = (
            float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
        )
        if linear:
            self.move_group.set_max_velocity_scaling_factor(min(0.15, self.movel_speed))
            plan, fraction = self.move_group.compute_cartesian_path([target], 0.01, 0.0)
            if fraction < 0.85:
                return False
            self.move_group.execute(plan, wait=True)
            return True
        self.move_group.set_pose_target(target)
        ok = bool(self.move_group.go(wait=True))
        self.move_group.stop()
        self.move_group.clear_pose_targets()
        return ok

    def move_home(self) -> bool:
        if self.backend == "z1_sdk" and self.z1_arm is not None:
            rospy.loginfo("[Z1ControllerAdapter] z1_sdk 执行 backToStart() 回原位...")
            self.z1_arm.setWait(True)
            self.z1_arm.backToStart()
            return True
        return self.move_to_pose(
            self.home_pose[:3], np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64), linear=False
        )

    def shutdown(self):
        """非阻塞安全退出，杜绝 Ctrl+C 僵死留下僵尸进程抢占 UDP 端口。"""
        self._stop_state_thread = True
        if self.z1_arm is not None:
            try:
                st = self.z1_arm.getCurrentState()
                armState = self.z1_mod.ArmFSMState
                if st not in (armState.PASSIVE, armState.INVALID):
                    self.z1_arm.setWait(False)
                    self.z1_arm.backToStart()
                    t0 = time.time()
                    while time.time() - t0 < 4.0:
                        if self.z1_arm.getCurrentState() in (armState.PASSIVE, armState.JOINTCTRL):
                            q = np.asarray(self.z1_arm.lowstate.getQ(), dtype=np.float64)
                            if float(np.linalg.norm(q[:3])) < 0.15:
                                break
                        time.sleep(0.1)
                self.z1_arm.loopOff()
            except Exception:
                pass
