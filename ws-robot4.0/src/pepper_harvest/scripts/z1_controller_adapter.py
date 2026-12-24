#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
宇树 Z1 机械臂统一控制适配层 (v3: 严格对照 z1_sdk 底层源码的 JOINTCTRL 五次多项式轨迹规划)

底层源码核对依据（unitreerobotics/z1_sdk）：
1. ArmModel.h:
   - inverseKinematics(Tdes, qPast, checkInWorkSpace):
     * False = 仅在 qPast 附近求连续分支逆解（彻底杜绝翻肘/翻腕撞株！）
     * True  = 全空间搜索（仅作兜底，并加最大关节跳变限制）
   - checkInSingularity(q): 检测 J1/J5 共轴奇异 (x5^2 + y5^2 < 0.1^2)
   - getJointQMin() / getJointQMax() / getJointSpeedMax(): 官方硬件限位与限速
2. examples/highcmd_development.cpp + examples_py/arm_python_interface.cpp:
   - startTrack(ArmFSMState.JOINTCTRL) 进入宇树自带安全 PD+重力补偿的关节追踪模式
   - Python 中 setArmCmd(q, qd, tau) 必须传 3 个参数（arm_python_interface.cpp 第 121 行），
     JOINTCTRL 下 tau 传 np.zeros(6)，并同步赋值 arm.q / arm.qd，由 loopOn() 500Hz 线程下发。
   - homoToPosture(T) 是 SDK 原生 4x4->Vec6 转换，在备用 movej/movel 模式下消除欧拉角约定偏差。
3. 运动前对 q_start -> q_target 之间的 20 个插值中间点逐一校验限位与奇异点，
   任何中间点触发限位或奇异即提前拦截，绝不让真机走一半卡死！
"""

import math
import sys
import threading
import time
from typing import Callable, Optional, Tuple

import numpy as np
import rospy
from geometry_msgs.msg import Pose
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


def rotation_matrix_to_rpy(R: np.ndarray) -> Tuple[float, float, float]:
    """3x3 旋转矩阵 -> (roll, pitch, yaw) ZYX 欧拉角（仅在无 SDK homoToPosture 时兜底）"""
    roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
    pitch = math.atan2(float(-R[2, 0]), math.hypot(float(R[2, 1]), float(R[2, 2])))
    yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    return roll, pitch, yaw


class Z1ControllerAdapter:
    """宇树 Z1 统一运动控制、全路径 IK/奇异预检与五次多项式关节轨迹执行器"""

    JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]

    def __init__(self, mock_mode: bool = True):
        self.mock_mode = mock_mode
        self.backend = "mock" if mock_mode else rospy.get_param("/robot/control_backend", "z1_sdk")
        self.z1_traj_mode = str(rospy.get_param("/robot/z1_traj_mode", "jointctrl")).strip().lower()
        self.home_pose = np.asarray(
            rospy.get_param("/robot/home_pose", [0.30, 0.0, 0.35, 0.0, 0.0, 0.0]), dtype=np.float64
        )
        self.movej_speed = float(rospy.get_param("/robot/movej_speed", 0.45))
        self.movel_speed = float(rospy.get_param("/robot/movel_approach_speed", 0.08))
        self.approach_step_m = float(rospy.get_param("/robot/approach_step_m", 0.01))
        self.move_timeout_s = float(rospy.get_param("/robot/move_timeout_s", 12.0))
        self.min_traj_duration_s = float(rospy.get_param("/robot/min_traj_duration_s", 1.0))
        self.max_joint_jump = float(rospy.get_param("/robot/max_joint_jump_rad", 1.8))
        self.joint_limit_margin = float(rospy.get_param("/robot/joint_limit_margin_rad", 0.05))
        self.path_check_samples = int(rospy.get_param("/robot/path_check_samples", 20))
        self.unfold_before_scan = bool(rospy.get_param("/robot/unfold_before_scan", True))
        self.unfold_label = str(rospy.get_param("/robot/unfold_label", "forward"))

        self.current_T = np.eye(4, dtype=np.float64)
        self.current_T[:3, 3] = self.home_pose[:3]
        self.current_q_mock = np.zeros(6, dtype=np.float64)

        self.move_group = None
        self.z1_arm = None
        self.z1_mod = None
        self._stop_state_thread = False
        self._state_thread = None

        if self.backend == "z1_sdk":
            self._init_z1_sdk()
        elif self.backend == "moveit":
            self._init_moveit()
        else:
            rospy.loginfo("[Z1ControllerAdapter] 运行在 MOCK 干跑模式。")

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
                "请在 Jetson 终端运行: find ~ -name 'unitree_arm_interface*.so'\n"
                "并将查到的目录路径填入 config/robot_params.yaml 的 z1_sdk_lib_path。"
            ) from exc

        self.z1_mod = unitree_arm_interface
        self.z1_arm = unitree_arm_interface.ArmInterface(hasGripper=False)
        self.z1_arm.loopOn()
        time.sleep(0.3)

        joint_topic = rospy.get_param("/robot/joint_states_topic", "/joint_states")
        self.joint_pub = rospy.Publisher(joint_topic, JointState, queue_size=10)
        self._state_thread = threading.Thread(target=self._z1_state_publish_loop, daemon=True)
        self._state_thread.start()
        rospy.loginfo(
            "[Z1ControllerAdapter] z1_sdk 后端已就绪 (traj_mode=%s, dt=%.4fs)，正在 100Hz 发布 %s",
            self.z1_traj_mode, float(self.z1_arm._ctrlComp.dt), joint_topic,
        )

    def _z1_state_publish_loop(self):
        rate = rospy.Rate(100)
        while not rospy.is_shutdown() and not self._stop_state_thread:
            try:
                q = list(self.z1_arm.lowstate.getQ())
                qd = list(self.z1_arm.lowstate.getQd())
                # 兼容宇树旧版 getQTau 与新版 getTau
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
            except Exception as exc:
                rospy.logwarn_throttle(5.0, "[Z1ControllerAdapter] 读取 z1_sdk lowstate 失败: %s", exc)
            rate.sleep()

    def ensure_ready_state(self):
        """
        确保机械臂脱离折叠零位奇异姿态（PASSIVE 或 J1~J3 折叠在限位边上时，先展开到 forward 姿态）。
        """
        if self.backend != "z1_sdk" or self.z1_arm is None or not self.unfold_before_scan:
            return
        state = self.z1_arm.getCurrentState()
        q = np.asarray(self.z1_arm.lowstate.getQ(), dtype=np.float64)
        is_passive = state == self.z1_mod.ArmFSMState.PASSIVE
        is_folded = float(np.linalg.norm(q[:3])) < 0.15
        if is_passive or is_folded:
            rospy.loginfo(
                "[Z1ControllerAdapter] 检测到机械臂处于折叠/PASSIVE状态 (state=%s, ||q1..3||=%.3f)，"
                "先执行 labelRun('%s') 展开...",
                state, float(np.linalg.norm(q[:3])), self.unfold_label,
            )
            self.z1_arm.setWait(True)
            self.z1_arm.labelRun(self.unfold_label)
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
        """返回完整的 4x4 齐次变换矩阵 T_base_flange（含旋转和平移）。"""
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
        """优先使用 SDK 原生 homoToPosture(T)，彻底避免欧拉角符号/顺序偏差。"""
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
        下发运动前的严格 3 级离线预检：
        1. 优先用 checkInWorkSpace=False 在 q_ref 附近求连续分支 IK（不翻腕），失败才用 True 兜底；
        2. 检查最大单关节跳变 <= max_joint_jump_rad；
        3. 沿 q_ref -> q_sol 均匀抽检 path_check_samples (默认 20) 个中间关节态，
           逐点校验官方限位 [qmin+margin, qmax-margin] 与 checkInSingularity(q_mid)。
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

        # 1. 优先连续分支逆解 (checkInWorkSpace=False)
        ik_branch = "连续分支"
        ok, q_sol = model.inverseKinematics(T, q_start, False)
        if not ok:
            ik_branch = "全空间兜底"
            ok, q_sol = model.inverseKinematics(T, q_start, True)
        if not ok:
            return False, "IK无解(超出工作空间或姿态不可达)", None

        q_sol = np.asarray(q_sol, dtype=np.float64).reshape(6)

        # 2. 单关节最大跳变校验
        dq_max = float(np.max(np.abs(q_sol - q_start)))
        if dq_max > self.max_joint_jump:
            return False, f"关节跳变过大(dq={dq_max:.2f}rad > {self.max_joint_jump:.2f})", q_sol

        # 3. 全路径 20 点关节限位 + 奇异点校验
        q_min = np.asarray(model.getJointQMin(), dtype=np.float64).reshape(6) + self.joint_limit_margin
        q_max = np.asarray(model.getJointQMax(), dtype=np.float64).reshape(6) - self.joint_limit_margin
        samples = max(2, self.path_check_samples)

        for i in range(1, samples + 1):
            alpha = i / float(samples)
            q_mid = (1.0 - alpha) * q_start + alpha * q_sol
            if np.any(q_mid < q_min) or np.any(q_mid > q_max):
                bad_j = int(np.argmax((q_mid < q_min) | (q_mid > q_max))) + 1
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
        """
        基于宇树官方 highcmd_development.cpp 的 JOINTCTRL 五次多项式 S 曲线关节轨迹执行：
        - 位置、速度、加速度在起止点均为 0，相机画面无抖动；
        - 使用宇树控制器内部安全 PD + 重力补偿（非裸力矩 LOWCMD）；
        - 每个控制周期 (dt=2ms) 实时响应 abort_check 安全中断。
        """
        q_goal = np.asarray(q_target, dtype=np.float64).reshape(6)

        if self.backend == "mock":
            rospy.loginfo("[Z1ControllerAdapter][MOCK] JOINTCTRL S曲线 -> q=%s", np.round(q_goal, 3))
            time.sleep(0.2)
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

        # 结合用户设定的 movej_speed 与官方最大关节速度，按五次多项式峰值速度系数 1.875 计算安全时长
        hw_speed_max = float(np.min(np.asarray(model.getJointSpeedMax(), dtype=np.float64)))
        v_limit = min(float(max_speed or self.movej_speed), 0.5 * hw_speed_max)
        v_limit = max(v_limit, 0.1)
        duration = max(self.min_traj_duration_s, 1.875 * max_delta / v_limit)
        duration = min(duration, self.move_timeout_s)

        dt = max(float(self.z1_arm._ctrlComp.dt), 0.002)
        steps = max(1, int(math.ceil(duration / dt)))
        zero_tau = np.zeros(6, dtype=np.float64)

        # 切入 JOINTCTRL 追踪状态（先同步当前姿态，避免瞬时跳变）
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
            # 五次多项式 S 曲线: s(0)=0, s(1)=1, s'(0)=s'(1)=0, s''(0)=s''(1)=0
            s = 10.0 * (tau ** 3) - 15.0 * (tau ** 4) + 6.0 * (tau ** 5)
            s_dot = (30.0 * (tau ** 2) - 60.0 * (tau ** 3) + 30.0 * (tau ** 4)) / duration

            q_cmd = q_start + s * delta_q
            qd_cmd = s_dot * delta_q

            # 同步写入属性与 setArmCmd(q, qd, tau)（严格 3 参数，兼容 pybind11 与 sendRecv）
            self.z1_arm.q = q_cmd
            self.z1_arm.qd = qd_cmd
            self.z1_arm.setArmCmd(q_cmd, qd_cmd, zero_tau)

            # 精确节拍等待，避免累计漂移
            next_t = t_start + i * dt
            sleep_s = next_t - time.perf_counter()
            if sleep_s > 0.0:
                time.sleep(sleep_s)

        # 末尾发 0 速度稳态保持 50ms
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
    ) -> bool:
        pos = np.asarray(position, dtype=np.float64)
        quat = np.asarray(quaternion, dtype=np.float64)

        if self.backend == "mock":
            mode_str = "MoveL(直线)" if linear else f"{self.z1_traj_mode.upper()}(关节空间)"
            rospy.loginfo(
                "[Z1ControllerAdapter][MOCK] %s -> pos=(%.3f, %.3f, %.3f)",
                mode_str, pos[0], pos[1], pos[2],
            )
            steps = 8 if linear else 4
            for _ in range(steps):
                if abort_check is not None and abort_check():
                    rospy.logwarn("[Z1ControllerAdapter][MOCK] 收到安全中断，立即停止!")
                    return False
                time.sleep(0.05)
            self.current_T[:3, :3] = quaternion_to_rotation_matrix(quat)
            self.current_T[:3, 3] = pos.copy()
            return True

        if self.backend == "z1_sdk":
            return self._move_z1_sdk(pos, quat, linear=linear, abort_check=abort_check, q_hint=q_hint)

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
        """
        备用方案 / 直线推进专用：使用 setWait(False) + 状态/误差/超时轮询执行 MoveJ 或 MoveL。
        """
        target_vec = np.asarray(posture, dtype=np.float64).reshape(6)
        armState = self.z1_mod.ArmFSMState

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

            if (entered_moving and st == armState.JOINTCTRL) or pos_err < 0.012:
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
    ) -> bool:
        # 1. 下发前全路径 IK + 限位 + 奇异点预检
        if q_hint is not None:
            q_sol = np.asarray(q_hint, dtype=np.float64).reshape(6)
        else:
            ok_ik, reason, q_sol = self.check_pose_reachable(pos, quat)
            if not ok_ik or q_sol is None:
                rospy.logwarn("[Z1ControllerAdapter] 预检跳过不可达目标 pos=%s: %s", np.round(pos, 3), reason)
                return False

        # 2. 扇形视点切换（非直线）：默认走 JOINTCTRL 五次多项式 S 曲线，彻底避开 MoveL/MoveJ 黑盒坑
        if not linear and self.z1_traj_mode == "jointctrl":
            return self.move_to_joint_positions(q_sol, abort_check=abort_check)

        # 3. 直线推进或备用 MoveJ 模式：统一用 SDK 原生 homoToPosture(T)
        T = self._pose_to_homo(pos, quat)
        if linear and abort_check is not None:
            start_pos = self.get_current_flange_pos()
            dist = float(np.linalg.norm(pos - start_pos))
            num_steps = max(1, int(math.ceil(dist / max(self.approach_step_m, 0.005))))
            for i in range(1, num_steps + 1):
                if abort_check():
                    return False
                wp = start_pos + (i / float(num_steps)) * (pos - start_pos)
                T_wp = T.copy()
                T_wp[:3, 3] = wp
                posture = self._homo_to_z1_posture(T_wp)
                if not self._exec_z1_nonblocking(posture, True, wp, abort_check):
                    return False
            return True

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
        self._stop_state_thread = True
        if self.z1_arm is not None:
            try:
                self.z1_arm.setWait(True)
                self.z1_arm.backToStart()
                self.z1_arm.loopOff()
            except Exception:
                pass
