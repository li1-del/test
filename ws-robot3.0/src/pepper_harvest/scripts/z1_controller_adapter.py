#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
宇树 Z1 机械臂统一控制适配层 (v2: 严格对照 z1_sdk/include/unitree_arm_sdk/control/unitreeArm.h)

核心修复：
1. 根据 unitreeArm.h 官方定义：
   - MoveJ(Vec6 posture, double maxSpeed) 接收的就是 [roll, pitch, yaw, x, y, z] 笛卡尔位姿，
     并在关节空间规划轨迹，彻底避免扇形点之间用 MoveL 触发直线奇异点卡死！
   - MoveL(Vec6 posture, double maxSpeed) 仅用于后续短距离直线靠近果梗。
2. 运动前自动检查是否处于折叠 PASSIVE 状态，若是则先 labelRun("forward") 展开避开 J2=0/J3=0 边界奇异。
3. 提供 check_pose_reachable()：下发运动前先用 armModel.inverseKinematics(..., True) +
   checkInSingularity() + 关节跳变量预检，不可达点直接跳过，绝不硬发给机械臂。
4. 使用 setWait(False) + 状态/位置/超时轮询，彻底杜绝阻塞无限等待！
5. 统一提供 get_current_flange_transform() 返回完整 4x4 矩阵 T_base_flange（含旋转），
   并使用 arm_python_interface.cpp 确认的 lowstate.getQTau()。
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
    """3x3 旋转矩阵 -> (roll, pitch, yaw) ZYX 欧拉角（弧度），与宇树 Z1 Vec6 一致"""
    roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
    pitch = math.atan2(float(-R[2, 0]), math.hypot(float(R[2, 1]), float(R[2, 2])))
    yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    return roll, pitch, yaw


class Z1ControllerAdapter:
    """宇树 Z1 统一运动控制、IK 预检与状态读取接口"""

    JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]

    def __init__(self, mock_mode: bool = True):
        self.mock_mode = mock_mode
        self.backend = "mock" if mock_mode else rospy.get_param("/robot/control_backend", "z1_sdk")
        self.home_pose = np.asarray(
            rospy.get_param("/robot/home_pose", [0.30, 0.0, 0.35, 0.0, 0.0, 0.0]), dtype=np.float64
        )
        self.movej_speed = float(rospy.get_param("/robot/movej_speed", 0.5))
        self.movel_speed = float(rospy.get_param("/robot/movel_approach_speed", 0.08))
        self.approach_step_m = float(rospy.get_param("/robot/approach_step_m", 0.01))
        self.move_timeout_s = float(rospy.get_param("/robot/move_timeout_s", 12.0))
        self.max_joint_jump = float(rospy.get_param("/robot/max_joint_jump_rad", 1.8))
        self.unfold_before_scan = bool(rospy.get_param("/robot/unfold_before_scan", True))
        self.unfold_label = str(rospy.get_param("/robot/unfold_label", "forward"))

        self.current_T = np.eye(4, dtype=np.float64)
        self.current_T[:3, 3] = self.home_pose[:3]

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
        rospy.loginfo("[Z1ControllerAdapter] z1_sdk 后端已就绪，正在 100Hz 发布 %s", joint_topic)

    def _z1_state_publish_loop(self):
        rate = rospy.Rate(100)
        while not rospy.is_shutdown() and not self._stop_state_thread:
            try:
                q = list(self.z1_arm.lowstate.getQ())
                qd = list(self.z1_arm.lowstate.getQd())
                tau = list(self.z1_arm.lowstate.getQTau())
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
        确保机械臂脱离折叠零位奇异姿态（PASSIVE / q≈0 时先展开到 forward 姿态）。
        """
        if self.backend != "z1_sdk" or self.z1_arm is None or not self.unfold_before_scan:
            return
        state = self.z1_arm.getCurrentState()
        q = np.asarray(self.z1_arm.lowstate.getQ(), dtype=np.float64)
        is_passive = state == self.z1_mod.ArmFSMState.PASSIVE
        is_folded = float(np.linalg.norm(q[:3])) < 0.15
        if is_passive or is_folded:
            rospy.loginfo(
                "[Z1ControllerAdapter] 检测到机械臂处于初始折叠/PASSIVE状态 (state=%s)，先执行 labelRun('%s') 展开...",
                state, self.unfold_label,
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
    # 公共状态读取与 IK 预检接口
    # ------------------------------------------------------------------
    def get_current_flange_transform(self) -> np.ndarray:
        """返回完整的 4x4 齐次变换矩阵 T_base_flange（含旋转和平移）。"""
        if self.backend == "z1_sdk" and self.z1_arm is not None:
            q = np.asarray(self.z1_arm.lowstate.getQ(), dtype=np.float64)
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

    def check_pose_reachable(
        self, position: np.ndarray, quaternion: np.ndarray
    ) -> Tuple[bool, str, Optional[np.ndarray]]:
        """
        下发运动前做离线 IK + 奇异点 + 关节跳变量预检，绝不向 Z1 发送无解目标。
        """
        if self.backend != "z1_sdk" or self.z1_arm is None:
            return True, "OK(non-sdk)", None

        pos = np.asarray(position, dtype=np.float64)
        R = quaternion_to_rotation_matrix(quaternion)
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = R
        T[:3, 3] = pos

        model = self.z1_arm._ctrlComp.armModel
        q_curr = np.asarray(self.z1_arm.lowstate.getQ(), dtype=np.float64)

        ok, q_sol = model.inverseKinematics(T, q_curr, True)
        if not ok:
            return False, "IK无解(超出工作空间或姿态不可达)", None

        q_sol = np.asarray(q_sol, dtype=np.float64)
        if bool(model.checkInSingularity(q_sol)):
            return False, "目标处于奇异点附近", q_sol

        dq_max = float(np.max(np.abs(q_sol - q_curr)))
        if dq_max > self.max_joint_jump:
            return False, f"关节跳变过大(dq={dq_max:.2f}rad > {self.max_joint_jump:.2f})", q_sol

        return True, f"OK(dq={dq_max:.2f}rad)", q_sol

    # ------------------------------------------------------------------
    # 公共运动执行接口
    # ------------------------------------------------------------------
    def move_to_pose(
        self,
        position: np.ndarray,
        quaternion: np.ndarray,
        linear: bool = False,
        abort_check: Optional[Callable[[], bool]] = None,
    ) -> bool:
        pos = np.asarray(position, dtype=np.float64)
        quat = np.asarray(quaternion, dtype=np.float64)

        if self.backend == "mock":
            mode_str = "MoveL(直线)" if linear else "MoveJ(关节空间位姿)"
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
            return self._move_z1_sdk(pos, quat, linear=linear, abort_check=abort_check)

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
        使用 setWait(False) + 状态/误差/超时轮询执行 MoveJ 或 MoveL，彻底杜绝阻塞卡死。
        """
        target_vec = np.asarray(posture, dtype=np.float64).reshape(6, 1)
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

        # 给底层状态机一点时间切入 MOVEJ/MOVEL，再轮询完成状态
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

            # 判定到位：离开运动状态回到 JOINTCTRL，或末端位置误差已小于 1.2cm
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

    def _move_z1_sdk(self, pos: np.ndarray, quat: np.ndarray, linear: bool, abort_check) -> bool:
        R = quaternion_to_rotation_matrix(quat)
        roll, pitch, yaw = rotation_matrix_to_rpy(R)

        # 下发前做 IK + 奇异点预检
        ok_ik, reason, _ = self.check_pose_reachable(pos, quat)
        if not ok_ik:
            rospy.logwarn("[Z1ControllerAdapter] 预检跳过不可达目标 pos=%s: %s", np.round(pos, 3), reason)
            return False

        if linear and abort_check is not None:
            # 短距离直线推进：拆分为微步 + 非阻塞超时保护
            start_pos = self.get_current_flange_pos()
            dist = float(np.linalg.norm(pos - start_pos))
            num_steps = max(1, int(math.ceil(dist / max(self.approach_step_m, 0.005))))
            for i in range(1, num_steps + 1):
                if abort_check():
                    return False
                wp = start_pos + (i / float(num_steps)) * (pos - start_pos)
                posture = np.array([roll, pitch, yaw, wp[0], wp[1], wp[2]], dtype=np.float64)
                if not self._exec_z1_nonblocking(posture, True, wp, abort_check):
                    return False
            return True

        posture = np.array([roll, pitch, yaw, pos[0], pos[1], pos[2]], dtype=np.float64)
        # 扇形视点切换使用 MoveJ(Vec6 posture, speed) 关节空间规划，避免 MoveL 直线奇异卡死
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
