#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
宇树 Z1 机械臂统一控制适配层 (已按用户环境默认适配 z1_sdk)

支持模式（config/robot_params.yaml 中 robot.control_backend）：
  1. "z1_sdk" : 默认，对接 z1_controller + z1_sdk (unitree_arm_interface)
                - 自动兼容 postureToHomo 4x4 矩阵与 6 维位姿接口
                - 直线靠近果梗阶段自动拆分为 1cm 安全微步，每步检查角速度回退信号，遇阻可中途立刻停下回位
                - 自带 100Hz 线程发布 /joint_states (q / dq / tau) 供角速度监测节点使用
  2. "moveit" : 可选，ROS 1 MoveIt 后端
  3. "mock"   : mock_mode:=true 时启用，无硬件干跑测试
"""

import math
import sys
import threading
import time
from typing import Callable, Optional

import numpy as np
import rospy
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState


def quaternion_to_rpy(q: np.ndarray):
    """[qx, qy, qz, qw] -> (roll, pitch, yaw) 弧度"""
    x, y, z, w = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class Z1ControllerAdapter:
    """宇树 Z1 统一运动控制与状态读取接口"""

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
        self.current_pos = self.home_pose[:3].copy()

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
        sdk_lib_path = rospy.get_param("/robot/z1_sdk_lib_path", "/home/unitree/z1_sdk/lib")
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
        # 你使用的是自制 RS485 剪刀而非宇树原装夹爪，因此 hasGripper=False
        self.z1_arm = unitree_arm_interface.ArmInterface(hasGripper=False)
        self.z1_arm.loopOn()

        # 启动 100Hz 关节状态桥接线程，把 z1_sdk 的 q/dq/tau 发到 /joint_states 供角速度监测节点使用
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

    def _posture_to_sdk_target(self, posture: np.ndarray):
        """自动兼容不同版本 z1_sdk（4x4 齐次矩阵 postureToHomo 或 6 维位姿向量）"""
        if self.z1_mod is not None and hasattr(self.z1_mod, "postureToHomo"):
            return self.z1_mod.postureToHomo(posture)
        return posture

    # ------------------------------------------------------------------
    # Backend 2 (可选): ROS 1 MoveIt
    # ------------------------------------------------------------------
    def _init_moveit(self):
        try:
            import moveit_commander
        except ImportError as exc:
            raise RuntimeError(
                "未找到 moveit_commander，请确认已安装 ROS 1 MoveIt "
                "(sudo apt install ros-noetic-moveit-commander)"
            ) from exc

        group_name = rospy.get_param("/robot/moveit_group_name", "manipulator")
        vel_scale = float(rospy.get_param("/robot/moveit_vel_scale", 0.25))
        acc_scale = float(rospy.get_param("/robot/moveit_acc_scale", 0.25))

        moveit_commander.roscpp_initialize(sys.argv)
        self.move_group = moveit_commander.MoveGroupCommander(group_name)
        self.move_group.set_max_velocity_scaling_factor(vel_scale)
        self.move_group.set_max_acceleration_scaling_factor(acc_scale)
        rospy.loginfo("[Z1ControllerAdapter] MoveIt 后端已就绪 (group=%s)", group_name)

    # ------------------------------------------------------------------
    # 公共运动接口
    # ------------------------------------------------------------------
    def get_current_flange_pos(self) -> np.ndarray:
        if self.backend == "z1_sdk" and self.z1_arm is not None:
            q = self.z1_arm.lowstate.getQ()
            T = np.asarray(self.z1_arm._ctrlComp.armModel.forwardKinematics(q, 6), dtype=np.float64)
            return T[:3, 3].copy()

        if self.backend == "moveit" and self.move_group is not None:
            pose = self.move_group.get_current_pose().pose
            return np.array([pose.position.x, pose.position.y, pose.position.z], dtype=np.float64)

        return self.current_pos.copy()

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
            mode_str = "MoveL(直线)" if linear else "MoveJ(关节)"
            rospy.loginfo(
                "[Z1ControllerAdapter][MOCK] %s -> pos=(%.3f, %.3f, %.3f)",
                mode_str, pos[0], pos[1], pos[2],
            )
            steps = 8 if linear else 4
            for _ in range(steps):
                if abort_check is not None and abort_check():
                    rospy.logwarn("[Z1ControllerAdapter][MOCK] 收到安全中断，立即停止推进!")
                    return False
                time.sleep(0.05)
            self.current_pos = pos.copy()
            return True

        if self.backend == "z1_sdk":
            return self._move_z1_sdk(pos, quat, linear=linear, abort_check=abort_check)

        if self.backend == "moveit":
            return self._move_moveit(pos, quat, linear=linear, abort_check=abort_check)

        rospy.logerr("[Z1ControllerAdapter] 未知后端: %s", self.backend)
        return False

    def _move_z1_sdk(self, pos: np.ndarray, quat: np.ndarray, linear: bool, abort_check) -> bool:
        roll, pitch, yaw = quaternion_to_rpy(quat)

        if linear and abort_check is not None:
            # 直线靠近果梗阶段：拆分为 1cm 微步推进，每步检查安全回退标志，确保遇到枝叶阻力能中途立刻停下
            start_pos = self.get_current_flange_pos()
            dist = float(np.linalg.norm(pos - start_pos))
            num_steps = max(1, int(math.ceil(dist / max(self.approach_step_m, 0.005))))
            for i in range(1, num_steps + 1):
                if abort_check():
                    rospy.logwarn(
                        "[Z1ControllerAdapter] z1_sdk 推进第 %d/%d 微步触发安全回退，立即中止!",
                        i, num_steps,
                    )
                    return False
                alpha = i / float(num_steps)
                wp = start_pos + alpha * (pos - start_pos)
                posture = np.array([roll, pitch, yaw, wp[0], wp[1], wp[2]], dtype=np.float64)
                target = self._posture_to_sdk_target(posture)
                ok = bool(self.z1_arm.MoveL(target, self.movel_speed))
                if not ok:
                    rospy.logwarn("[Z1ControllerAdapter] z1_sdk MoveL 第 %d/%d 微步返回失败!", i, num_steps)
                    return False
            return not abort_check()

        posture = np.array([roll, pitch, yaw, pos[0], pos[1], pos[2]], dtype=np.float64)
        target = self._posture_to_sdk_target(posture)
        if linear:
            return bool(self.z1_arm.MoveL(target, self.movel_speed))
        return bool(self.z1_arm.MoveJ(target, self.movej_speed))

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
            if abort_check is None:
                return bool(self.move_group.execute(plan, wait=True))

            self.move_group.execute(plan, wait=False)
            rate = rospy.Rate(50)
            t_start = rospy.get_time()
            while not rospy.is_shutdown():
                if abort_check():
                    self.move_group.stop()
                    self.move_group.clear_pose_targets()
                    return False
                if np.linalg.norm(self.get_current_flange_pos() - pos) < 0.008:
                    return True
                if rospy.get_time() - t_start > 15.0:
                    self.move_group.stop()
                    return False
                rate.sleep()
            return False

        vel_scale = float(rospy.get_param("/robot/moveit_vel_scale", 0.25))
        self.move_group.set_max_velocity_scaling_factor(vel_scale)
        self.move_group.set_pose_target(target)
        ok = bool(self.move_group.go(wait=True))
        self.move_group.stop()
        self.move_group.clear_pose_targets()
        return ok

    def move_home(self) -> bool:
        if self.backend == "z1_sdk" and self.z1_arm is not None:
            rospy.loginfo("[Z1ControllerAdapter] z1_sdk 执行 backToStart() 回原位...")
            self.z1_arm.backToStart()
            return True
        return self.move_to_pose(
            self.home_pose[:3], np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64), linear=False
        )

    def shutdown(self):
        self._stop_state_thread = True
        if self.z1_arm is not None:
            try:
                self.z1_arm.backToStart()
                self.z1_arm.loopOff()
            except Exception:
                pass
