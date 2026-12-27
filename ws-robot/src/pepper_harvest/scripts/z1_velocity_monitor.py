#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
宇树 Z1 关节角速度下降监测与安全回退节点 (核心创新点实验与保护模块)

功能：
1. 订阅 /joint_states（支持 z1_sdk / unitree_ros 桥接），实时监测关节角速度 dq 与力矩 effort；
2. 当外部状态机发布 /harvest/monitor_active = True（即推进靠近果梗阶段）时：
   - 计算当前关节角速度范数 ||dq||；
   - 若连续 debounce_frames 帧低于阈值（绝对下限或相对推进基准速度掉速比例超限），
     或任一关节估算力矩超过安全上限 max_joint_torque_nm，立即发布 /harvest/safety_retreat = True；
3. 自动将时间戳、q、dq、||dq||、effort 记录为 CSV，方便后续做不同枝叶遮挡等级的对比曲线。
"""

import csv
import os
import time

import numpy as np
import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32


class Z1VelocityMonitor:
    def __init__(self):
        rospy.init_node("z1_velocity_monitor", anonymous=False)

        self.joint_topic = rospy.get_param("/robot/joint_states_topic", "/joint_states")
        self.min_dq_norm = float(rospy.get_param("/velocity_monitor/min_dq_norm_rad_s", 0.04))
        self.drop_ratio = float(rospy.get_param("/velocity_monitor/drop_ratio_threshold", 0.45))
        self.debounce_frames = int(rospy.get_param("/velocity_monitor/debounce_frames", 5))
        self.max_torque = float(rospy.get_param("/velocity_monitor/max_joint_torque_nm", 12.0))
        self.record_csv = bool(rospy.get_param("/velocity_monitor/record_csv", True))
        self.csv_dir = rospy.get_param("/velocity_monitor/csv_output_dir", "/tmp/z1_velocity_logs")

        self.monitoring = False
        self.baseline_dq_norm = None
        self.low_vel_counter = 0
        self.retreat_triggered = False

        self.csv_file = None
        self.csv_writer = None
        if self.record_csv:
            os.makedirs(self.csv_dir, exist_ok=True)
            fname = time.strftime("z1_vel_%Y%m%d_%H%M%S.csv")
            fpath = os.path.join(self.csv_dir, fname)
            self.csv_file = open(fpath, "w", newline="")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(
                ["timestamp", "monitoring", "dq_norm", "max_abs_torque", "retreat_triggered", "dq_list", "effort_list"]
            )
            rospy.loginfo("[z1_velocity_monitor] 实验数据将记录至: %s", fpath)

        self.pub_retreat = rospy.Publisher("/harvest/safety_retreat", Bool, queue_size=5)
        self.pub_dq_norm = rospy.Publisher("/harvest/dq_norm", Float32, queue_size=10)

        rospy.Subscriber("/harvest/monitor_active", Bool, self._active_cb, queue_size=5)
        rospy.Subscriber(self.joint_topic, JointState, self._joint_cb, queue_size=20)
        rospy.on_shutdown(self._on_shutdown)

        rospy.loginfo("[z1_velocity_monitor] 已启动，监听关节话题: %s", self.joint_topic)

    def _active_cb(self, msg: Bool):
        if msg.data and not self.monitoring:
            self.monitoring = True
            self.baseline_dq_norm = None
            self.low_vel_counter = 0
            self.retreat_triggered = False
            rospy.loginfo("[z1_velocity_monitor] 进入推进监测模式，开始监测关节角速度下降...")
        elif not msg.data and self.monitoring:
            self.monitoring = False
            rospy.loginfo("[z1_velocity_monitor] 退出推进监测模式。")

    def _joint_cb(self, msg: JointState):
        if not msg.velocity:
            return
        dq = np.asarray(msg.velocity, dtype=np.float64)
        dq_norm = float(np.linalg.norm(dq))
        self.pub_dq_norm.publish(Float32(data=dq_norm))

        max_abs_torque = 0.0
        if msg.effort:
            eff = np.asarray(msg.effort, dtype=np.float64)
            max_abs_torque = float(np.max(np.abs(eff)))

        if self.monitoring and not self.retreat_triggered:
            # 1. 双重安全保护：估算力矩超上限立刻触发回退
            if max_abs_torque > self.max_torque:
                rospy.logwarn(
                    "[z1_velocity_monitor] 触发力矩安全保护! max|tau|=%.2f Nm > %.2f Nm，立即回退!",
                    max_abs_torque, self.max_torque,
                )
                self._trigger_retreat()
            else:
                # 2. 记录推进稳定初期的基准角速度（取前几帧中的较大值作为基准）
                if self.baseline_dq_norm is None and dq_norm > self.min_dq_norm:
                    self.baseline_dq_norm = dq_norm
                elif self.baseline_dq_norm is not None:
                    self.baseline_dq_norm = max(self.baseline_dq_norm, dq_norm)

                # TODO (开启阶段 3 真机剪切前必调):
                #   1) debounce_frames=5 在 100Hz /joint_states 下仅 50ms，起步加速阶段易误触发回退；
                #   2) z1_controller_adapter.py 的分段 1cm MoveL 每步末尾减速到 0，会与本掉速判定冲突。
                #   当前默认 scan_only_mode=true 不启用本监测；开启阶段 3 前请结合真机 velocity_csv 波形一起调参！
                # 3. 判定是否发生明显掉速
                dynamic_floor = (
                    self.baseline_dq_norm * self.drop_ratio
                    if self.baseline_dq_norm is not None
                    else self.min_dq_norm
                )
                effective_threshold = max(self.min_dq_norm, dynamic_floor)

                if dq_norm < effective_threshold:
                    self.low_vel_counter += 1
                    if self.low_vel_counter >= self.debounce_frames:
                        rospy.logwarn(
                            "[z1_velocity_monitor] 检测到关节角速度异常下降! "
                            "||dq||=%.4f < 阈值 %.4f (连续 %d 帧)，触发安全回退!",
                            dq_norm, effective_threshold, self.low_vel_counter,
                        )
                        self._trigger_retreat()
                else:
                    self.low_vel_counter = 0

        if self.csv_writer is not None:
            self.csv_writer.writerow(
                [
                    f"{rospy.get_time():.4f}",
                    int(self.monitoring),
                    f"{dq_norm:.5f}",
                    f"{max_abs_torque:.4f}",
                    int(self.retreat_triggered),
                    [round(float(x), 4) for x in dq],
                    [round(float(x), 4) for x in msg.effort] if msg.effort else [],
                ]
            )

    def _trigger_retreat(self):
        self.retreat_triggered = True
        self.pub_retreat.publish(Bool(data=True))

    def _on_shutdown(self):
        if self.csv_file is not None:
            self.csv_file.flush()
            self.csv_file.close()


if __name__ == "__main__":
    try:
        Z1VelocityMonitor()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
