#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
宇树 Z1 关节角速度下降与重力基线残差力矩双模安全保护节点 (v6.0.0)

v6.0.0 核心升级（基于实验室真实 z1_vel_*.csv 波形证据）：
1. 实测真机正常空载运动时 J2 关节重力力矩高达 13.46 ~ 17.52 N·m，旧版固定绝对阈值 max_joint_torque_nm=12.0
   一旦进入阶段 3 必然 100% 误报！
2. v6.0.0 引入【重力基线残差力矩保护】(enable_torque_residual_mode=true)：
   - 进入推进监测瞬间捕获当前各关节静态重力基线 tau_baseline；
   - 在无异常碰撞时以慢速 EMA (alpha=0.02) 平滑跟踪短距直线推进引起的重力姿态变化，绝不吸收碰撞突增；
   - 当任一关节残差 |tau - tau_baseline| >= max_torque_residual_nm (6.0 N·m)
     或绝对力矩超过硬件兜底红线 hard_max_joint_torque_nm (26.0 N·m) 时，毫秒级触发 /harvest/safety_retreat；
3. 保留原有的掉速检测 (||dq|| 相对基准下降) 与 CSV 全程记录（新增 tau_res_max 列）。
"""

import csv
import os
import time
from typing import Optional, Tuple

import numpy as np
import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32


class ResidualTorqueVelocityGuard:
    """纯数学监测核心（无 ROS 依赖，可在云端直接回放真实实验室 CSV 进行回归验证）。"""

    def __init__(
        self,
        min_dq_norm: float = 0.04,
        drop_ratio: float = 0.45,
        debounce_frames: int = 5,
        startup_grace_s: float = 0.45,
        enable_torque_residual_mode: bool = True,
        max_torque_residual_nm: float = 6.0,
        torque_baseline_alpha: float = 0.02,
        hard_max_joint_torque_nm: float = 26.0,
        legacy_max_joint_torque_nm: float = 12.0,
    ):
        self.min_dq_norm = float(min_dq_norm)
        self.drop_ratio = float(drop_ratio)
        self.debounce_frames = max(1, int(debounce_frames))
        self.startup_grace_s = float(startup_grace_s)
        self.enable_torque_residual_mode = bool(enable_torque_residual_mode)
        self.max_torque_residual_nm = float(max_torque_residual_nm)
        self.torque_baseline_alpha = float(np.clip(torque_baseline_alpha, 0.0, 0.2))
        self.hard_max_joint_torque_nm = float(hard_max_joint_torque_nm)
        self.legacy_max_joint_torque_nm = float(legacy_max_joint_torque_nm)

        self.monitoring = False
        self.monitor_start_ts = 0.0
        self.baseline_dq_norm: Optional[float] = None
        self.tau_baseline: Optional[np.ndarray] = None
        self.low_vel_counter = 0
        self.retreat_triggered = False

    def start_monitoring(self, now_ts: float):
        self.monitoring = True
        self.monitor_start_ts = float(now_ts)
        self.baseline_dq_norm = None
        self.tau_baseline = None
        self.low_vel_counter = 0
        self.retreat_triggered = False

    def stop_monitoring(self):
        self.monitoring = False
        self.tau_baseline = None
        self.baseline_dq_norm = None
        self.low_vel_counter = 0

    def step(
        self,
        now_ts: float,
        dq: np.ndarray,
        effort: Optional[np.ndarray],
    ) -> Tuple[bool, str, float, float, float]:
        """
        单步更新监测状态。
        返回: (should_retreat_now, reason, dq_norm, max_abs_torque, max_res_torque)
        """
        dq_norm = float(np.linalg.norm(dq))
        max_abs_torque = 0.0
        max_res_torque = 0.0

        eff = None
        if effort is not None and len(effort) > 0:
            eff = np.asarray(effort, dtype=np.float64)
            max_abs_torque = float(np.max(np.abs(eff)))

        if not self.monitoring or self.retreat_triggered:
            return False, "", dq_norm, max_abs_torque, max_res_torque

        # 1. 力矩安全保护（残差模式 vs 旧绝对模式）
        if eff is not None:
            if self.enable_torque_residual_mode:
                if self.tau_baseline is None or len(self.tau_baseline) != len(eff):
                    self.tau_baseline = eff.copy()
                residual = np.abs(eff - self.tau_baseline)
                max_res_torque = float(np.max(residual))

                if max_abs_torque >= self.hard_max_joint_torque_nm:
                    self.retreat_triggered = True
                    return (
                        True,
                        f"触发硬件绝对力矩红线! max|tau|={max_abs_torque:.2f} Nm >= {self.hard_max_joint_torque_nm:.2f} Nm",
                        dq_norm,
                        max_abs_torque,
                        max_res_torque,
                    )

                if max_res_torque >= self.max_torque_residual_nm:
                    bad_j = int(np.argmax(residual)) + 1
                    self.retreat_triggered = True
                    return (
                        True,
                        f"触发重力残差力矩碰撞保护! J{bad_j} |tau-tau0|={max_res_torque:.2f} Nm >= {self.max_torque_residual_nm:.2f} Nm",
                        dq_norm,
                        max_abs_torque,
                        max_res_torque,
                    )

                # 仅在残差明显低于阈值时缓慢更新重力基线，防止碰撞阶跃被 EMA 吞掉
                if max_res_torque < 0.6 * self.max_torque_residual_nm:
                    a = self.torque_baseline_alpha
                    self.tau_baseline = (1.0 - a) * self.tau_baseline + a * eff
            else:
                if max_abs_torque > self.legacy_max_joint_torque_nm:
                    self.retreat_triggered = True
                    return (
                        True,
                        f"触发旧绝对力矩保护! max|tau|={max_abs_torque:.2f} Nm > {self.legacy_max_joint_torque_nm:.2f} Nm",
                        dq_norm,
                        max_abs_torque,
                        max_res_torque,
                    )

        # 2. 关节角速度异常下降监测（起步宽限期内不误判）
        if self.baseline_dq_norm is None and dq_norm > self.min_dq_norm:
            self.baseline_dq_norm = dq_norm
        elif self.baseline_dq_norm is not None:
            self.baseline_dq_norm = max(self.baseline_dq_norm, dq_norm)

        in_grace = (float(now_ts) - self.monitor_start_ts) < self.startup_grace_s
        if in_grace or self.baseline_dq_norm is None:
            self.low_vel_counter = 0
        else:
            effective_threshold = max(self.min_dq_norm, self.baseline_dq_norm * self.drop_ratio)
            if dq_norm < effective_threshold:
                self.low_vel_counter += 1
                if self.low_vel_counter >= self.debounce_frames:
                    self.retreat_triggered = True
                    return (
                        True,
                        f"检测到关节角速度异常下降! ||dq||={dq_norm:.4f} < {effective_threshold:.4f} (连续 {self.low_vel_counter} 帧)",
                        dq_norm,
                        max_abs_torque,
                        max_res_torque,
                    )
            else:
                self.low_vel_counter = 0

        return False, "", dq_norm, max_abs_torque, max_res_torque


class Z1VelocityMonitor:
    def __init__(self):
        rospy.init_node("z1_velocity_monitor", anonymous=False)

        self.joint_topic = rospy.get_param("/robot/joint_states_topic", "/joint_states")
        self.record_csv = bool(rospy.get_param("/velocity_monitor/record_csv", True))
        self.csv_dir = rospy.get_param("/velocity_monitor/csv_output_dir", "/tmp/z1_velocity_logs")

        self.guard = ResidualTorqueVelocityGuard(
            min_dq_norm=float(rospy.get_param("/velocity_monitor/min_dq_norm_rad_s", 0.04)),
            drop_ratio=float(rospy.get_param("/velocity_monitor/drop_ratio_threshold", 0.45)),
            debounce_frames=int(rospy.get_param("/velocity_monitor/debounce_frames", 5)),
            startup_grace_s=float(rospy.get_param("/velocity_monitor/startup_grace_s", 0.45)),
            enable_torque_residual_mode=bool(
                rospy.get_param("/velocity_monitor/enable_torque_residual_mode", True)
            ),
            max_torque_residual_nm=float(
                rospy.get_param("/velocity_monitor/max_torque_residual_nm", 6.0)
            ),
            torque_baseline_alpha=float(
                rospy.get_param("/velocity_monitor/torque_baseline_alpha", 0.02)
            ),
            hard_max_joint_torque_nm=float(
                rospy.get_param("/velocity_monitor/hard_max_joint_torque_nm", 26.0)
            ),
            legacy_max_joint_torque_nm=float(
                rospy.get_param("/velocity_monitor/max_joint_torque_nm", 12.0)
            ),
        )

        self.csv_file = None
        self.csv_writer = None
        if self.record_csv:
            os.makedirs(self.csv_dir, exist_ok=True)
            fname = time.strftime("z1_vel_%Y%m%d_%H%M%S.csv")
            fpath = os.path.join(self.csv_dir, fname)
            self.csv_file = open(fpath, "w", newline="")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(
                [
                    "timestamp",
                    "monitoring",
                    "dq_norm",
                    "max_abs_torque",
                    "max_res_torque",
                    "retreat_triggered",
                    "dq_list",
                    "effort_list",
                ]
            )
            rospy.loginfo("[z1_velocity_monitor] 实验数据将记录至: %s", fpath)

        self.pub_retreat = rospy.Publisher("/harvest/safety_retreat", Bool, queue_size=5)
        self.pub_dq_norm = rospy.Publisher("/harvest/dq_norm", Float32, queue_size=10)

        rospy.Subscriber("/harvest/monitor_active", Bool, self._active_cb, queue_size=5)
        rospy.Subscriber(self.joint_topic, JointState, self._joint_cb, queue_size=20)
        rospy.on_shutdown(self._on_shutdown)

        rospy.loginfo(
            "[z1_velocity_monitor] v6.0.0 已启动 (topic=%s, residual_mode=%s, res_lim=%.1fNm, hard_lim=%.1fNm)",
            self.joint_topic,
            self.guard.enable_torque_residual_mode,
            self.guard.max_torque_residual_nm,
            self.guard.hard_max_joint_torque_nm,
        )

    def _active_cb(self, msg: Bool):
        if msg.data and not self.guard.monitoring:
            self.guard.start_monitoring(time.time())
            rospy.loginfo("[z1_velocity_monitor] 进入推进监测模式，已锁存重力基线并监测掉速与残差力矩...")
        elif not msg.data and self.guard.monitoring:
            self.guard.stop_monitoring()
            rospy.loginfo("[z1_velocity_monitor] 退出推进监测模式。")

    def _joint_cb(self, msg: JointState):
        if not msg.velocity:
            return
        dq = np.asarray(msg.velocity, dtype=np.float64)
        eff = np.asarray(msg.effort, dtype=np.float64) if msg.effort else None

        triggered, reason, dq_norm, max_abs_torque, max_res_torque = self.guard.step(
            time.time(), dq, eff
        )
        self.pub_dq_norm.publish(Float32(data=dq_norm))

        if triggered:
            rospy.logwarn("[z1_velocity_monitor] %s，立即发布安全回退!", reason)
            self.pub_retreat.publish(Bool(data=True))

        if self.csv_writer is not None:
            self.csv_writer.writerow(
                [
                    f"{rospy.get_time():.4f}",
                    int(self.guard.monitoring),
                    f"{dq_norm:.5f}",
                    f"{max_abs_torque:.4f}",
                    f"{max_res_torque:.4f}",
                    int(self.guard.retreat_triggered),
                    [round(float(x), 4) for x in dq],
                    [round(float(x), 4) for x in msg.effort] if msg.effort else [],
                ]
            )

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
