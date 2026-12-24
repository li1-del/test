#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
剪刀执行器 ROS 1 驱动节点（基于用户已验证的 DRV8825 USB-RS485 Modbus RTU 代码集成）

特性：
1. 完整保留原 gripper.py 的 Modbus 寄存器、波特率、行程与话题接口（/grip0, /release0, /grasp_trigger, /gripper_status）
2. 新增同步 ROS 服务 /scissor/trigger_cut (open / cut / close) 供 harvest_fsm_node 状态机调用
3. 针对相对位置模式 (0x004B=0) 增加开合状态防呆保护，避免重复松开/重复夹紧导致丝杆撞限位
4. 支持 mock_mode:=true 无硬件干跑测试；当 scan_only_mode=true 且未插剪刀串口时温和降级待机，不拖垮主启动
"""

import struct
import threading
import time

import rospy
from std_msgs.msg import Bool, String

from pepper_harvest.srv import TriggerCut, TriggerCutResponse

try:
    import serial
except ImportError:
    serial = None


class SimpleGripper:
    """DRV8825 剪刀/夹爪 Modbus RTU 控制类（沿用用户已验证寄存器与参数）"""

    def __init__(
        self,
        port="/dev/ttyUSB0",
        slave_id=1,
        baudrate=9600,
        speed_rpm=140,
        grip_distance=9.0,
        release_distance=13.0,
        wait_timeout=4.0,
    ):
        if serial is None:
            raise RuntimeError("未安装 pyserial，请先运行: pip3 install pyserial")
        self.slave_id = slave_id
        self.speed_rpm = int(speed_rpm)
        self.grip_distance = float(grip_distance)
        self.release_distance = float(release_distance)
        self.wait_timeout = float(wait_timeout)

        self.ser = serial.Serial(
            port, baudrate, bytesize=8, parity="N", stopbits=1, timeout=0.5
        )
        if not self.ser.is_open:
            raise RuntimeError(f"无法打开串口 {port}")
        rospy.loginfo("[SimpleGripper] 剪刀已连接: %s，地址 %d，波特率 %d", port, slave_id, baudrate)

        self._setup_basic_params()

    # ---------- 内部 Modbus 函数 ----------
    def _crc16(self, data: bytes) -> bytes:
        crc = 0xFFFF
        for byte in data:
            crc ^= byte
            for _ in range(8):
                if crc & 0x0001:
                    crc = (crc >> 1) ^ 0xA001
                else:
                    crc >>= 1
        return crc.to_bytes(2, "little")

    def _send(self, cmd: bytes, resp_len: int) -> bool:
        frame = cmd + self._crc16(cmd)
        self.ser.write(frame)
        time.sleep(0.04)  # 帧间隔 > 35ms
        resp = self.ser.read(resp_len)
        return len(resp) >= resp_len

    def _write_register(self, addr: int, value: int) -> bool:
        cmd = struct.pack(">BBHH", self.slave_id, 0x06, addr, value)
        return self._send(cmd, 8)

    def _write_32bit(self, low_addr: int, value: float, scale=100) -> bool:
        scaled = int(value * scale)
        low = scaled & 0xFFFF
        high = (scaled >> 16) & 0xFFFF
        cmd = struct.pack(">BBHHB", self.slave_id, 0x10, low_addr, 2, 4) + struct.pack(
            ">HH", low, high
        )
        return self._send(cmd, 8)

    def _set_coil(self, addr: int, on: bool) -> bool:
        val = 0xFF00 if on else 0x0000
        cmd = struct.pack(">BBHH", self.slave_id, 0x05, addr, val)
        return self._send(cmd, 8)

    def _setup_basic_params(self):
        # 运行速度（原代码为 140 rpm）
        self._write_register(0x0008, self.speed_rpm)
        # 相对位置模式（0=相对）
        self._write_register(0x004B, 0)

    def _wait_for_stop(self):
        time.sleep(self.wait_timeout)

    # ---------- 公开接口 ----------
    def grip(self):
        """闭合剪切"""
        self.open()
        rospy.loginfo("[SimpleGripper] 剪刀闭合剪切中 (%.1f mm)...", self.grip_distance)
        self._write_register(0x000B, 0)
        self._write_32bit(0x0009, self.grip_distance)
        self._set_coil(0x0007, True)
        self._wait_for_stop()
        rospy.loginfo("[SimpleGripper] 闭合剪切完成")
        self.close()

    def release(self):
        """张开剪刀"""
        self.open()
        rospy.loginfo("[SimpleGripper] 剪刀张开中 (%.1f mm)...", self.release_distance)
        self._write_register(0x000B, 1)
        self._write_32bit(0x0009, self.release_distance)
        self._set_coil(0x0007, True)
        self._wait_for_stop()
        rospy.loginfo("[SimpleGripper] 张开完成")
        self.close()

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()

    def open(self):
        if self.ser and not self.ser.is_open:
            self.ser.open()


class ScissorDriverNode:
    """
    兼容原有话题接口 (/grip0, /release0, /grasp_trigger, /gripper_status)
    并提供主控状态机调用的同步服务 /scissor/trigger_cut (open / cut / close)
    """

    def __init__(self):
        rospy.init_node("scissor_driver_node", anonymous=False)

        self.mock_mode = bool(rospy.get_param("~mock_mode", True))
        self.scan_only_mode = bool(rospy.get_param("/robot/scan_only_mode", True))
        port = rospy.get_param("/scissor/port", "/dev/ttyUSB0")
        slave_id = int(rospy.get_param("/scissor/slave_id", 1))
        baudrate = int(rospy.get_param("/scissor/baudrate", 9600))
        speed_rpm = int(rospy.get_param("/scissor/speed_rpm", 140))
        grip_distance = float(rospy.get_param("/scissor/grip_distance_mm", 9.0))
        release_distance = float(rospy.get_param("/scissor/release_distance_mm", 13.0))
        wait_timeout = float(rospy.get_param("/scissor/wait_timeout_s", 4.0))
        self.auto_release_after_cut = bool(rospy.get_param("/scissor/auto_release_after_cut", True))
        self.startup_release = bool(rospy.get_param("/scissor/startup_release", True))

        self.grip_topic = rospy.get_param("~grip_topic", "/grip0")
        self.release_topic = rospy.get_param("~release_topic", "/release0")
        self.grasp_trigger_topic = rospy.get_param("~grasp_trigger_topic", "/grasp_trigger")
        self.enable_grasp_trigger = bool(rospy.get_param("~enable_grasp_trigger", True))

        self.lock = threading.Lock()
        self.is_open = False  # 相对位置模式防呆标记：避免重复松开/重复夹紧撞限位

        self.gripper = None
        if not self.mock_mode:
            try:
                self.gripper = SimpleGripper(
                    port=port,
                    slave_id=slave_id,
                    baudrate=baudrate,
                    speed_rpm=speed_rpm,
                    grip_distance=grip_distance,
                    release_distance=release_distance,
                    wait_timeout=wait_timeout,
                )
            except Exception as exc:
                if self.scan_only_mode:
                    rospy.logwarn(
                        "[scissor_driver_node] 当前为 scan_only_mode，串口 %s 暂不可用 (%s)，"
                        "自动切为待机模式（不影响扇形扫描）！",
                        port, exc,
                    )
                    self.mock_mode = True
                    self.startup_release = False
                else:
                    raise

        self.status_pub = rospy.Publisher("/gripper_status", String, queue_size=10, latch=True)
        rospy.Subscriber(self.grip_topic, Bool, self._grip_cb, queue_size=1)
        rospy.Subscriber(self.release_topic, Bool, self._release_cb, queue_size=1)
        if self.enable_grasp_trigger:
            rospy.Subscriber(self.grasp_trigger_topic, Bool, self._grip_cb, queue_size=1)

        self.srv = rospy.Service("/scissor/trigger_cut", TriggerCut, self._handle_trigger)
        rospy.on_shutdown(self._shutdown)

        self._publish_status("ready")
        if self.startup_release:
            rospy.loginfo("[scissor_driver_node] 启动自动张开剪刀...")
            threading.Thread(
                target=self._execute_safe_action, args=("open", "startup_release"), daemon=True
            ).start()

        rospy.loginfo(
            "[scissor_driver_node] 就绪 (mock_mode=%s, port=%s, service=/scissor/trigger_cut)",
            self.mock_mode, port,
        )

    def _publish_status(self, status: str):
        self.status_pub.publish(String(data=status))

    def _do_grip(self):
        if self.mock_mode:
            rospy.loginfo("[scissor_driver_node][MOCK] 模拟剪刀闭合剪切...")
            time.sleep(0.4)
        else:
            self.gripper.grip()
        self.is_open = False

    def _do_release(self):
        if self.mock_mode:
            rospy.loginfo("[scissor_driver_node][MOCK] 模拟剪刀张开...")
            time.sleep(0.4)
        else:
            self.gripper.release()
        self.is_open = True

    def _execute_safe_action(self, command: str, status_tag: str = None):
        """线程安全 + 相对位置防呆执行"""
        tag = status_tag or command
        with self.lock:
            try:
                if command == "open":
                    if self.is_open:
                        msg = "剪刀已处于张开状态，跳过重复松开（防止相对位置模式撞限位）"
                        rospy.loginfo("[scissor_driver_node] %s", msg)
                        return True, msg
                    self._publish_status(tag)
                    self._do_release()
                    self._publish_status(tag + "_done")
                    return True, "剪刀张开完成"

                if command == "close":
                    if not self.is_open and tag != "grip":
                        msg = "剪刀已处于闭合状态，跳过重复闭合（防止相对位置模式撞限位）"
                        rospy.loginfo("[scissor_driver_node] %s", msg)
                        return True, msg
                    self._publish_status(tag)
                    self._do_grip()
                    self._publish_status(tag + "_done")
                    return True, "剪刀闭合完成"

                if command == "cut":
                    self._publish_status("cut")
                    if not self.is_open:
                        rospy.logwarn("[scissor_driver_node] 执行 cut 前检测到未张开，先自动张开再剪切")
                        self._do_release()
                    self._do_grip()
                    if self.auto_release_after_cut:
                        self._do_release()
                    self._publish_status("cut_done")
                    return True, "剪切完成" + ("并已自动张开复位" if self.auto_release_after_cut else "")

                return False, f"未知剪刀指令 '{command}'，仅支持 open / cut / close"
            except Exception as exc:
                rospy.logerr("[scissor_driver_node] 剪刀动作 %s 失败: %s", tag, exc)
                self._publish_status(tag + "_failed")
                return False, str(exc)

    def _handle_trigger(self, req):
        cmd = req.command.strip().lower()
        ok, msg = self._execute_safe_action(cmd)
        return TriggerCutResponse(success=ok, message=msg)

    def _grip_cb(self, msg: Bool):
        if msg.data:
            threading.Thread(
                target=self._execute_safe_action, args=("close", "grip"), daemon=True
            ).start()

    def _release_cb(self, msg: Bool):
        if msg.data:
            threading.Thread(
                target=self._execute_safe_action, args=("open", "release"), daemon=True
            ).start()

    def _shutdown(self):
        if self.gripper is not None:
            try:
                self.gripper.close()
            except Exception:
                pass


if __name__ == "__main__":
    try:
        ScissorDriverNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
