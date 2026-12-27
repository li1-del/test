#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
剪刀执行器 ROS 1 驱动节点 (v4.3: 两头通吃自动寻口 + TX/RX 诊断 + 掉电自恢复 + 强制调试指令)

v4.3 针对“日志正常但剪刀不动”与“兼容静默写驱动板”的双重加固：
1. “两头通吃”自动寻口 (auto_detect_port=true)：
   - 依次探测配置端口与系统所有 /dev/ttyUSB*，每次发送均打印完整 TX/RX 十六进制字节；
   - 若某端口返回合法 Modbus 应答（长度+站号+CRC16全对），立刻锁定为严格应答模式 (verified)，
     后续动作中若突然掉线/断电立刻报红并返回 success=False；
   - 若端口可打开但驱动板返回 0 字节或非标准帧，不再粗暴拦死，而是打印醒目黄字警告（含 TX/RX），
     自动降级为兼容直发模式 (unverified_silent) 并继续下发指令：
       * 若硬件本身是“静默写驱动板”，剪刀照样正常动作；
       * 若是没开动力电/A,B线反接，一眼就能从 RX=空(0字节) 看出物理问题！
2. 串口防丢首字节 & 防中途断电丢配置：
   - 打开/重开串口后增加 0.05s 稳定延时（防 CH340/FT232 丢首字节），写入后 flush 再等待 0.05s；
   - 每次 grip/release 前自动补发速度 (0x0008) 与相对模式 (0x004B)，防止中途开关动力电丢失参数。
3. 实验室便捷调试与自愈：
   - 支持私有参数 ~port / ~slave_id / ~baudrate 临时覆盖 YAML，单独 rosrun 时自动兜底加载 robot_params.yaml；
   - /scissor/trigger_cut 除防呆的 open/close/cut 外，新增 force_open / force_close 跳过 is_open 软限位；
   - 启动时若未插线导致离线，插线开电后再次调用服务会自动尝试重连一次。
"""

import glob
import os
import struct
import threading
import time

import rospy
import yaml
from std_msgs.msg import Bool, String

from pepper_harvest.srv import TriggerCut, TriggerCutResponse

try:
    import serial
except ImportError:
    serial = None


class SimpleGripper:
    """DRV8825 剪刀/夹爪 Modbus RTU 控制类（两头通吃：严格应答优先 + 兼容静默直发）"""

    OPEN_SETTLE_S = 0.05   # CH340/FT232 打开串口后的稳定延时，避免首字节丢失
    FRAME_GAP_S = 0.05     # Modbus RTU 帧间隔 (> 35 ms)

    def __init__(
        self,
        port="/dev/ttyUSB0",
        slave_id=1,
        baudrate=9600,
        speed_rpm=140,
        grip_distance=9.0,
        release_distance=13.0,
        wait_timeout=4.0,
        auto_detect_port=True,
    ):
        if serial is None:
            raise RuntimeError("未安装 pyserial，请先运行: pip3 install pyserial")
        self.slave_id = int(slave_id)
        self.baudrate = int(baudrate)
        self.speed_rpm = int(speed_rpm)
        self.grip_distance = float(grip_distance)
        self.release_distance = float(release_distance)
        self.wait_timeout = float(wait_timeout)
        self.ser = None
        self.port = None
        # "verified" = 已确认标准 Modbus 应答；"unverified_silent" = 可打开串口但无标准应答（兼容直发）
        self.ack_mode = "unverified_silent"

        # 构造候选串口列表：优先配置端口，再自动追加系统里其他 /dev/ttyUSB*
        candidates = []
        if port and str(port).lower() != "auto":
            candidates.append(str(port))
        if auto_detect_port or str(port).lower() == "auto":
            for dev in sorted(glob.glob("/dev/ttyUSB*")):
                if dev not in candidates:
                    candidates.append(dev)

        if not candidates:
            raise RuntimeError(
                "未发现任何 /dev/ttyUSB* 串口设备！请检查 USB-RS485 转接线是否插紧。"
            )

        probe_logs = []
        partial_rx_candidates = []  # (dev, rx_hex)
        silent_candidates = []      # dev
        permission_denied_devs = []

        for dev in candidates:
            try:
                ser = serial.Serial(
                    dev, self.baudrate, bytesize=8, parity="N", stopbits=1, timeout=0.5
                )
            except Exception as exc:
                err_str = str(exc)
                if "Permission denied" in err_str or "Errno 13" in err_str:
                    permission_denied_devs.append(dev)
                probe_logs.append(f"{dev}: 无法打开({exc})")
                continue

            time.sleep(self.OPEN_SETTLE_S)
            self.ser = ser
            self.port = dev

            ok_speed, tx1, rx1 = self._write_register(0x0008, self.speed_rpm)
            ok_mode, tx2, rx2 = self._write_register(0x004B, 0)

            if ok_speed and ok_mode:
                self.ack_mode = "verified"
                rospy.loginfo(
                    "[SimpleGripper] 剪刀 Modbus 严格握手成功！锁定串口: %s "
                    "(地址=%d, 波特率=%d, 速度=%drpm, RX1=%s, RX2=%s)",
                    self.port, self.slave_id, self.baudrate, self.speed_rpm, rx1, rx2,
                )
                return

            has_any_rx = (rx1 != "空") or (rx2 != "空")
            if has_any_rx:
                partial_rx_candidates.append((dev, f"TX1={tx1} RX1={rx1}; TX2={tx2} RX2={rx2}"))
                probe_logs.append(f"{dev}: 收到非标准回包(TX1={tx1}, RX1={rx1})")
            else:
                silent_candidates.append(dev)
                probe_logs.append(f"{dev}: 串口可打开但无回复(TX1={tx1}, RX1=空)")

            try:
                ser.close()
            except Exception:
                pass
            self.ser = None
            self.port = None

        # 没有端口通过严格握手，但存在可打开的串口 -> 降级为兼容直发模式（两头通吃）
        fallback_dev = None
        fallback_note = ""
        if partial_rx_candidates:
            fallback_dev, fallback_note = partial_rx_candidates[0]
        elif silent_candidates:
            # 若配置端口在可打开列表里则优先用配置端口，否则选第一个可用口
            fallback_dev = port if port in silent_candidates else silent_candidates[0]
            fallback_note = "全部探测口均无应答字节 (RX=空)"

        if fallback_dev is not None:
            ser = serial.Serial(
                fallback_dev, self.baudrate, bytesize=8, parity="N", stopbits=1, timeout=0.5
            )
            time.sleep(self.OPEN_SETTLE_S)
            self.ser = ser
            self.port = fallback_dev
            self.ack_mode = "unverified_silent"
            rospy.logwarn(
                "[SimpleGripper] 未收到标准 Modbus 应答 [%s]，已降级为【兼容直发模式】并绑定 %s！\n"
                "  -> 探测详情: %s\n"
                "  -> 说明: 如果你的驱动板本来就是“静默写”型号，剪刀依然会正常动作；\n"
                "           如果剪刀仍无反应，请优先查 ① 12V/24V 动力电源开关；② RS485 A/B 线是否松动或反接；"
                "③ 若有多个 /dev/ttyUSB*，可用 _port:=/dev/ttyUSB1 手动指定。",
                fallback_note, self.port, " | ".join(probe_logs),
            )
            return

        # 所有候选端口连打开都失败（无权限或设备不存在）
        perm_tip = ""
        if permission_denied_devs:
            perm_tip = " 检测到权限不足，请立刻执行: sudo chmod 666 /dev/ttyUSB* !"
        raise RuntimeError(
            f"无法打开任何剪刀串口 [{'；'.join(probe_logs)}]。{perm_tip}"
        )

    # ---------- 内部 Modbus 函数（带 TX/RX 诊断与 CRC 校验） ----------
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

    def _send(self, cmd: bytes, resp_len: int):
        """发送 Modbus RTU 帧并返回 (is_valid_ack, tx_hex, rx_hex)"""
        frame = cmd + self._crc16(cmd)
        tx_hex = frame.hex()
        if self.ser is None or not self.ser.is_open:
            return False, tx_hex, "串口未打开"
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass
        self.ser.write(frame)
        try:
            self.ser.flush()
        except Exception:
            pass
        time.sleep(self.FRAME_GAP_S)
        resp = self.ser.read(resp_len)
        rx_hex = resp.hex() if resp else "空"

        if len(resp) < resp_len:
            return False, tx_hex, rx_hex
        if resp[0] != self.slave_id:
            rospy.logwarn(
                "[SimpleGripper] 应答站号不匹配 (port=%s, 期望=%d, 收到=%d, TX=%s, RX=%s)",
                self.port, self.slave_id, resp[0], tx_hex, rx_hex,
            )
            return False, tx_hex, rx_hex
        if self._crc16(resp[:-2]) != resp[-2:]:
            rospy.logwarn(
                "[SimpleGripper] 应答 CRC 校验失败 (port=%s, TX=%s, RX=%s)",
                self.port, tx_hex, rx_hex,
            )
            return False, tx_hex, rx_hex
        return True, tx_hex, rx_hex

    def _write_register(self, addr: int, value: int):
        cmd = struct.pack(">BBHH", self.slave_id, 0x06, addr, value)
        return self._send(cmd, 8)

    def _write_32bit(self, low_addr: int, value: float, scale=100):
        scaled = int(round(value * scale))
        low = scaled & 0xFFFF
        high = (scaled >> 16) & 0xFFFF
        cmd = struct.pack(">BBHHB", self.slave_id, 0x10, low_addr, 2, 4) + struct.pack(
            ">HH", low, high
        )
        return self._send(cmd, 8)

    def _set_coil(self, addr: int, on: bool):
        val = 0xFF00 if on else 0x0000
        cmd = struct.pack(">BBHH", self.slave_id, 0x05, addr, val)
        return self._send(cmd, 8)

    def _wait_for_stop(self):
        time.sleep(self.wait_timeout)

    def _check_step(self, result, step_name: str) -> bool:
        """
        严格模式下若丢应答立刻抛错；兼容直发模式下打印 TX/RX 警告但放行指令；
        若兼容直发模式下突然收到合法应答，自动升级为严格模式。
        """
        ok, tx_hex, rx_hex = result
        if ok:
            if self.ack_mode != "verified":
                self.ack_mode = "verified"
                rospy.loginfo(
                    "[SimpleGripper] 收到合法 Modbus 应答 (RX=%s)，已自动升级为严格应答模式！",
                    rx_hex,
                )
            return True

        if self.ack_mode == "verified":
            raise RuntimeError(
                f"剪刀执行【{step_name}】时丢失 Modbus 应答 "
                f"(port={self.port}, TX={tx_hex}, RX={rx_hex})，"
                "请检查动力电源是否断开或 RS485 接线是否松动！"
            )

        rospy.logwarn(
            "[SimpleGripper][兼容直发] 【%s】未收到标准应答 (port=%s, TX=%s, RX=%s)，继续发送后续帧...",
            step_name, self.port, tx_hex, rx_hex,
        )
        return False

    def _ensure_basic_params(self) -> bool:
        """每次动作前补发速度与相对位置模式，防止中途开关 12V/24V 电源导致驱动板丢配置"""
        ok1 = self._check_step(self._write_register(0x0008, self.speed_rpm), "配置速度")
        ok2 = self._check_step(self._write_register(0x004B, 0), "配置相对模式")
        return ok1 and ok2

    # ---------- 公开接口 ----------
    def grip(self) -> bool:
        """闭合剪切；返回 True 表示全部收到标准应答，False 表示兼容直发（未收到应答）"""
        self.open()
        try:
            rospy.loginfo(
                "[SimpleGripper] 剪刀闭合剪切中 (%.1f mm, port=%s, mode=%s)...",
                self.grip_distance, self.port, self.ack_mode,
            )
            ack_ok = self._ensure_basic_params()
            ack_ok &= self._check_step(self._write_register(0x000B, 0), "设置闭合方向")
            ack_ok &= self._check_step(self._write_32bit(0x0009, self.grip_distance), "设置闭合行程")
            ack_ok &= self._check_step(self._set_coil(0x0007, True), "触发闭合线圈")
            self._wait_for_stop()
            if ack_ok:
                rospy.loginfo("[SimpleGripper] 闭合剪切完成（Modbus 全部应答确认）")
            else:
                rospy.logwarn(
                    "[SimpleGripper] 闭合指令已按兼容直发模式发完（未收到驱动板应答，请肉眼确认剪刀是否闭合）"
                )
            return ack_ok
        finally:
            self.close()

    def release(self) -> bool:
        """张开剪刀；返回 True 表示全部收到标准应答，False 表示兼容直发（未收到应答）"""
        self.open()
        try:
            rospy.loginfo(
                "[SimpleGripper] 剪刀张开中 (%.1f mm, port=%s, mode=%s)...",
                self.release_distance, self.port, self.ack_mode,
            )
            ack_ok = self._ensure_basic_params()
            ack_ok &= self._check_step(self._write_register(0x000B, 1), "设置张开方向")
            ack_ok &= self._check_step(self._write_32bit(0x0009, self.release_distance), "设置张开行程")
            ack_ok &= self._check_step(self._set_coil(0x0007, True), "触发张开线圈")
            self._wait_for_stop()
            if ack_ok:
                rospy.loginfo("[SimpleGripper] 张开完成（Modbus 全部应答确认）")
            else:
                rospy.logwarn(
                    "[SimpleGripper] 张开指令已按兼容直发模式发完（未收到驱动板应答，请肉眼确认剪刀是否张开）"
                )
            return ack_ok
        finally:
            self.close()

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()

    def open(self):
        if self.ser and not self.ser.is_open:
            self.ser.open()
            time.sleep(self.OPEN_SETTLE_S)


class ScissorDriverNode:
    """
    兼容原有话题接口 (/grip0, /release0, /grasp_trigger, /gripper_status)
    并提供主控状态机调用的同步服务 /scissor/trigger_cut:
      - open / close / cut (带相对位置防呆)
      - force_open / force_close (跳过 is_open 软限位，供实验室手动测试与复位)
    """

    def __init__(self):
        rospy.init_node("scissor_driver_node", anonymous=False)
        self._ensure_yaml_params_loaded()

        self.mock_mode = bool(rospy.get_param("~mock_mode", True))
        self.scan_only_mode = bool(rospy.get_param("/robot/scan_only_mode", True))

        # 支持通过 rosrun _port:=/dev/ttyUSB1 临时覆盖 YAML 配置
        self.cfg_port = rospy.get_param("~port", rospy.get_param("/scissor/port", "/dev/ttyUSB0"))
        self.cfg_auto_detect = bool(
            rospy.get_param("~auto_detect_port", rospy.get_param("/scissor/auto_detect_port", True))
        )
        self.cfg_slave_id = int(rospy.get_param("~slave_id", rospy.get_param("/scissor/slave_id", 1)))
        self.cfg_baudrate = int(rospy.get_param("~baudrate", rospy.get_param("/scissor/baudrate", 9600)))
        self.cfg_speed_rpm = int(rospy.get_param("/scissor/speed_rpm", 140))
        self.cfg_grip_distance = float(rospy.get_param("/scissor/grip_distance_mm", 9.0))
        self.cfg_release_distance = float(rospy.get_param("/scissor/release_distance_mm", 13.0))
        self.cfg_wait_timeout = float(rospy.get_param("/scissor/wait_timeout_s", 4.0))
        self.auto_release_after_cut = bool(rospy.get_param("/scissor/auto_release_after_cut", True))
        self.startup_release = bool(rospy.get_param("/scissor/startup_release", True))

        self.grip_topic = rospy.get_param("~grip_topic", "/grip0")
        self.release_topic = rospy.get_param("~release_topic", "/release0")
        self.grasp_trigger_topic = rospy.get_param("~grasp_trigger_topic", "/grasp_trigger")
        self.enable_grasp_trigger = bool(rospy.get_param("~enable_grasp_trigger", True))

        self.lock = threading.Lock()
        self.is_open = False  # 相对位置模式防呆标记：避免自动流程重复松开/重复夹紧撞限位
        self.hardware_offline_reason = None
        self.gripper = None

        if not self.mock_mode:
            self._init_hardware(allow_raise=not self.scan_only_mode)

        self.status_pub = rospy.Publisher("/gripper_status", String, queue_size=10, latch=True)
        rospy.Subscriber(self.grip_topic, Bool, self._grip_cb, queue_size=1)
        rospy.Subscriber(self.release_topic, Bool, self._release_cb, queue_size=1)
        if self.enable_grasp_trigger:
            rospy.Subscriber(self.grasp_trigger_topic, Bool, self._grip_cb, queue_size=1)

        self.srv = rospy.Service("/scissor/trigger_cut", TriggerCut, self._handle_trigger)
        rospy.on_shutdown(self._shutdown)

        if self.hardware_offline_reason is not None:
            self._publish_status("offline")
        else:
            mode_status = "ready"
            if self.gripper is not None and self.gripper.ack_mode != "verified":
                mode_status = "ready_unverified_silent"
            self._publish_status(mode_status)
            if self.startup_release:
                rospy.loginfo("[scissor_driver_node] 启动自动张开剪刀...")
                threading.Thread(
                    target=self._execute_safe_action, args=("open", "startup_release"), daemon=True
                ).start()

        active_port = self.gripper.port if self.gripper is not None else f"{self.cfg_port}(离线/模拟)"
        ack_mode = self.gripper.ack_mode if self.gripper is not None else ("mock" if self.mock_mode else "offline")
        rospy.loginfo(
            "[scissor_driver_node] v4.3 就绪 (mock_mode=%s, ack_mode=%s, port=%s, service=/scissor/trigger_cut)",
            self.mock_mode, ack_mode, active_port,
        )

    def _ensure_yaml_params_loaded(self):
        """单独 rosrun scissor_driver_node.py 时自动兜底读取 robot_params.yaml 中的 /scissor 配置"""
        if rospy.has_param("/scissor/port"):
            return
        pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        fpath = os.path.join(pkg_dir, "config", "robot_params.yaml")
        if os.path.isfile(fpath):
            try:
                with open(fpath, "r", encoding="utf-8") as fh:
                    data = yaml.safe_load(fh) or {}
                if "scissor" in data and not rospy.has_param("/scissor"):
                    rospy.set_param("/scissor", data["scissor"])
                    rospy.loginfo("[scissor_driver_node] 已自动兜底加载 %s 中的 /scissor 参数。", fpath)
                if "robot" in data and not rospy.has_param("/robot/scan_only_mode"):
                    if "scan_only_mode" in data["robot"]:
                        rospy.set_param("/robot/scan_only_mode", data["robot"]["scan_only_mode"])
            except Exception as exc:
                rospy.logwarn("[scissor_driver_node] 自动加载 YAML 失败，将使用默认参数: %s", exc)

    def _init_hardware(self, allow_raise: bool = False) -> bool:
        """初始化/重连剪刀串口硬件"""
        try:
            self.gripper = SimpleGripper(
                port=self.cfg_port,
                slave_id=self.cfg_slave_id,
                baudrate=self.cfg_baudrate,
                speed_rpm=self.cfg_speed_rpm,
                grip_distance=self.cfg_grip_distance,
                release_distance=self.cfg_release_distance,
                wait_timeout=self.cfg_wait_timeout,
                auto_detect_port=self.cfg_auto_detect,
            )
            self.hardware_offline_reason = None
            return True
        except Exception as exc:
            self.gripper = None
            self.hardware_offline_reason = str(exc)
            if allow_raise:
                raise
            rospy.logerr(
                "[scissor_driver_node] 剪刀硬件未就绪：%s\n"
                "  -> 当前处于待机保护（不阻塞扇形扫描）；插好线/赋权后再次调用服务会自动重试连接。",
                exc,
            )
            self.startup_release = False
            return False

    def _publish_status(self, status: str):
        self.status_pub.publish(String(data=status))

    def _do_grip(self) -> bool:
        if self.mock_mode:
            rospy.loginfo("[scissor_driver_node][MOCK] 模拟剪刀闭合剪切（真机未动）...")
            time.sleep(0.4)
            self.is_open = False
            return True
        if self.gripper is None:
            raise RuntimeError(self.hardware_offline_reason or "剪刀硬件离线")
        ack_ok = self.gripper.grip()
        self.is_open = False
        return ack_ok

    def _do_release(self) -> bool:
        if self.mock_mode:
            rospy.loginfo("[scissor_driver_node][MOCK] 模拟剪刀张开（真机未动）...")
            time.sleep(0.4)
            self.is_open = True
            return True
        if self.gripper is None:
            raise RuntimeError(self.hardware_offline_reason or "剪刀硬件离线")
        ack_ok = self.gripper.release()
        self.is_open = True
        return ack_ok

    def _format_ack_suffix(self, ack_ok: bool) -> str:
        if self.mock_mode:
            return "（MOCK模拟）"
        if ack_ok:
            return "（Modbus应答已确认）"
        return "（兼容直发模式，未收到应答，请肉眼确认剪刀是否动作）"

    def _execute_safe_action(self, command: str, status_tag: str = None):
        """线程安全 + 相对位置防呆（支持 force_open/force_close）+ 离线自动重连"""
        tag = status_tag or command
        with self.lock:
            if not self.mock_mode and self.gripper is None:
                rospy.loginfo("[scissor_driver_node] 剪刀此前离线，正在自动尝试重新探测串口...")
                if not self._init_hardware(allow_raise=False):
                    msg = f"剪刀硬件离线，拒绝假装执行：{self.hardware_offline_reason}"
                    rospy.logerr("[scissor_driver_node] %s", msg)
                    self._publish_status(tag + "_offline")
                    return False, msg

            try:
                if command in ("open", "force_open"):
                    if command == "open" and self.is_open:
                        msg = (
                            "剪刀已处于张开状态，跳过重复松开（防止相对位置模式撞限位；"
                            "如需手动强制张开请发 command: 'force_open'）"
                        )
                        rospy.loginfo("[scissor_driver_node] %s", msg)
                        return True, msg
                    self._publish_status(tag)
                    ack_ok = self._do_release()
                    self._publish_status(tag + "_done")
                    return True, "剪刀张开完成" + self._format_ack_suffix(ack_ok)

                if command in ("close", "force_close"):
                    if command == "close" and not self.is_open and tag != "grip":
                        msg = (
                            "剪刀已处于闭合状态，跳过重复闭合（防止相对位置模式撞限位；"
                            "如需手动强制闭合请发 command: 'force_close'）"
                        )
                        rospy.loginfo("[scissor_driver_node] %s", msg)
                        return True, msg
                    self._publish_status(tag)
                    ack_ok = self._do_grip()
                    self._publish_status(tag + "_done")
                    return True, "剪刀闭合完成" + self._format_ack_suffix(ack_ok)

                if command == "cut":
                    self._publish_status("cut")
                    ack_ok = True
                    if not self.is_open:
                        rospy.logwarn("[scissor_driver_node] 执行 cut 前检测到未张开，先自动张开再剪切")
                        ack_ok &= self._do_release()
                    ack_ok &= self._do_grip()
                    if self.auto_release_after_cut:
                        ack_ok &= self._do_release()
                    self._publish_status("cut_done")
                    base_msg = "剪切完成" + ("并已自动张开复位" if self.auto_release_after_cut else "")
                    return True, base_msg + self._format_ack_suffix(ack_ok)

                return (
                    False,
                    f"未知剪刀指令 '{command}'，支持: open / close / cut / force_open / force_close",
                )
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
