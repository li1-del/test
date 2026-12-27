#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
剪刀执行器 ROS 1 驱动节点 (v4.4: 长连接串口防毛刺 + Modbus 工业级退避重试 + 换向缓冲 + 断线自愈)

v4.4 针对实验室真机“张开->闭合成功，紧接着 64ms 后再张开必丢配置速度应答”根治方案：
1. 【根除反复 close/open 串口导致的 RS485 总线毛刺】：
   旧版 v4.3 每次 grip()/release() 结束都强制 ser.close()，在 cut 连续动作中导致 64ms 内关口又重开，
   触发 CH340/FT232 DTR/RTS 电平抖动并污染驱动板 Modbus 接收状态机（同时解释了启动首帧 RX1=空）。
   v4.4 改为【长连接常开串口】+ 上电开口稳定延时 0.25s，仅在节点退出或彻底超时自愈时才重开串口！
2. 【工业级 Modbus RTU 退避重试 + 单次重开自愈】：
   取消“单帧 RX=空 立刻熔断”的脆弱设计；每条 Modbus 指令默认最多重试 3 次（每次间隔 0.20s/0.40s 并清缓冲）；
   若严格模式下 3 次均失败，再自动执行 1 次受控串口重开自愈 + 终极重试，全部失败才报红拦截。
3. 【增加剪切->张开换向缓冲延时 (cut_reopen_delay_s=0.45s)】：
   闭合剪切刚结束瞬间给步进电机退磁与驱动板供电/状态机留出稳定窗口，再下发张开指令。
4. 【支持 _ack_mode:=auto|strict|silent 与可读 ASCII 前缀】：
   支持实验室命令行一键指定应答模式；服务返回 message 带 OK:/ERR_ 前缀，解决 ROS 1 终端中文 \\uXXXX 转义难读问题。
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
    """DRV8825 剪刀/夹爪 Modbus RTU 控制类（长连接串口 + 工业退避重试 + 断线自愈）"""

    OPEN_SETTLE_S = 0.25   # CH340/FT232 打开串口后的稳定延时（消除 DTR/RTS 上电毛刺）
    FRAME_GAP_S = 0.06     # Modbus RTU 帧间隔 (> 35 ms)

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
        max_retries=3,
        retry_backoff_s=0.20,
        ack_mode_policy="auto",
    ):
        if serial is None:
            raise RuntimeError("未安装 pyserial，请先运行: pip3 install pyserial")
        self.slave_id = int(slave_id)
        self.baudrate = int(baudrate)
        self.speed_rpm = int(speed_rpm)
        self.grip_distance = float(grip_distance)
        self.release_distance = float(release_distance)
        self.wait_timeout = float(wait_timeout)
        self.max_retries = max(1, int(max_retries))
        self.retry_backoff_s = max(0.05, float(retry_backoff_s))
        self.ack_mode_policy = str(ack_mode_policy).strip().lower()
        if self.ack_mode_policy not in ("auto", "strict", "silent"):
            self.ack_mode_policy = "auto"

        self.ser = None
        self.port = None
        self.ack_mode = "unverified_silent"

        candidates = []
        if port and str(port).lower() != "auto":
            candidates.append(str(port))
        if auto_detect_port or str(port).lower() == "auto":
            for dev in sorted(glob.glob("/dev/ttyUSB*")):
                if dev not in candidates:
                    candidates.append(dev)

        if not candidates:
            raise RuntimeError(
                "ERR_NO_USB_PORT: 未发现任何 /dev/ttyUSB* 串口设备！请检查 USB-RS485 转接线是否插紧。"
            )

        probe_logs = []
        partial_rx_candidates = []
        silent_candidates = []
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
            try:
                ser.reset_input_buffer()
                ser.reset_output_buffer()
            except Exception:
                pass
            self.ser = ser
            self.port = dev

            # 启动探测允许最多 2 次尝试，彻底消除刚开串口首帧毛刺导致的假降级
            ok_speed, tx1, rx1, att1 = self._write_register(0x0008, self.speed_rpm, retries=2)
            ok_mode, tx2, rx2, att2 = self._write_register(0x004B, 0, retries=2)

            if ok_speed and ok_mode:
                self.ack_mode = "unverified_silent" if self.ack_mode_policy == "silent" else "verified"
                rospy.loginfo(
                    "[SimpleGripper] 剪刀 Modbus 握手成功！常开锁定串口: %s "
                    "(地址=%d, 波特率=%d, 速度=%drpm, ack_mode=%s, RX1=%s[%d次], RX2=%s[%d次])",
                    self.port, self.slave_id, self.baudrate, self.speed_rpm,
                    self.ack_mode, rx1, att1, rx2, att2,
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

        if self.ack_mode_policy == "strict":
            raise RuntimeError(
                f"ERR_MODBUS_HANDSHAKE: 严格模式握手失败 [{'；'.join(probe_logs)}]。"
                "请检查动力电源与 RS485 A/B 线。"
            )

        fallback_dev = None
        fallback_note = ""
        if partial_rx_candidates:
            fallback_dev, fallback_note = partial_rx_candidates[0]
        elif silent_candidates:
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
                "[SimpleGripper] 未收到标准 Modbus 应答 [%s]，已降级为【兼容直发模式】并常开绑定 %s！\n"
                "  -> 探测详情: %s\n"
                "  -> 说明: 如为静默写型号剪刀仍会动作；若无反应请查动力电源与 RS485 A/B 线。",
                fallback_note, self.port, " | ".join(probe_logs),
            )
            return

        perm_tip = ""
        if permission_denied_devs:
            perm_tip = " 检测到权限不足，建议永久加入串口组: sudo usermod -aG dialout $USER (重启生效；临时验证可用 chmod 666 /dev/ttyUSB*)"
        raise RuntimeError(
            f"ERR_SERIAL_OPEN: 无法打开任何剪刀串口 [{'；'.join(probe_logs)}]。{perm_tip}"
        )

    # ---------- 内部 Modbus 函数（长连接 + 退避重试 + CRC 校验） ----------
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

    def _ensure_open(self):
        if self.ser is None:
            raise RuntimeError("ERR_SERIAL_NONE: 串口对象未初始化")
        if not self.ser.is_open:
            self.ser.open()
            time.sleep(self.OPEN_SETTLE_S)

    def _reopen_port_once(self) -> bool:
        """极端情况下的单次受控串口重开自愈"""
        if self.ser is None:
            return False
        rospy.logwarn(
            "[SimpleGripper] 连续 %d 次 Modbus 应答超时，正在执行单次串口重开自愈 (%s)...",
            self.max_retries, self.port,
        )
        try:
            if self.ser.is_open:
                self.ser.close()
        except Exception:
            pass
        time.sleep(self.OPEN_SETTLE_S)
        try:
            self.ser.open()
            time.sleep(self.OPEN_SETTLE_S)
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            return True
        except Exception as exc:
            rospy.logerr("[SimpleGripper] 串口重开自愈失败: %s", exc)
            return False

    def _send_once(self, frame: bytes, resp_len: int):
        tx_hex = frame.hex()
        try:
            self._ensure_open()
            self.ser.reset_input_buffer()
            self.ser.write(frame)
            self.ser.flush()
            time.sleep(self.FRAME_GAP_S)
            resp = self.ser.read(resp_len)
        except Exception as exc:
            return False, tx_hex, f"串口异常:{exc}"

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

    def _send(self, cmd: bytes, resp_len: int, retries=None, step_name: str = ""):
        """发送 Modbus RTU 帧（带退避重试 + 严格模式单次重开自愈）"""
        frame = cmd + self._crc16(cmd)
        n_tries = self.max_retries if retries is None else max(1, int(retries))
        last_tx, last_rx = frame.hex(), "空"

        for attempt in range(1, n_tries + 1):
            ok, tx_hex, rx_hex = self._send_once(frame, resp_len)
            last_tx, last_rx = tx_hex, rx_hex
            if ok:
                if attempt > 1 and step_name:
                    rospy.loginfo(
                        "[SimpleGripper] 【%s】第 %d 次重试成功恢复应答 (RX=%s)",
                        step_name, attempt, rx_hex,
                    )
                return True, tx_hex, rx_hex, attempt
            if attempt < n_tries:
                backoff = self.retry_backoff_s * attempt
                if step_name:
                    rospy.logwarn(
                        "[SimpleGripper] 【%s】第 %d/%d 次未收到应答 (TX=%s, RX=%s)，等待 %.2fs 后重试...",
                        step_name, attempt, n_tries, tx_hex, rx_hex, backoff,
                    )
                time.sleep(backoff)

        # 若为严格模式且处于动作阶段（step_name 非空），尝试 1 次受控重开串口自愈
        if self.ack_mode == "verified" and step_name:
            if self._reopen_port_once():
                ok, tx_hex, rx_hex = self._send_once(frame, resp_len)
                last_tx, last_rx = tx_hex, rx_hex
                if ok:
                    rospy.loginfo(
                        "[SimpleGripper] 【%s】串口重开自愈成功恢复应答 (RX=%s)",
                        step_name, rx_hex,
                    )
                    return True, tx_hex, rx_hex, n_tries + 1

        return False, last_tx, last_rx, n_tries

    def _write_register(self, addr: int, value: int, retries=None, step_name: str = ""):
        cmd = struct.pack(">BBHH", self.slave_id, 0x06, addr, value)
        return self._send(cmd, 8, retries=retries, step_name=step_name)

    def _write_32bit(self, low_addr: int, value: float, scale=100, retries=None, step_name: str = ""):
        scaled = int(round(value * scale))
        low = scaled & 0xFFFF
        high = (scaled >> 16) & 0xFFFF
        cmd = struct.pack(">BBHHB", self.slave_id, 0x10, low_addr, 2, 4) + struct.pack(
            ">HH", low, high
        )
        return self._send(cmd, 8, retries=retries, step_name=step_name)

    def _set_coil(self, addr: int, on: bool, retries=None, step_name: str = ""):
        val = 0xFF00 if on else 0x0000
        cmd = struct.pack(">BBHH", self.slave_id, 0x05, addr, val)
        return self._send(cmd, 8, retries=retries, step_name=step_name)

    def _wait_for_stop(self):
        time.sleep(self.wait_timeout)

    def _check_step(self, result, step_name: str) -> bool:
        ok, tx_hex, rx_hex, attempts = result
        if ok:
            if self.ack_mode != "verified" and self.ack_mode_policy != "silent":
                self.ack_mode = "verified"
                rospy.loginfo(
                    "[SimpleGripper] 收到合法 Modbus 应答 (RX=%s)，已自动升级为严格应答模式！",
                    rx_hex,
                )
            return True

        if self.ack_mode == "verified":
            raise RuntimeError(
                f"ERR_MODBUS_NO_ACK: 剪刀执行【{step_name}】经 {attempts} 次重试及重开自愈后仍丢失 Modbus 应答 "
                f"(port={self.port}, TX={tx_hex}, RX={rx_hex})，"
                "请检查动力电源电压跌落或 RS485 接线！"
            )

        rospy.logwarn(
            "[SimpleGripper][兼容直发] 【%s】未收到标准应答 (port=%s, TX=%s, RX=%s)，继续发送后续帧...",
            step_name, self.port, tx_hex, rx_hex,
        )
        return False

    def _ensure_basic_params(self) -> bool:
        """动作前确认速度与相对位置模式（带自动重试，防中途断电丢参数）"""
        ok1 = self._check_step(
            self._write_register(0x0008, self.speed_rpm, step_name="配置速度"), "配置速度"
        )
        ok2 = self._check_step(
            self._write_register(0x004B, 0, step_name="配置相对模式"), "配置相对模式"
        )
        return ok1 and ok2

    # ---------- 公开接口（长连接，不再每次动作 close/open！） ----------
    def grip(self) -> bool:
        """闭合剪切；返回 True 表示全部收到标准应答，False 表示兼容直发"""
        self._ensure_open()
        rospy.loginfo(
            "[SimpleGripper] 剪刀闭合剪切中 (%.1f mm, port=%s, mode=%s)...",
            self.grip_distance, self.port, self.ack_mode,
        )
        ack_ok = self._ensure_basic_params()
        ack_ok &= self._check_step(
            self._write_register(0x000B, 0, step_name="设置闭合方向"), "设置闭合方向"
        )
        ack_ok &= self._check_step(
            self._write_32bit(0x0009, self.grip_distance, step_name="设置闭合行程"), "设置闭合行程"
        )
        ack_ok &= self._check_step(
            self._set_coil(0x0007, True, step_name="触发闭合线圈"), "触发闭合线圈"
        )
        self._wait_for_stop()
        if ack_ok:
            rospy.loginfo("[SimpleGripper] 闭合剪切完成（Modbus 全部应答确认）")
        else:
            rospy.logwarn(
                "[SimpleGripper] 闭合指令已按兼容直发模式发完（未收到驱动板应答，请肉眼确认剪刀是否闭合）"
            )
        return ack_ok

    def release(self) -> bool:
        """张开剪刀；返回 True 表示全部收到标准应答，False 表示兼容直发"""
        self._ensure_open()
        rospy.loginfo(
            "[SimpleGripper] 剪刀张开中 (%.1f mm, port=%s, mode=%s)...",
            self.release_distance, self.port, self.ack_mode,
        )
        ack_ok = self._ensure_basic_params()
        ack_ok &= self._check_step(
            self._write_register(0x000B, 1, step_name="设置张开方向"), "设置张开方向"
        )
        ack_ok &= self._check_step(
            self._write_32bit(0x0009, self.release_distance, step_name="设置张开行程"), "设置张开行程"
        )
        ack_ok &= self._check_step(
            self._set_coil(0x0007, True, step_name="触发张开线圈"), "触发张开线圈"
        )
        self._wait_for_stop()
        if ack_ok:
            rospy.loginfo("[SimpleGripper] 张开完成（Modbus 全部应答确认）")
        else:
            rospy.logwarn(
                "[SimpleGripper] 张开指令已按兼容直发模式发完（未收到驱动板应答，请肉眼确认剪刀是否张开）"
            )
        return ack_ok

    def close(self):
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass


class ScissorDriverNode:
    """
    兼容原有话题接口 (/grip0, /release0, /grasp_trigger, /gripper_status)
    并提供主控状态机调用的同步服务 /scissor/trigger_cut:
      - open / close / cut (带相对位置防呆 + 剪切换向缓冲)
      - force_open / force_close (跳过 is_open 软限位，供实验室手动测试与复位)
    """

    def __init__(self):
        rospy.init_node("scissor_driver_node", anonymous=False)
        self._ensure_yaml_params_loaded()

        self.mock_mode = bool(rospy.get_param("~mock_mode", True))
        self.scan_only_mode = bool(rospy.get_param("/robot/scan_only_mode", True))

        # 支持通过 rosrun _port:=/dev/ttyUSB1 _ack_mode:=silent _cut_reopen_delay_s:=0.6 临时覆盖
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
        self.cfg_max_retries = int(
            rospy.get_param("~max_retries", rospy.get_param("/scissor/max_retries", 3))
        )
        self.cfg_retry_backoff_s = float(
            rospy.get_param("~retry_backoff_s", rospy.get_param("/scissor/retry_backoff_s", 0.20))
        )
        self.cfg_cut_reopen_delay_s = float(
            rospy.get_param("~cut_reopen_delay_s", rospy.get_param("/scissor/cut_reopen_delay_s", 0.45))
        )
        self.cfg_ack_mode = str(
            rospy.get_param("~ack_mode", rospy.get_param("/scissor/ack_mode", "auto"))
        )
        self.auto_release_after_cut = bool(rospy.get_param("/scissor/auto_release_after_cut", True))
        self.startup_release = bool(rospy.get_param("/scissor/startup_release", True))

        self.grip_topic = rospy.get_param("~grip_topic", "/grip0")
        self.release_topic = rospy.get_param("~release_topic", "/release0")
        self.grasp_trigger_topic = rospy.get_param("~grasp_trigger_topic", "/grasp_trigger")
        self.enable_grasp_trigger = bool(rospy.get_param("~enable_grasp_trigger", True))

        self.lock = threading.Lock()
        self.is_open = False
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
            "[scissor_driver_node] v4.4 就绪 (mock_mode=%s, ack_mode=%s, port=%s, retries=%d, reopen_delay=%.2fs, service=/scissor/trigger_cut)",
            self.mock_mode, ack_mode, active_port, self.cfg_max_retries, self.cfg_cut_reopen_delay_s,
        )

    def _ensure_yaml_params_loaded(self):
        """单独 rosrun scissor_driver_node.py 时自动兜底读取 robot_params.yaml 中的 /scissor 配置"""
        if rospy.has_param("/scissor/port"):
            return
        pkg_dir = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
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
                max_retries=self.cfg_max_retries,
                retry_backoff_s=self.cfg_retry_backoff_s,
                ack_mode_policy=self.cfg_ack_mode,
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
            raise RuntimeError(self.hardware_offline_reason or "ERR_OFFLINE: 剪刀硬件离线")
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
            raise RuntimeError(self.hardware_offline_reason or "ERR_OFFLINE: 剪刀硬件离线")
        ack_ok = self.gripper.release()
        self.is_open = True
        return ack_ok

    def _format_ack_suffix(self, ack_ok: bool) -> str:
        if self.mock_mode:
            return " (MOCK)"
        if ack_ok:
            return " (Modbus ACK OK)"
        return " (SILENT MODE - verify blade visually)"

    def _execute_safe_action(self, command: str, status_tag: str = None):
        tag = status_tag or command
        with self.lock:
            if not self.mock_mode and self.gripper is None:
                rospy.loginfo("[scissor_driver_node] 剪刀此前离线，正在自动尝试重新探测串口...")
                if not self._init_hardware(allow_raise=False):
                    msg = f"ERR_OFFLINE: 剪刀硬件离线，拒绝假装执行：{self.hardware_offline_reason}"
                    rospy.logerr("[scissor_driver_node] %s", msg)
                    self._publish_status(tag + "_offline")
                    return False, msg

            try:
                if command in ("open", "force_open"):
                    if command == "open" and self.is_open:
                        msg = "OK_SKIPPED: 剪刀已处于张开状态，跳过重复松开（如需强制请用 force_open）"
                        rospy.loginfo("[scissor_driver_node] %s", msg)
                        return True, msg
                    self._publish_status(tag)
                    ack_ok = self._do_release()
                    self._publish_status(tag + "_done")
                    return True, "OK: 剪刀张开完成" + self._format_ack_suffix(ack_ok)

                if command in ("close", "force_close"):
                    if command == "close" and not self.is_open and tag != "grip":
                        msg = "OK_SKIPPED: 剪刀已处于闭合状态，跳过重复闭合（如需强制请用 force_close）"
                        rospy.loginfo("[scissor_driver_node] %s", msg)
                        return True, msg
                    self._publish_status(tag)
                    ack_ok = self._do_grip()
                    self._publish_status(tag + "_done")
                    return True, "OK: 剪刀闭合完成" + self._format_ack_suffix(ack_ok)

                if command == "cut":
                    self._publish_status("cut")
                    ack_ok = True
                    if not self.is_open:
                        rospy.logwarn("[scissor_driver_node] 执行 cut 前检测到未张开，先自动张开再剪切")
                        ack_ok &= self._do_release()
                        if self.cfg_cut_reopen_delay_s > 0:
                            time.sleep(self.cfg_cut_reopen_delay_s)
                    ack_ok &= self._do_grip()
                    if self.auto_release_after_cut:
                        if self.cfg_cut_reopen_delay_s > 0:
                            rospy.loginfo(
                                "[scissor_driver_node] 闭合完成，等待 %.2fs 换向缓冲后自动张开...",
                                self.cfg_cut_reopen_delay_s,
                            )
                            time.sleep(self.cfg_cut_reopen_delay_s)
                        ack_ok &= self._do_release()
                    self._publish_status("cut_done")
                    base_msg = "OK: 剪切完成" + ("并已自动张开复位" if self.auto_release_after_cut else "")
                    return True, base_msg + self._format_ack_suffix(ack_ok)

                return (
                    False,
                    f"ERR_UNKNOWN_CMD: 未知剪刀指令 '{command}'，支持: open / close / cut / force_open / force_close",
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
