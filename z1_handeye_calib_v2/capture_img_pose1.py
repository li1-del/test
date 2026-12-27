#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Threaded Z1 hand-eye capture (v2): actual feedback, RGB 1280x720 at 30 FPS.

v2 严谨加固（保留原有稳定双线程采集骨架）：
1. 默认 ArmInterface(hasGripper=False)，贴合无宇树原厂夹爪、外接 RS485 剪刀的真机配置（可用 --has-gripper 切回）；
2. 启动前检查 eyehandpose.csv 是否有重复标签，并打印上电初始关节角 q 提示核对零位；
3. 输出目录非空时给出清晰的中文备份/清理提示，同时支持 --overwrite 一键覆盖；
4. 自动将真实 1280x720 相机内参与畸变写入 session.json，并保存精确 4x4 矩阵 T_base_end_{i}.npy。
"""
import argparse
import csv
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import queue
import shutil
import sys
import threading
import time

import numpy as np


def matrix_to_rpy_xyz(T):
    R = T[:3, :3]
    sy = math.hypot(R[0, 0], R[1, 0])
    if sy >= 1e-6:
        roll, yaw = math.atan2(R[2, 1], R[2, 2]), math.atan2(R[1, 0], R[0, 0])
    else:
        roll, yaw = math.atan2(-R[1, 2], R[1, 1]), 0.0
    return [roll, math.atan2(-R[2, 0], sy), yaw, *T[:3, 3].tolist()]


def read_feedback(arm):
    start = time.monotonic_ns()
    q = np.array(arm.lowstate.getQ(), dtype=float, copy=True).reshape(6)
    qd = np.array(arm.lowstate.getQd(), dtype=float, copy=True).reshape(6)
    if not np.isfinite(q).all() or not np.isfinite(qd).all():
        raise ValueError("Invalid robot feedback")
    return dict(
        q_rad=q.tolist(),
        qd_rad_s=qd.tolist(),
        host_read_start_monotonic_ns=start,
        host_read_end_monotonic_ns=time.monotonic_ns(),
        host_unix_ns=time.time_ns(),
    )


def wait_stable(
    arm,
    target,
    stop,
    timeout=30.0,
    window=1.0,
    tolerance=0.01,
    speed=0.01,
    arrival_tolerance=0.08,
    speed_source="position",
):
    deadline, history = time.monotonic() + timeout, []
    next_report = 0.0
    diagnostics = {}
    while time.monotonic() < deadline:
        if stop.is_set():
            raise RuntimeError("Capture stopped")
        feedback = read_feedback(arm)
        now = time.monotonic()
        q = np.asarray(feedback["q_rad"])
        measured_speed = (
            np.max(np.abs(q - history[-1][1])) / (now - history[-1][0])
            if history
            else 0.0
        )
        history.append(
            (
                now,
                q,
                float(measured_speed),
                float(np.max(np.abs(feedback["qd_rad_s"]))),
            )
        )
        while len(history) > 1 and history[1][0] <= now - window:
            history.pop(0)
        joint_error = np.abs(q - target)
        joint_span = np.ptp([h[1] for h in history], axis=0)
        max_speed = max(h[3 if speed_source == "sdk" else 2] for h in history)
        diagnostics = dict(
            target_q_rad=np.asarray(target).tolist(),
            actual_q_rad=q.tolist(),
            absolute_joint_error_rad=joint_error.tolist(),
            window_joint_span_rad=joint_span.tolist(),
            window_max_speed_rad_s=float(max_speed),
            speed_source=speed_source,
            sdk_window_max_speed_rad_s=max(h[3] for h in history),
            window_duration_s=now - history[0][0],
            position_tolerance_rad=tolerance,
            arrival_tolerance_rad=arrival_tolerance,
            speed_tolerance_rad_s=speed,
        )
        if now >= next_report:
            print("[Arrival/stability] " + json.dumps(diagnostics), flush=True)
            next_report = now + 2.0
        if (
            now - history[0][0] >= window
            and np.max(np.ptp([h[1] for h in history], axis=0)) <= tolerance
            and max_speed <= speed
            and np.max(np.abs(q - target)) <= arrival_tolerance
        ):
            return
        stop.wait(0.05)
    raise TimeoutError(
        "Robot did not reach target and remain stable: " + json.dumps(diagnostics)
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--presets",
        type=Path,
        default=Path(
            "/home/mina/mina/UnitreeZ1_Calib-main/HandEye-Calibration/z1_controller/config/eyehandpose.csv"
        ),
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("/home/mina/mina/UnitreeZ1_Calib-main/handeye_img_pose/img"),
    )
    parser.add_argument("--count", type=int, default=30)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--stable-window", type=float, default=1.0)
    parser.add_argument(
        "--settle-delay",
        type=float,
        default=1.0,
        help="Seconds to wait after arrival/stability checks before capture",
    )
    parser.add_argument("--joint-tolerance", type=float, default=0.01)
    parser.add_argument(
        "--arrival-tolerance",
        type=float,
        default=0.1,
        help="Maximum target tracking error (rad); stability still uses --joint-tolerance",
    )
    parser.add_argument(
        "--speed-source",
        choices=("position", "sdk"),
        default="position",
        help="Use position differences or SDK dq for the speed gate; both are logged",
    )
    parser.add_argument("--speed-tolerance", type=float, default=0.05)
    parser.add_argument(
        "--has-gripper",
        action="store_true",
        default=False,
        help="Enable only if using official Unitree gripper (default False for external RS485 scissors)",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        default=False,
        help="Clear existing files in --output directory before capture",
    )
    args = parser.parse_args()

    if (
        min(
            args.count,
            args.timeout,
            args.stable_window,
            args.joint_tolerance,
            args.arrival_tolerance,
            args.speed_tolerance,
            args.settle_delay,
        )
        <= 0
    ):
        parser.error("All numeric capture parameters must be positive")

    if not args.presets.exists():
        raise FileNotFoundError(
            f"[错误] 找不到姿态列表文件: {args.presets}\n"
            f"请确认你已把 30 组点位复制进去，或用 --presets 指定实际路径。"
        )

    presets = []
    seen_labels = set()
    dup_labels = []
    with args.presets.open(newline="", encoding="utf-8-sig") as handle:
        for row in csv.reader(handle):
            if (
                not row
                or not row[0].strip()
                or row[0].lstrip().startswith("#")
                or row[0].strip().lower() in ("forward", "startflat")
            ):
                continue
            label = row[0].strip()
            q = np.asarray([float(v) for v in row[1:7]])
            if q.shape != (6,) or not np.isfinite(q).all():
                raise ValueError(
                    f"[错误] 行 '{label}' 格式不对，需要 label,q1,q2,q3,q4,q5,q6 (弧度)"
                )
            if label in seen_labels:
                dup_labels.append(label)
            seen_labels.add(label)
            presets.append((label, q))
            if len(presets) >= args.count:
                break

    if not presets:
        raise ValueError("[错误] eyehandpose.csv 中没有读取到任何有效点位！")
    if dup_labels:
        print(
            f"[警告] eyehandpose.csv 中存在重复标签 {dup_labels}，请核对是否误粘贴重复行！",
            flush=True,
        )
    print(f"[INFO] 已从 {args.presets} 读取 {len(presets)} 组标定姿态。", flush=True)

    args.output.mkdir(parents=True, exist_ok=True)
    if any(args.output.iterdir()):
        if args.overwrite:
            for item in args.output.iterdir():
                if item.is_dir():
                    shutil.rmtree(item)
                else:
                    item.unlink()
            print(f"[INFO] 已按 --overwrite 清空旧目录: {args.output}", flush=True)
        else:
            raise FileExistsError(
                f"[防呆拦截] 输出目录 {args.output} 不为空！\n"
                f"如果你只是想用今天已拍好的照片重新算矩阵，不需要重跑本脚本，直接运行 z1_newcal.py 即可！\n"
                f"如果确实要重拍，请先备份旧图或加上 --overwrite 参数再运行。"
            )

    user_site = os.path.expanduser("~/.local/lib/python3.8/site-packages")
    sys.path[:] = [
        p
        for p in sys.path
        if os.path.realpath(p) != os.path.realpath("/usr/local/lib/python3.8")
    ]
    if os.path.isdir(user_site):
        sys.path.insert(0, user_site)
    import pyrealsense2 as rs
    import cv2

    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "z1_sdk/lib"))
    sys.path.append("/home/mina/mina/z1_sdk/lib")
    import unitree_arm_interface

    stop, ready = threading.Event(), threading.Event()
    requests, responses, errors = queue.Queue(), queue.Queue(), queue.Queue()

    def camera_thread():
        pipeline, started = None, False
        try:
            pipeline = rs.pipeline()
            cfg = rs.config()
            cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
            profile = pipeline.start(cfg)
            started = True
            intr = (
                profile.get_stream(rs.stream.color)
                .as_video_stream_profile()
                .get_intrinsics()
            )
            session = dict(
                resolution=[1280, 720],
                fps=30,
                camera_matrix=[
                    [intr.fx, 0.0, intr.ppx],
                    [0.0, intr.fy, intr.ppy],
                    [0.0, 0.0, 1.0],
                ],
                distortion=list(intr.coeffs),
                distortion_model=str(intr.model),
                serial_number=profile.get_device().get_info(
                    rs.camera_info.serial_number
                ),
                pose_format="roll,pitch,yaw,x,y,z; radians/metres; Rz@Ry@Rx",
                transform="T_base_end = forwardKinematics(actual_q, 6)",
                timestamp_note="Host feedback reads are not encoder acquisition timestamps. Camera and host clocks are not hardware synchronized.",
                options={
                    k: str(v) if isinstance(v, Path) else v
                    for k, v in vars(args).items()
                },
            )
            (args.output / "session.json").write_text(
                json.dumps(session, indent=2), encoding="utf-8"
            )
            print(
                f"[Camera] D435i 1280x720 就绪 | fx={intr.fx:.2f}, fy={intr.fy:.2f}, "
                f"cx={intr.ppx:.2f}, cy={intr.ppy:.2f} -> 已写入 session.json",
                flush=True,
            )
            for _ in range(30):
                pipeline.wait_for_frames(2000)
            ready.set()
            while not stop.is_set():
                try:
                    request = requests.get_nowait()
                except queue.Empty:
                    request = None
                frame = pipeline.wait_for_frames(2000).get_color_frame()
                received_ns, unix_ns = time.monotonic_ns(), time.time_ns()
                if request is not None:
                    if not frame:
                        raise RuntimeError("Missing color frame")
                    responses.put((frame, received_ns, unix_ns))
        except BaseException as exc:
            errors.put(exc)
            stop.set()
        finally:
            ready.set()
            if started:
                try:
                    pipeline.stop()
                except BaseException as exc:
                    errors.put(exc)

    def arm_thread():
        arm = None
        try:
            while not ready.wait(0.1):
                if stop.is_set():
                    return
            if stop.is_set():
                return
            arm = unitree_arm_interface.ArmInterface(hasGripper=args.has_gripper)
            arm.loopOn()
            time.sleep(0.3)
            init_fb = read_feedback(arm)
            print(
                f"[Arm] 已连接 Z1 (hasGripper={args.has_gripper}) | 当前初始关节角 q={np.round(init_fb['q_rad'], 4)}",
                flush=True,
            )
            with (args.output / "pose.txt").open("x") as poses, (
                args.output / "samples.jsonl"
            ).open("x") as samples:
                for index, (label, target) in enumerate(presets, 1):
                    if stop.is_set():
                        return
                    print(
                        f"[{index:02d}/{len(presets):02d}] Move label={label}, CSV target(rad)={np.round(target, 4).tolist()}",
                        flush=True,
                    )
                    arm.labelRun(label)
                    wait_stable(
                        arm,
                        target,
                        stop,
                        args.timeout,
                        args.stable_window,
                        args.joint_tolerance,
                        args.speed_tolerance,
                        args.arrival_tolerance,
                        args.speed_source,
                    )
                    print(
                        f"[Settle] 到位稳态通过，静置 {args.settle_delay:g}s 后拍照...",
                        flush=True,
                    )
                    if stop.wait(args.settle_delay):
                        return
                    before = read_feedback(arm)
                    request_ns = time.monotonic_ns()
                    requests.put(index)
                    deadline = time.monotonic() + 5.0
                    while True:
                        if stop.is_set():
                            raise RuntimeError("Camera stopped during capture")
                        if time.monotonic() > deadline:
                            raise TimeoutError("Camera capture timed out")
                        try:
                            frame, received_ns, unix_ns = responses.get(timeout=0.1)
                            break
                        except queue.Empty:
                            pass
                    after = read_feedback(arm)
                    q = np.asarray(after["q_rad"])
                    elapsed = max(
                        1e-6,
                        (
                            after["host_read_end_monotonic_ns"]
                            - before["host_read_end_monotonic_ns"]
                        )
                        / 1e9,
                    )
                    capture_speed = float(np.max(np.abs(q - before["q_rad"])) / elapsed)
                    if args.speed_source == "sdk":
                        capture_speed = max(
                            np.max(np.abs(before["qd_rad_s"])),
                            np.max(np.abs(after["qd_rad_s"])),
                        )
                    if (
                        np.max(np.abs(q - before["q_rad"])) > args.joint_tolerance
                        or np.max(np.abs(q - target)) > args.arrival_tolerance
                        or capture_speed > args.speed_tolerance
                    ):
                        raise RuntimeError("Robot moved during capture")
                    T = np.array(
                        arm._ctrlComp.armModel.forwardKinematics(q.copy(), 6), copy=True
                    )
                    if T.shape != (4, 4) or not np.isfinite(T).all():
                        raise ValueError("Invalid FK matrix")
                    pose = matrix_to_rpy_xyz(T)
                    img = np.asanyarray(frame.get_data())
                    if img.shape[:2] != (720, 1280):
                        raise ValueError(f"Unexpected resolution: {img.shape[:2]}")
                    filename = f"img{index}.png"
                    if not cv2.imwrite(str(args.output / filename), img):
                        raise IOError("Image write failed")
                    np.save(str(args.output / f"T_base_end_{index}.npy"), T)
                    record = dict(
                        image_id=index,
                        image=filename,
                        label=label,
                        target_q_rad=target.tolist(),
                        capture_speed_rad_s=capture_speed,
                        speed_source=args.speed_source,
                        feedback_before=before,
                        feedback_after=after,
                        pose=pose,
                        T_base_end=T.tolist(),
                        frame_number=frame.get_frame_number(),
                        camera_timestamp_ms=frame.get_timestamp(),
                        camera_timestamp_domain=str(
                            frame.get_frame_timestamp_domain()
                        ),
                        host_frame_request_monotonic_ns=request_ns,
                        host_frame_received_monotonic_ns=received_ns,
                        host_frame_received_unix_ns=unix_ns,
                        host_frame_received_utc=datetime.fromtimestamp(
                            unix_ns / 1e9, timezone.utc
                        ).isoformat(),
                    )
                    samples.write(json.dumps(record) + "\n")
                    samples.flush()
                    poses.write(",".join(format(v, ".17g") for v in pose) + "\n")
                    poses.flush()
                    print(
                        f"Saved {filename}: max|q-target|={np.max(np.abs(q - target)):.4f}rad",
                        flush=True,
                    )
        except BaseException as exc:
            errors.put(exc)
        finally:
            stop.set()
            if arm is not None:
                try:
                    arm.loopOff()
                except BaseException as exc:
                    errors.put(exc)

    camera = threading.Thread(target=camera_thread, name="camera_thread")
    robot = threading.Thread(target=arm_thread, name="arm_thread")
    camera.start()
    robot.start()
    try:
        while camera.is_alive() or robot.is_alive():
            camera.join(0.1)
            robot.join(0.1)
    finally:
        stop.set()
        camera.join()
        robot.join()
    if not errors.empty():
        cause = errors.get()
        raise RuntimeError(
            f"Capture failed: {type(cause).__name__}: {cause}; "
            f"completed samples remain on disk: {args.output.resolve()}"
        ) from cause
    print("All done! 请紧接着运行 z1_newcal.py 计算并体检手眼矩阵。")


if __name__ == "__main__":
    main()
