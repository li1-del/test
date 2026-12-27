#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
宇树 Z1 眼在手上手眼标定与闭环自检程序 (v2)

v2 核心修复与严谨升级：
1. 【根除 640x480 内参错配 1280x720 图像的致命 Bug】：
   自动从 handeye_img_pose/img/session.json 读取真实 1280x720 camera_matrix 与 distortion；
   并对每张图片的分辨率与主点 (cx, cy) 执行硬防呆校验，分辨率不匹配直接报错拦死！
2. 【优先直读精确 4x4 矩阵 T_base_end_{i}.npy】：
   避免 pose.txt 欧拉角往返转换精度损失，同时与 pose.txt 交叉核对；缺失 .npy 时自动平滑回退 pose.txt。
3. 【AX = XB 闭环残差评估 + 异常离群帧自动剔除】：
   计算全部 5 种 OpenCV 手眼算法（PARK / TSAI / HORAUD / ANDREFF / DANIILIDIS）下，
   各帧标定板反推到基坐标系下的 3D 位置一致性（mm）与姿态一致性（deg），自动揪出坏帧并做二次鲁棒重算。
4. 【物理尺子实测验收体检 + 一键输出 hand_eye_calibration.yaml】：
   直接把算出的平移量 t（cm）、光轴朝向角、正交误差与你的尺子实测值 [+3.25, +2.40, +7.40] cm 逐项比对，
   一眼判断标定是否真正可信！
"""

import argparse
import json
import math
import os
import re
import sys

import cv2
import numpy as np

np.set_printoptions(precision=8, suppress=True)

MIN_CHARUCO_CORNERS = 15

# 你的实测 D435i 1280x720 内参兜底（仅当 session.json 缺失且图像确为 1280x720 时启用）
FALLBACK_1280x720_K = np.array(
    [
        [909.53, 0.0, 641.60],
        [0.0, 907.77, 360.96],
        [0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)

# 你的尺子实测参考值（单位：米，[+X前, +Y左, +Z上]）与理想安装旋转矩阵
RULER_REF_T_M = np.array([0.0325, 0.0240, 0.0740], dtype=np.float64)
IDEAL_R_FLANGE_CAM = np.array(
    [
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ],
    dtype=np.float64,
)

ARUCO_DICT_MAP = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
    "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
    "DICT_5X5_50": cv2.aruco.DICT_5X5_50,
    "DICT_5X5_100": cv2.aruco.DICT_5X5_100,
    "DICT_5X5_250": cv2.aruco.DICT_5X5_250,
    "DICT_6X6_100": cv2.aruco.DICT_6X6_100,
}


def euler_angles_to_rotation_matrix(rx, ry, rz):
    Rx = np.array(
        [[1, 0, 0], [0, np.cos(rx), -np.sin(rx)], [0, np.sin(rx), np.cos(rx)]],
        dtype=np.float64,
    )
    Ry = np.array(
        [[np.cos(ry), 0, np.sin(ry)], [0, 1, 0], [-np.sin(ry), 0, np.cos(ry)]],
        dtype=np.float64,
    )
    Rz = np.array(
        [[np.cos(rz), -np.sin(rz), 0], [np.sin(rz), np.cos(rz), 0], [0, 0, 1]],
        dtype=np.float64,
    )
    return Rz @ Ry @ Rx


def pose_to_homogeneous_matrix(pose):
    rx, ry, rz, x, y, z = pose
    R = euler_angles_to_rotation_matrix(rx, ry, rz)
    t = np.array([x, y, z], dtype=np.float64).reshape(3, 1)
    return R, t


def natural_sort_key(path):
    return [
        int(text) if text.isdigit() else text.lower()
        for text in re.split(r"(\d+)", os.path.basename(path))
    ]


def extract_image_index(path):
    m = re.search(r"(\d+)", os.path.basename(path))
    return int(m.group(1)) if m else None


def load_camera_intrinsics(images_path, actual_wh):
    """从 session.json 自动读取真实内参与畸变，并强制防呆校验分辨率与主点位置。"""
    w_img, h_img = actual_wh
    session_path = os.path.join(images_path, "session.json")
    source = "session.json"

    if os.path.exists(session_path):
        with open(session_path, "r", encoding="utf-8") as f:
            sess = json.load(f)
        sess_res = sess.get("resolution")
        if sess_res and (int(sess_res[0]) != w_img or int(sess_res[1]) != h_img):
            raise RuntimeError(
                f"[致命拦截] session.json 分辨率 {sess_res} 与实际图片分辨率 {[w_img, h_img]} 不一致！\n"
                f"拒绝继续标定，防止内参错配算出错误矩阵！"
            )
        mtx = np.asarray(sess["camera_matrix"], dtype=np.float64).reshape(3, 3)
        dist_raw = sess.get("distortion", [0, 0, 0, 0, 0])
        dist = np.asarray(dist_raw, dtype=np.float64).reshape(-1, 1)
    else:
        if (w_img, h_img) != (1280, 720):
            raise RuntimeError(
                f"[致命拦截] 目录中缺少 session.json，且图片分辨率为 {w_img}x{h_img}（非 1280x720）！\n"
                f"请确认 capture_img_pose.py 生成的 session.json 是否在同一目录。"
            )
        print(
            "[警告] 未找到 session.json，回退使用已记录的 D435i 1280x720 默认内参 (零畸变)。"
        )
        mtx = FALLBACK_1280x720_K.copy()
        dist = np.zeros((5, 1), dtype=np.float64)
        source = "fallback_1280x720"

    # 硬防呆：检查光心主点 (cx, cy) 必须落在图像中心合理范围内（彻底杜绝 640x480 内参混入 1280x720 图！）
    cx, cy = float(mtx[0, 2]), float(mtx[1, 2])
    if not (0.35 * w_img <= cx <= 0.65 * w_img and 0.35 * h_img <= cy <= 0.65 * h_img):
        raise RuntimeError(
            f"[致命拦截] 内参主点 (cx={cx:.1f}, cy={cy:.1f}) 严重偏离图片尺寸 ({w_img}x{h_img}) 的中心！\n"
            f"这说明内参分辨率与图片分辨率不匹配（例如把 640x480 内参用在了 1280x720 图片上），已中止！"
        )

    print(
        f"[OK] 内参校验通过 (来源: {source}, 图片: {w_img}x{h_img}): "
        f"fx={mtx[0,0]:.2f}, fy={mtx[1,1]:.2f}, cx={cx:.2f}, cy={cy:.2f}"
    )
    return mtx, dist


def get_aruco_dictionary(dict_name):
    dict_id = ARUCO_DICT_MAP[dict_name]
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        return cv2.aruco.getPredefinedDictionary(dict_id)
    return cv2.aruco.Dictionary_get(dict_id)


def create_detector_parameters():
    if hasattr(cv2.aruco, "DetectorParameters_create"):
        params = cv2.aruco.DetectorParameters_create()
    else:
        params = cv2.aruco.DetectorParameters()
    if hasattr(cv2.aruco, "CORNER_REFINE_SUBPIX"):
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.adaptiveThreshWinSizeMin = 3
    params.adaptiveThreshWinSizeMax = 23
    params.adaptiveThreshWinSizeStep = 10
    params.minMarkerPerimeterRate = 0.02
    params.maxMarkerPerimeterRate = 4.0
    return params


def create_charuco_board(board_cols, board_rows, checker_size, marker_size, dict_name):
    dictionary = get_aruco_dictionary(dict_name)
    try:
        board = cv2.aruco.CharucoBoard(
            (board_cols, board_rows), checker_size, marker_size, dictionary
        )
        return board, dictionary
    except Exception:
        pass
    try:
        board = cv2.aruco.CharucoBoard_create(
            board_cols, board_rows, checker_size, marker_size, dictionary
        )
        return board, dictionary
    except Exception as exc:
        raise RuntimeError(
            f"无法创建 CharucoBoard，请检查是否安装 opencv-contrib-python: {exc}"
        )


def get_board_chessboard_corners(charuco_board):
    if hasattr(charuco_board, "getChessboardCorners"):
        return charuco_board.getChessboardCorners()
    if hasattr(charuco_board, "chessboardCorners"):
        return charuco_board.chessboardCorners
    raise RuntimeError("无法获取 CharucoBoard chessboard corners")


def detect_charuco_points(gray, color_img, charuco_board, dictionary, detector_params):
    debug_img = color_img.copy()
    marker_count = 0
    charuco_count = 0
    charuco_corners = None
    charuco_ids = None

    if hasattr(cv2.aruco, "CharucoDetector"):
        try:
            detector = cv2.aruco.CharucoDetector(charuco_board)
            charuco_corners, charuco_ids, marker_corners, marker_ids = (
                detector.detectBoard(gray)
            )
            if marker_ids is not None:
                marker_count = len(marker_ids)
                cv2.aruco.drawDetectedMarkers(debug_img, marker_corners, marker_ids)
            if charuco_ids is not None:
                charuco_count = len(charuco_ids)
                if charuco_count > 0:
                    cv2.aruco.drawDetectedCornersCharuco(
                        debug_img, charuco_corners, charuco_ids
                    )
        except Exception:
            charuco_corners = None
            charuco_ids = None

    if charuco_ids is None or charuco_count == 0:
        try:
            marker_corners, marker_ids, _ = cv2.aruco.detectMarkers(
                gray, dictionary, parameters=detector_params
            )
            if marker_ids is not None and len(marker_ids) > 0:
                marker_count = len(marker_ids)
                cv2.aruco.drawDetectedMarkers(debug_img, marker_corners, marker_ids)
                retval, charuco_corners, charuco_ids = (
                    cv2.aruco.interpolateCornersCharuco(
                        marker_corners, marker_ids, gray, charuco_board
                    )
                )
                if charuco_ids is not None:
                    charuco_count = int(retval)
                    if charuco_count > 0:
                        cv2.aruco.drawDetectedCornersCharuco(
                            debug_img, charuco_corners, charuco_ids
                        )
        except Exception:
            return None, None, None, debug_img, marker_count, charuco_count

    if charuco_ids is None or charuco_corners is None or len(charuco_ids) < MIN_CHARUCO_CORNERS:
        return None, None, None, debug_img, marker_count, charuco_count

    try:
        obj_pts, img_pts = charuco_board.matchImagePoints(charuco_corners, charuco_ids)
        return (
            obj_pts.reshape(-1, 3).astype(np.float32),
            img_pts.reshape(-1, 1, 2).astype(np.float32),
            "Charuco",
            debug_img,
            marker_count,
            charuco_count,
        )
    except Exception:
        board_corners = get_board_chessboard_corners(charuco_board)
        obj_list = [board_corners[int(charuco_ids[i][0])] for i in range(len(charuco_ids))]
        img_list = [charuco_corners[i][0] for i in range(len(charuco_ids))]
        return (
            np.asarray(obj_list, dtype=np.float32).reshape(-1, 3),
            np.asarray(img_list, dtype=np.float32).reshape(-1, 1, 2),
            "CharucoManual",
            debug_img,
            marker_count,
            charuco_count,
        )


def rotation_angle_deg(R1, R2):
    R_diff = R1.T @ R2
    val = float(np.clip((np.trace(R_diff) - 1.0) * 0.5, -1.0, 1.0))
    return math.degrees(math.acos(val))


def evaluate_hand_eye_consistency(R_arm, t_arm, R_t2c, t_t2c, R_c2g, t_c2g):
    """
    核心自检：标定板在桌面静止不动，因此每帧反推到基坐标系下的标定板位姿
    T_base_target(i) = T_base_gripper(i) @ T_gripper_cam @ T_cam_target(i) 必须高度重合！
    返回：每帧平移偏差(mm)、每帧旋转偏差(deg)、平均平移偏差(mm)、最大平移偏差(mm)、平均旋转偏差(deg)。
    """
    T_g2c = np.eye(4, dtype=np.float64)
    T_g2c[:3, :3] = R_c2g
    T_g2c[:3, 3] = np.asarray(t_c2g, dtype=np.float64).reshape(3)

    board_positions = []
    board_rotations = []
    for Rg, tg, Rt, tt in zip(R_arm, t_arm, R_t2c, t_t2c):
        T_b2g = np.eye(4, dtype=np.float64)
        T_b2g[:3, :3] = Rg
        T_b2g[:3, 3] = np.asarray(tg, dtype=np.float64).reshape(3)

        T_c2t = np.eye(4, dtype=np.float64)
        T_c2t[:3, :3] = Rt
        T_c2t[:3, 3] = np.asarray(tt, dtype=np.float64).reshape(3)

        T_b2t = T_b2g @ T_g2c @ T_c2t
        board_positions.append(T_b2t[:3, 3])
        board_rotations.append(T_b2t[:3, :3])

    pts = np.asarray(board_positions, dtype=np.float64)
    median_pt = np.median(pts, axis=0)
    pos_errs_mm = np.linalg.norm(pts - median_pt, axis=1) * 1000.0

    # 用几何均值旋转矩阵作参考（SVD 投影到 SO(3)）
    R_sum = np.sum(board_rotations, axis=0)
    U, _, Vt = np.linalg.svd(R_sum)
    R_mean = U @ Vt
    if np.linalg.det(R_mean) < 0:
        U[:, -1] *= -1
        R_mean = U @ Vt
    rot_errs_deg = np.array([rotation_angle_deg(R_mean, Ri) for Ri in board_rotations])

    return (
        pos_errs_mm,
        rot_errs_deg,
        float(np.mean(pos_errs_mm)),
        float(np.max(pos_errs_mm)),
        float(np.mean(rot_errs_deg)),
    )


def load_arm_poses(images_path, arm_pose_file, valid_files):
    """优先直读精确 4x4 矩阵 T_base_end_{idx}.npy，缺失时回退 pose.txt，两者均在时交叉核对。"""
    pose_lines = []
    if os.path.exists(arm_pose_file):
        with open(arm_pose_file, "r", encoding="utf-8") as f:
            pose_lines = [ln.strip() for ln in f.readlines() if ln.strip()]

    R_arm, t_arm = [], []
    npy_used = 0
    pose_txt_used = 0

    for seq_idx, img_path in valid_files:
        img_num = extract_image_index(img_path)
        npy_path = (
            os.path.join(images_path, f"T_base_end_{img_num}.npy")
            if img_num is not None
            else None
        )
        if npy_path and os.path.exists(npy_path):
            T = np.asarray(np.load(npy_path), dtype=np.float64)
            R, t = T[:3, :3], T[:3, 3].reshape(3, 1)
            npy_used += 1
            # 若 pose.txt 也在，交叉检查平移偏差 < 1mm
            if seq_idx < len(pose_lines):
                vals = [float(v.strip()) for v in pose_lines[seq_idx].split(",")]
                if len(vals) == 6:
                    _, t_txt = pose_to_homogeneous_matrix(vals)
                    if float(np.linalg.norm(t - t_txt)) > 0.002:
                        print(
                            f"[警告] {os.path.basename(img_path)} 的 .npy 与 pose.txt 平移不一致！以 .npy 为准。"
                        )
            R_arm.append(R)
            t_arm.append(t)
        elif seq_idx < len(pose_lines):
            vals = [float(v.strip()) for v in pose_lines[seq_idx].split(",")]
            if len(vals) != 6:
                raise ValueError(f"pose.txt 第 {seq_idx+1} 行格式错误")
            R, t = pose_to_homogeneous_matrix(vals)
            pose_txt_used += 1
            R_arm.append(R)
            t_arm.append(t)
        else:
            raise RuntimeError(
                f"找不到图片 {os.path.basename(img_path)} 对应的 T_base_end_*.npy 或 pose.txt 位姿！"
            )

    print(
        f"[OK] 成功加载 {len(R_arm)} 组机械臂末端位姿 (精确 .npy: {npy_used} 组, pose.txt: {pose_txt_used} 组)"
    )
    return R_arm, t_arm


def solve_best_hand_eye(R_arm, t_arm, R_t2c, t_t2c):
    methods = {
        "PARK": cv2.CALIB_HAND_EYE_PARK,
        "TSAI": cv2.CALIB_HAND_EYE_TSAI,
        "HORAUD": cv2.CALIB_HAND_EYE_HORAUD,
        "ANDREFF": cv2.CALIB_HAND_EYE_ANDREFF,
        "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS,
    }
    candidates = {}
    for name, mid in methods.items():
        try:
            R, t = cv2.calibrateHandEye(R_arm, t_arm, R_t2c, t_t2c, method=mid)
            if np.any(np.isnan(R)) or np.any(np.isnan(t)):
                continue
            if np.allclose(R, np.eye(3)) and np.allclose(t, 0):
                continue
            pos_errs, rot_errs, mean_mm, max_mm, mean_deg = (
                evaluate_hand_eye_consistency(R_arm, t_arm, R_t2c, t_t2c, R, t)
            )
            candidates[name] = dict(
                R=R,
                t=t,
                pos_errs_mm=pos_errs,
                rot_errs_deg=rot_errs,
                mean_mm=mean_mm,
                max_mm=max_mm,
                mean_deg=mean_deg,
            )
            print(
                f"  [{name:10s}] t(cm)={np.round(t.flatten()*100, 2)} | "
                f"闭环板位误差: 均值={mean_mm:.2f}mm, 最大={max_mm:.2f}mm, 旋转均值={mean_deg:.2f}°"
            )
        except Exception as exc:
            print(f"  [{name:10s}] 解算失败: {exc}")

    if not candidates:
        return None, None
    best_name = min(candidates.keys(), key=lambda k: candidates[k]["mean_mm"])
    return best_name, candidates[best_name]


def save_matrices_to_txt(matrices_dict, save_dir, filename="all"):
    os.makedirs(save_dir, exist_ok=True)
    filepath = os.path.join(save_dir, f"{filename}.txt")
    with open(filepath, "w", encoding="utf-8") as f:
        for idx, (name, matrix) in enumerate(matrices_dict.items()):
            matrix = np.array(matrix)
            f.write(f"=== {name} ===\n")
            if matrix.ndim == 1:
                matrix = matrix.reshape(1, -1)
            rows, cols = matrix.shape
            f.write("[\n")
            for i in range(rows):
                row_str = ", ".join(repr(matrix[i, j]) for j in range(cols))
                f.write(f"[{row_str}]" + (",\n" if i < rows - 1 else "\n"))
            f.write("]")
            if idx < len(matrices_dict) - 1:
                f.write("\n\n")
    print(f"[OK] 已保存汇总矩阵: {filepath}")


def print_physical_sanity_report(R, t, mean_mm, mean_deg):
    t_flat = t.flatten()
    det_R = float(np.linalg.det(R))
    orth_err = float(np.max(np.abs(R.T @ R - np.eye(3))))
    diff_cm = (t_flat - RULER_REF_T_M) * 100.0
    diff_norm_cm = float(np.linalg.norm(diff_cm))
    rot_vs_ideal_deg = rotation_angle_deg(R, IDEAL_R_FLANGE_CAM)

    print("\n================ 手眼标定物理合理性终极体检报告 ================")
    print(f"1. 旋转矩阵正交性 : det(R)={det_R:.9f}, max|R^T R - I|={orth_err:.2e}")
    print(
        f"2. 相机相对法兰平移 t (m) : [{t_flat[0]:+.4f}, {t_flat[1]:+.4f}, {t_flat[2]:+.4f}]"
    )
    print(
        f"   换算为厘米 (+前/+左/+上): [前 {t_flat[0]*100:+.2f} cm, 左 {t_flat[1]*100:+.2f} cm, 上 {t_flat[2]*100:+.2f} cm]"
    )
    print(
        f"   你的尺子实测参考        : [前 +3.25 cm, 左 +2.40 cm, 上 +7.40 cm]"
    )
    print(
        f"   与尺子实测三维差值      : dX={diff_cm[0]:+.2f}cm, dY={diff_cm[1]:+.2f}cm, dZ={diff_cm[2]:+.2f}cm (总差 {diff_norm_cm:.2f} cm)"
    )
    print(
        f"3. 相机光轴相对理想前向偏角: {rot_vs_ideal_deg:.2f}° (支架正常安装误差一般在 0°~8° 内)"
    )
    print(
        f"4. AX=XB 闭环静止板一致性  : 平移均值 {mean_mm:.2f} mm, 旋转均值 {mean_deg:.2f}°"
    )

    if mean_mm < 5.0 and diff_norm_cm < 2.5 and rot_vs_ideal_deg < 12.0:
        print(">>> 体检结论: [PASS 优秀] 矩阵数学闭环与物理尺子高度吻合，可直接写入 ws-robot！")
    elif mean_mm < 10.0 and diff_norm_cm < 4.0:
        print(
            ">>> 体检结论: [WARN 基本可用] 建议用尺子复核 ChArUco 打印方格 10 格总长是否为精确 15.0 cm。"
        )
    else:
        print(
            ">>> 体检结论: [FAIL 仍有偏差] 请对照 README_handeye.md 核查：上电刻线归零 / 打印格边长 / 标定板静止性！"
        )

    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = t_flat
    print("\n--- 可直接复制进 ws-robot/src/pepper_harvest/config/hand_eye_calibration.yaml ---")
    print("hand_eye:")
    print("  T_flange_camera:")
    for row in T:
        print(f"    - [{row[0]:.12f}, {row[1]:.12f}, {row[2]:.12f}, {row[3]:.12f}]")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--data-dir",
        type=str,
        default="/home/mina/mina/UnitreeZ1_Calib-main/handeye_img_pose",
        help="包含 img/ 子目录的标定数据根目录",
    )
    parser.add_argument("--board-cols", type=int, default=9)
    parser.add_argument("--board-rows", type=int, default=14)
    parser.add_argument(
        "--checker-size",
        type=float,
        default=0.015,
        help="ChArUco 黑白格实际物理边长 (米)，默认 0.015m (15mm)",
    )
    parser.add_argument(
        "--marker-size",
        type=float,
        default=0.011,
        help="ArUco 码实际物理边长 (米)，默认 0.011m (11mm)",
    )
    parser.add_argument(
        "--dict",
        type=str,
        default="DICT_5X5_100",
        choices=sorted(ARUCO_DICT_MAP.keys()),
        help="ArUco 字典类型，默认 DICT_5X5_100",
    )
    parser.add_argument(
        "--outlier-mm",
        type=float,
        default=15.0,
        help="自动离群坏帧剔除阈值 (mm)，默认 15.0 mm",
    )
    parser.add_argument(
        "--outlier-deg",
        type=float,
        default=2.5,
        help="自动离群坏帧旋转剔除阈值 (度)，默认 2.5 度",
    )
    args = parser.parse_args()

    images_path = os.path.join(args.data_dir, "img")
    arm_pose_file = os.path.join(images_path, "pose.txt")
    if not os.path.isdir(images_path):
        print(f"[错误] 图片文件夹不存在: {images_path}")
        sys.exit(1)

    image_files = sorted(
        [
            os.path.join(images_path, f)
            for f in os.listdir(images_path)
            if f.lower().endswith((".png", ".jpg", ".jpeg"))
        ],
        key=natural_sort_key,
    )
    if not image_files:
        print(f"[错误] {images_path} 中没有找到图片。")
        sys.exit(1)

    first_img = cv2.imread(image_files[0])
    if first_img is None:
        print(f"[错误] 无法读取第一张图片: {image_files[0]}")
        sys.exit(1)
    h0, w0 = first_img.shape[:2]

    # 1. 自动加载并硬校验 1280x720 真实内参与畸变
    mtx, dist = load_camera_intrinsics(images_path, (w0, h0))

    # 2. 检测 ChArUco 角点并用真实内参 solvePnP 计算每帧外参
    charuco_board, dictionary = create_charuco_board(
        args.board_cols,
        args.board_rows,
        args.checker_size,
        args.marker_size,
        args.dict,
    )
    detector_params = create_detector_parameters()
    debug_dir = os.path.join(images_path, "detected_debug")
    os.makedirs(debug_dir, exist_ok=True)

    print(
        f"[INFO] 共 {len(image_files)} 张图片 | 标定板: {args.board_cols}x{args.board_rows}, "
        f"checker={args.checker_size*1000:.2f}mm, marker={args.marker_size*1000:.2f}mm, 字典={args.dict}"
    )

    R_t2c, t_t2c = [], []
    valid_files = []
    reproj_sq_sum = 0.0
    reproj_pt_cnt = 0

    for idx, img_file in enumerate(image_files):
        img = cv2.imread(img_file)
        if img is None:
            continue
        if img.shape[:2] != (h0, w0):
            raise RuntimeError(
                f"[错误] 图片 {img_file} 分辨率 {img.shape[:2]} 与首帧 {(h0, w0)} 不一致！"
            )
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        obj_pts, img_pts, method, debug_img, m_cnt, c_cnt = detect_charuco_points(
            gray, img, charuco_board, dictionary, detector_params
        )
        ok_flag = False
        if obj_pts is not None:
            success, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, mtx, dist)
            if success:
                ok_flag = True
                R_mat, _ = cv2.Rodrigues(rvec)
                R_t2c.append(R_mat)
                t_t2c.append(tvec)
                valid_files.append((idx, img_file))
                proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, mtx, dist)
                err = cv2.norm(img_pts, proj, cv2.NORM_L2)
                reproj_sq_sum += err * err
                reproj_pt_cnt += len(img_pts)

        cv2.putText(
            debug_img,
            f"m={m_cnt} c={c_cnt} {'OK' if ok_flag else 'FAIL'}",
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.0,
            (0, 255, 0) if ok_flag else (0, 0, 255),
            2,
        )
        cv2.imwrite(os.path.join(debug_dir, os.path.basename(img_file)), debug_img)

    if len(valid_files) < 5:
        print(f"[错误] 有效检测图片仅 {len(valid_files)} 张，无法手眼标定！")
        sys.exit(1)

    rms = math.sqrt(reproj_sq_sum / max(1, reproj_pt_cnt))
    print(f"[OK] 有效 ChArUco 图片: {len(valid_files)}/{len(image_files)} 张 | 重投影 RMS 误差: {rms:.3f} px")

    # 3. 加载对应机械臂位姿（优先直读 .npy）
    R_arm, t_arm = load_arm_poses(images_path, arm_pose_file, valid_files)

    # 4. 首轮五算法联算与闭环评估
    print("\n--- 第 1 轮：全量有效帧 5 算法闭环对比 ---")
    best_name, best_res = solve_best_hand_eye(R_arm, t_arm, R_t2c, t_t2c)
    if best_res is None:
        print("[错误] 所有手眼标定算法均解算失败！")
        sys.exit(1)

    # 5. 自动检测离群坏帧并做第 2 轮鲁棒重算
    keep_idx = []
    bad_frames = []
    for i, (_, img_file) in enumerate(valid_files):
        pe = best_res["pos_errs_mm"][i]
        re_deg = best_res["rot_errs_deg"][i]
        if pe > args.outlier_mm or re_deg > args.outlier_deg:
            bad_frames.append((os.path.basename(img_file), pe, re_deg))
        else:
            keep_idx.append(i)

    final_name, final_res = best_name, best_res
    if bad_frames and len(keep_idx) >= 8:
        print(f"\n[自动剔除离群坏帧] 发现 {len(bad_frames)} 帧闭环异常:")
        for fn, pe, re_deg in bad_frames:
            print(f"  - 剔除 {fn}: 板位偏差={pe:.2f}mm, 旋转偏差={re_deg:.2f}°")
        print(f"\n--- 第 2 轮：剔除坏帧后（剩余 {len(keep_idx)} 帧）鲁棒重算 ---")
        n2, r2 = solve_best_hand_eye(
            [R_arm[i] for i in keep_idx],
            [t_arm[i] for i in keep_idx],
            [R_t2c[i] for i in keep_idx],
            [t_t2c[i] for i in keep_idx],
        )
        if r2 is not None and r2["mean_mm"] <= best_res["mean_mm"]:
            final_name, final_res = n2, r2
            print(f"[OK] 采用第 2 轮鲁棒结果 ({final_name})")

    R_best, t_best = final_res["R"], final_res["t"]
    print(f"\n最终选用算法: {final_name}")
    print_physical_sanity_report(
        R_best, t_best, final_res["mean_mm"], final_res["mean_deg"]
    )

    # 6. 保存结果文件（保持与你原有 measured_data_in 输出结构完全兼容）
    CamPose = np.eye(4, dtype=np.float64)
    CamPose[:3, :3] = R_best
    CamPose[:3, 3] = t_best.flatten()
    matrices = {
        "内参矩阵": mtx,
        "畸变系数": dist,
        "旋转矩阵": R_best,
        "平移向量": t_best,
        "相机位姿": CamPose,
    }
    output_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "measured_data_in")
    save_matrices_to_txt(matrices, output_dir)
    for key, fname in (
        ("内参矩阵", "mtx.txt"),
        ("畸变系数", "dist.txt"),
        ("旋转矩阵", "rotation_matrix.txt"),
        ("平移向量", "translation_vector.txt"),
        ("相机位姿", "camera_pose.txt"),
    ):
        np.savetxt(os.path.join(output_dir, fname), matrices[key])
    print(f"[OK] 全部矩阵已保存至: {output_dir}")


if __name__ == "__main__":
    main()
