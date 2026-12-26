# coding=utf-8
"""
眼在手上手眼标定程序

功能：
1. 读取 handeye_img_pose/img 下的 img1.png, img2.png ...
2. 读取 handeye_img_pose/img/pose.txt
3. 使用 ChArUco 标定板检测 target -> camera 位姿
4. 使用机械臂末端位姿做 eye-in-hand 手眼标定
5. 输出相机相对于机械臂末端的 R、t

标定板：
calib.io_charuco_210x297_10x11_15_11_DICT_4X4
board_cols = 10
board_rows = 11
checker_size = 0.015 m
marker_size = 0.011 m
dictionary = DICT_4X4_100
"""

import os
import cv2
import numpy as np
import re

np.set_printoptions(precision=8, suppress=True)


# ==============================
# 基础参数与固定内参
# ==============================
MIN_CHARUCO_CORNERS = 15

# 对于 10x11 的 ChArUco 板，marker 数量约为 55 个，
# 因此 DICT_4X4_50 不够用，优先使用 DICT_4X4_100。
ARUCO_DICT_TYPE = cv2.aruco.DICT_5X5_100

# 【核心更新】直接引入您从 ROS 话题中获取的绝对真实的 640x480 高精度相机内参矩阵 (K)
FIXED_K = np.array([
    [606.35235596,   0.0,       321.06442261],
    [  0.0,         605.18322754, 240.63949585],
    [  0.0,           0.0,         1.0]
], dtype=np.float64)

# 开启 depth_aligned 画面对齐后，图像已由硬件去畸变，畸变系数保持全 0
FIXED_DIST = np.zeros((5, 1), dtype=np.float64)


# ==============================
# 欧拉角与位姿转换
# ==============================
def euler_angles_to_rotation_matrix(rx, ry, rz):
    """
    ZYX 欧拉角：
    R = Rz @ Ry @ Rx

    pose.txt 顺序：
    rx, ry, rz, x, y, z
    单位：
    rx, ry, rz 为弧度
    x, y, z 为米
    """
    Rx = np.array([
        [1, 0, 0],
        [0, np.cos(rx), -np.sin(rx)],
        [0, np.sin(rx),  np.cos(rx)]
    ], dtype=np.float64)

    Ry = np.array([
        [ np.cos(ry), 0, np.sin(ry)],
        [0,           1, 0],
        [-np.sin(ry), 0, np.cos(ry)]
    ], dtype=np.float64)

    Rz = np.array([
        [np.cos(rz), -np.sin(rz), 0],
        [np.sin(rz),  np.cos(rz), 0],
        [0,           0,          1]
    ], dtype=np.float64)

    R = Rz @ Ry @ Rx
    return R


def pose_to_homogeneous_matrix(pose):
    """
    pose.txt 每行格式：
    rx, ry, rz, x, y, z

    返回：
    R, t
    """
    rx, ry, rz, x, y, z = pose
    R = euler_angles_to_rotation_matrix(rx, ry, rz)
    t = np.array([x, y, z], dtype=np.float64).reshape(3, 1)
    return R, t


# ==============================
# 标定板参数
# ==============================
def init_calibration_params(
    board_cols=9,
    board_rows=14,
    checker_size=0.015,
    marker_size=0.011
):
    """
    board_cols: ChArUco 标定板横向棋盘格数量
    board_rows: ChArUco 标定板纵向棋盘格数量
    checker_size: 棋盘格边长，单位 m
    marker_size: ArUco marker 边长，单位 m
    """
    return board_cols, board_rows, checker_size, marker_size


def natural_sort_key(path):
    return [
        int(text) if text.isdigit() else text.lower()
        for text in re.split(r'(\d+)', os.path.basename(path))
    ]


# ==============================
# OpenCV ArUco / ChArUco 兼容函数
# ==============================
def get_aruco_dictionary():
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICT_TYPE)
    else:
        dictionary = cv2.aruco.Dictionary_get(ARUCO_DICT_TYPE)
    return dictionary


def create_detector_parameters():
    if hasattr(cv2.aruco, "DetectorParameters_create"):
        params = cv2.aruco.DetectorParameters_create()
    else:
        params = cv2.aruco.DetectorParameters()

    # 亚像素优化
    if hasattr(cv2.aruco, "CORNER_REFINE_SUBPIX"):
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

    # 检测参数稍微放宽
    params.adaptiveThreshWinSizeMin = 3
    params.adaptiveThreshWinSizeMax = 23
    params.adaptiveThreshWinSizeStep = 10
    params.minMarkerPerimeterRate = 0.02
    params.maxMarkerPerimeterRate = 4.0

    return params


def create_charuco_board(board_cols, board_rows, checker_size, marker_size):
    dictionary = get_aruco_dictionary()

    # OpenCV 新版本
    try:
        board = cv2.aruco.CharucoBoard(
            (board_cols, board_rows),
            checker_size,
            marker_size,
            dictionary
        )
        return board, dictionary
    except Exception:
        pass

    # OpenCV 老版本
    try:
        board = cv2.aruco.CharucoBoard_create(
            board_cols,
            board_rows,
            checker_size,
            marker_size,
            dictionary
        )
        return board, dictionary
    except Exception as e:
        raise RuntimeError("无法创建 CharucoBoard，请检查 OpenCV 是否安装 opencv-contrib-python。错误: {}".format(e))


def get_board_chessboard_corners(charuco_board):
    """
    兼容不同 OpenCV 版本，获取 Charuco 角点三维坐标。
    """
    if hasattr(charuco_board, "getChessboardCorners"):
        return charuco_board.getChessboardCorners()

    if hasattr(charuco_board, "chessboardCorners"):
        return charuco_board.chessboardCorners

    raise RuntimeError("无法获取 CharucoBoard chessboard corners，请检查 OpenCV 版本。")


# ==============================
# ChArUco 检测
# ==============================
def detect_charuco_points(gray, color_img, charuco_board, dictionary, detector_params):
    """
    返回：
    obj_pts: Nx3
    img_pts: Nx1x2
    method: 检测方法字符串
    debug_img: 可视化图像
    marker_count: marker 数量
    charuco_count: charuco 角点数量
    """
    debug_img = color_img.copy()
    marker_count = 0
    charuco_count = 0

    charuco_corners = None
    charuco_ids = None

    # 优先使用新 OpenCV 的 CharucoDetector
    if hasattr(cv2.aruco, "CharucoDetector"):
        try:
            charuco_detector = cv2.aruco.CharucoDetector(charuco_board)
            charuco_corners, charuco_ids, marker_corners, marker_ids = charuco_detector.detectBoard(gray)

            if marker_ids is not None:
                marker_count = len(marker_ids)
                cv2.aruco.drawDetectedMarkers(debug_img, marker_corners, marker_ids)

            if charuco_ids is not None:
                charuco_count = len(charuco_ids)
                if charuco_count > 0:
                    cv2.aruco.drawDetectedCornersCharuco(debug_img, charuco_corners, charuco_ids)

        except Exception as e:
            print("[Warn] CharucoDetector 检测失败，切换到旧接口:", e)
            charuco_corners = None
            charuco_ids = None

    # 老 OpenCV 接口
    if charuco_ids is None or charuco_count == 0:
        try:
            marker_corners, marker_ids, rejected = cv2.aruco.detectMarkers(
                gray,
                dictionary,
                parameters=detector_params
            )

            if marker_ids is not None and len(marker_ids) > 0:
                marker_count = len(marker_ids)
                cv2.aruco.drawDetectedMarkers(debug_img, marker_corners, marker_ids)

                retval, charuco_corners, charuco_ids = cv2.aruco.interpolateCornersCharuco(
                    marker_corners,
                    marker_ids,
                    gray,
                    charuco_board
                )

                if charuco_ids is not None:
                    charuco_count = int(retval)
                    if charuco_count > 0:
                        cv2.aruco.drawDetectedCornersCharuco(debug_img, charuco_corners, charuco_ids)

        except Exception as e:
            print("[Warn] 旧接口 detectMarkers / interpolateCornersCharuco 检测失败:", e)
            return None, None, None, debug_img, marker_count, charuco_count

    if charuco_ids is None or charuco_corners is None:
        return None, None, None, debug_img, marker_count, charuco_count

    if len(charuco_ids) < MIN_CHARUCO_CORNERS:
        return None, None, None, debug_img, marker_count, charuco_count

    # 使用 OpenCV 的 matchImagePoints
    try:
        obj_pts, img_pts = charuco_board.matchImagePoints(charuco_corners, charuco_ids)

        obj_pts = obj_pts.reshape(-1, 3).astype(np.float32)
        img_pts = img_pts.reshape(-1, 1, 2).astype(np.float32)

        return obj_pts, img_pts, "Charuco", debug_img, marker_count, charuco_count

    except Exception:
        pass

    # 如果当前 OpenCV 没有 matchImagePoints，则手动根据 id 匹配三维角点
    try:
        board_corners = get_board_chessboard_corners(charuco_board)

        obj_list = []
        img_list = []

        for i in range(len(charuco_ids)):
            idx = int(charuco_ids[i][0])
            obj_list.append(board_corners[idx])
            img_list.append(charuco_corners[i][0])

        obj_pts = np.array(obj_list, dtype=np.float32).reshape(-1, 3)
        img_pts = np.array(img_list, dtype=np.float32).reshape(-1, 1, 2)

        return obj_pts, img_pts, "CharucoManual", debug_img, marker_count, charuco_count

    except Exception as e:
        print("[Error] Charuco 角点匹配失败:", e)
        return None, None, None, debug_img, marker_count, charuco_count


# ==============================
# 保存矩阵
# ==============================
def save_matrices_to_txt(matrices_dict, filename="all"):
    current_dir = os.path.dirname(os.path.abspath(__file__))
    save_dir = os.path.join(current_dir, "measured_data_in")
    os.makedirs(save_dir, exist_ok=True)

    filepath = os.path.join(save_dir, f"{filename}.txt")

    try:
        with open(filepath, "w", encoding="utf-8") as f:
            for idx, (name, matrix) in enumerate(matrices_dict.items()):
                matrix = np.array(matrix)

                f.write(f"=== {name} ===\n")

                if matrix.ndim == 1:
                    matrix = matrix.reshape(1, -1)

                rows, cols = matrix.shape

                f.write("[\n")
                for i in range(rows):
                    f.write("[")
                    for j in range(cols):
                        f.write(repr(matrix[i, j]))
                        if j < cols - 1:
                            f.write(", ")
                    f.write("]")
                    if i < rows - 1:
                        f.write(",\n")
                    else:
                        f.write("\n")
                f.write("]")

                if idx < len(matrices_dict) - 1:
                    f.write("\n\n")

        print(f"已成功保存所有矩阵数据到：{filepath}")

    except Exception as e:
        print(f"保存文件时发生错误：{str(e)}")
        raise


# ==============================
# 相机标定（已修改：升级为固定内参解算外参流）
# ==============================
def camera_calibrate(images_path, pattern_params):
    print("++++++++++ 开始相机标定 ++++++++++++++")

    board_cols, board_rows, checker_size, marker_size = pattern_params

    charuco_board, dictionary = create_charuco_board(
        board_cols,
        board_rows,
        checker_size,
        marker_size
    )

    detector_params = create_detector_parameters()

    obj_points = []
    img_points = []
    valid_indices = []
    image_size = None

    image_files = [
        f for f in os.listdir(images_path)
        if f.lower().endswith(('.png', '.jpg', '.jpeg'))
    ]

    image_files.sort(key=natural_sort_key)
    image_files = [os.path.join(images_path, f) for f in image_files]

    if not image_files:
        print("没得图片了，退出程序...")
        return None, None, None, None, None

    debug_dir = os.path.join(images_path, "detected_debug")
    os.makedirs(debug_dir, exist_ok=True)

    print(f"找到 {len(image_files)} 张图片，开始处理...")
    print(f"当前字典: DICT_4X4_100")
    print(f"最小有效 ChArUco 角点数: {MIN_CHARUCO_CORNERS}")

    for idx, image_file in enumerate(image_files):
        print("\n--------------------------------")
        print(f"正在处理第 {idx + 1} 张图片: {image_file}")

        img = cv2.imread(image_file)

        if img is None:
            print(f"警告: 无法读取图片 {image_file}，跳过。")
            continue

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        image_size = gray.shape[::-1]

        obj_pts, corners, detect_method, debug_img, marker_count, charuco_count = detect_charuco_points(
            gray,
            img,
            charuco_board,
            dictionary,
            detector_params
        )

        debug_name = os.path.basename(image_file)
        debug_path = os.path.join(debug_dir, debug_name)

        # 在图像上写检测数量
        text = "markers={} charuco={} {}".format(
            marker_count,
            charuco_count,
            "OK" if obj_pts is not None else "FAIL"
        )

        color = (0, 255, 0) if obj_pts is not None else (0, 0, 255)

        cv2.putText(
            debug_img,
            text,
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.0,
            color,
            2
        )

        cv2.imwrite(debug_path, debug_img)

        print(f"marker 数量: {marker_count}")
        print(f"charuco 角点数量: {charuco_count}")
        print(f"debug 图像: {debug_path}")

        if obj_pts is not None:
            obj_points.append(obj_pts)
            img_points.append(corners)
            valid_indices.append(idx)

            print(f"检测成功({detect_method})，角点数量: {len(corners)}")
        else:
            print(f"警告: 图片 {image_file} ChArUco 角点不足，跳过。")

    if not obj_points:
        print("错误: 没有找到任何有效的标定点。")
        return None, None, None, None, None

    print("\n有效图片数量:", len(obj_points))

    if len(obj_points) < 8:
        print("警告: 有效图片少于 8 张，标定结果可能不稳定。建议至少 15~25 张。")

    # 【核心重构区域】锁定固定高精内参，直接使用 solvePnP 替代不稳定的 cv2.calibrateCamera 自计算
    mtx = FIXED_K
    dist = FIXED_DIST

    R_target2cam = []
    tvecs = []
    
    print("\n[INFO] 已成功锁定固定高精内参，正在通过 solvePnP 闭环计算每帧标定板外参...")
    for i, (obj_pts, img_pts) in enumerate(zip(obj_points, img_points)):
        success, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, mtx, dist)
        if not success:
            print(f"错误: 第 {i+1} 帧图像标定板外参 solvePnP 解算失败！")
            return None, None, None, None, None
        
        tvecs.append(tvec)
        R, _ = cv2.Rodrigues(rvec)
        R_target2cam.append(R)

    # 配合已知内参计算精确的重投影误差 (RMS) 
    total_error = 0
    total_points = 0
    for obj_pts, img_pts, R_mat, tvec in zip(obj_points, img_points, R_target2cam, tvecs):
        rvec, _ = cv2.Rodrigues(R_mat)
        img_points2, _ = cv2.projectPoints(obj_pts, rvec, tvec, mtx, dist)
        error = cv2.norm(img_pts, img_points2, cv2.NORM_L2)
        total_error += error * error
        total_points += len(img_pts)
    ret = np.sqrt(total_error / total_points)

    print("\n内参矩阵 (已锁定标准话题输入):")
    print(mtx)

    print("\n畸变系数 (已锁定对齐去畸变流):")
    print(dist)

    print("\n基于固定内参的精确重投影 RMS 误差 (单位: 像素):")
    print(ret)

    print("++++++++++ 相机标定/外参计算完成 ++++++++++++++")

    return R_target2cam, tvecs, mtx, dist, valid_indices


# ==============================
# 机械臂位姿读取
# ==============================
def process_arm_pose(arm_pose_file, valid_indices=None):
    """
    pose.txt 每行格式：
    rx, ry, rz, x, y, z

    注意：
    这里默认 pose.txt 里面保存的是 base -> gripper 的末端位姿。
    OpenCV calibrateHandEye 的 R_gripper2base / t_gripper2base
    实际上就是 gripper 在 base 下的位姿。
    """

    R_arm = []
    t_arm = []

    try:
        with open(arm_pose_file, "r", encoding="utf-8") as f:
            all_lines = f.readlines()

        if valid_indices is not None:
            selected_lines = [
                (idx + 1, all_lines[idx])
                for idx in valid_indices
                if idx < len(all_lines)
            ]
        else:
            selected_lines = list(enumerate(all_lines, 1))

        for line_num, line in selected_lines:
            try:
                values = [float(v.strip()) for v in line.strip().split(',')]

                if len(values) != 6:
                    print(f"警告: 第{line_num}行数据格式错误，期望6个值，实际有{len(values)}个值")
                    continue

                R, t = pose_to_homogeneous_matrix(values)

                R_arm.append(R)
                t_arm.append(t)

            except ValueError as e:
                print(f"警告: 第{line_num}行数据转换失败: {e}")
                continue

    except FileNotFoundError:
        print(f"错误: 找不到位姿文件 {arm_pose_file}")
        return [], []

    except Exception as e:
        print(f"错误: 处理位姿文件时发生异常: {e}")
        return [], []

    if not R_arm:
        print("错误: 没有读取到任何有效的位姿数据")
    else:
        print(f"成功读取了 {len(R_arm)} 组位姿数据")

    return R_arm, t_arm


# ==============================
# 手眼标定
# ==============================
def hand_eye_calibrate(images_path, arm_pose_file, pattern_params):
    R_target2cam, tvecs, camera_matrix, dist_coeffs, valid_indices = camera_calibrate(
        images_path,
        pattern_params
    )

    if R_target2cam is None:
        return None, None, None, None

    R_arm, t_arm = process_arm_pose(
        arm_pose_file=arm_pose_file,
        valid_indices=valid_indices
    )

    if not R_arm or not t_arm:
        return None, None, None, None

    if len(R_arm) != len(R_target2cam):
        print(f"错误: 位姿数据数量({len(R_arm)})与有效图片数量({len(R_target2cam)})不匹配")
        return None, None, None, None

    if len(R_arm) < 8:
        print("警告: 手眼标定有效数据少于 8 组，结果可能不稳定。建议至少 15~25 组。")

    print("\n++++++++++ 开始手眼标定 ++++++++++++++")
    print("有效数据组数:", len(R_arm))

    methods = {
        "TSAI": cv2.CALIB_HAND_EYE_TSAI,
        "PARK": cv2.CALIB_HAND_EYE_PARK,
        "HORAUD": cv2.CALIB_HAND_EYE_HORAUD,
        "ANDREFF": cv2.CALIB_HAND_EYE_ANDREFF,
        "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS
    }

    results = {}

    for method_name, method_id in methods.items():
        try:
            R, t = cv2.calibrateHandEye(
                R_arm,
                t_arm,
                R_target2cam,
                tvecs,
                method=method_id
            )

            if np.any(np.isnan(R)) or np.any(np.isnan(t)):
                print(f"[{method_name}] 结果存在 NaN，跳过")
                continue

            if np.allclose(R, np.eye(3)) and np.allclose(t, 0):
                print(f"[{method_name}] 返回单位矩阵，跳过")
                continue

            results[method_name] = (R, t)

            print(f"\n[{method_name}]")
            print("R:")
            print(R)
            print("t:")
            print(t.flatten())

        except Exception as e:
            print(f"[{method_name}] 手眼标定失败: {e}")

    if not results:
        print("错误: 所有手眼标定方法均失败。")
        return None, None, None, None

    # 默认采用 PARK，与原代码保持一置
    if "PARK" in results:
        R_best, t_best = results["PARK"]
        print("\n最终采用方法: PARK")
    else:
        first_key = list(results.keys())[0]
        R_best, t_best = results[first_key]
        print("\n最终采用方法:", first_key)

    print("+++++++++++ 手眼标定完成 +++++++++++++++")

    return R_best, t_best, camera_matrix, dist_coeffs


# ==============================
# 主程序
# ==============================
if __name__ == "__main__":
    pattern_params = init_calibration_params(
        board_cols=9,
        board_rows=14,
        checker_size=0.015,
        marker_size=0.011
    )

    data_dir = '/home/mina/mina/UnitreeZ1_Calib-main/handeye_img_pose'
    images_path = os.path.join(data_dir, 'img')
    arm_pose_file = os.path.join(images_path, 'pose.txt')

    if not os.path.exists(images_path):
        print(f"错误: 图片文件夹 {images_path} 不存在")
        exit(1)

    if not os.path.exists(arm_pose_file):
        print(f"错误: 位姿文件 {arm_pose_file} 不存在")
        exit(1)

    R, t, mtx, dist = hand_eye_calibrate(
        images_path,
        arm_pose_file,
        pattern_params
    )

    if R is not None and t is not None:
        print("\n========== 最终结果 ==========")

        print("旋转矩阵 R:")
        print(R)

        print("平移向量 t:")
        print(t)

        CamPose = np.eye(4)
        CamPose[:3, :3] = R
        CamPose[:3, 3] = t.flatten()

        print("相机位姿齐次矩阵:")
        print(CamPose)

        matrices = {
            "内参矩阵": mtx,
            "畸变系数": dist,
            "旋转矩阵": R,
            "平移向量": t,
            "相机位姿": CamPose
        }

        try:
            save_matrices_to_txt(matrices)

            current_dir = os.path.dirname(os.path.abspath(__file__))
            output_dir = os.path.join(current_dir, 'measured_data_in')
            os.makedirs(output_dir, exist_ok=True)

            filename_map = {
                "内参矩阵": "mtx.txt",
                "畸变系数": "dist.txt",
                "旋转矩阵": "rotation_matrix.txt",
                "平移向量": "translation_vector.txt",
                "相机位姿": "camera_pose.txt"
            }

            for name, matrix in matrices.items():
                np.savetxt(
                    os.path.join(output_dir, filename_map[name]),
                    matrix
                )

            print("\n所有矩阵数据已成功保存到:")
            print(output_dir)

        except Exception as e:
            print(f"保存数据时发生错误：{str(e)}")

    else:
        print("标定失败，无法保存结果")