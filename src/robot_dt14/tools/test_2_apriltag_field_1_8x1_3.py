#!/usr/bin/env python3
"""
Tes lapangan 1.8 m x 1.3 m dengan dua AprilTag, tanpa ROS.

AprilTag family:
    tag36h11

Default tag:
    ID 1 = sudut kiri atas rectangle
    ID 2 = sudut kanan bawah rectangle
    ID 3 = robot

Konsep:
- Pusat ID 1 dan ID 2 menjadi dua ujung diagonal rectangle.
- Rectangle selalu mempertahankan rasio 1.8 : 1.3.
- Saat ID 2 dipindahkan secara diagonal, rectangle membesar, mengecil,
  atau berputar sambil mempertahankan rasio tersebut.
- Posisi ID 3 dikonversi menjadi koordinat meter pada lapangan.

Kontrol:
    Q = keluar
    M = membalik susunan sisi rectangle jika orientasinya terbalik
"""

import argparse
import math
import sys
import time
from typing import Dict, Tuple

import cv2
import numpy as np


FIELD_WIDTH_M = 1.8
FIELD_HEIGHT_M = 1.3


def parse_args():
    parser = argparse.ArgumentParser(
        description="Tes rectangle rasio 1.8:1.3 dengan dua AprilTag"
    )
    parser.add_argument("--camera", type=int, default=0)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--top-left-id", type=int, default=1)
    parser.add_argument("--bottom-right-id", type=int, default=2)
    parser.add_argument("--robot-id", type=int, default=3)
    parser.add_argument(
        "--front-edge",
        type=int,
        choices=[0, 1, 2, 3],
        default=1,
        help="Sisi tag robot yang dianggap sebagai arah depan",
    )
    parser.add_argument(
        "--grid-size",
        type=float,
        default=0.1,
        help="Ukuran grid dalam meter, default 0.1 m",
    )
    parser.add_argument(
        "--mirror",
        action="store_true",
        help="Balik susunan sisi rectangle saat program mulai",
    )
    return parser.parse_args()


def create_detector():
    if not hasattr(cv2, "aruco"):
        raise RuntimeError(
            "cv2.aruco tidak tersedia. Install dengan:\n"
            "sudo apt install python3-opencv libopencv-contrib-dev"
        )

    aruco = cv2.aruco
    dictionary_id = aruco.DICT_APRILTAG_36h11

    if hasattr(aruco, "Dictionary_get"):
        dictionary = aruco.Dictionary_get(dictionary_id)
    else:
        dictionary = aruco.getPredefinedDictionary(dictionary_id)

    if hasattr(aruco, "DetectorParameters_create"):
        parameters = aruco.DetectorParameters_create()
    else:
        parameters = aruco.DetectorParameters()

    if hasattr(parameters, "cornerRefinementMethod"):
        parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
    if hasattr(parameters, "minMarkerPerimeterRate"):
        parameters.minMarkerPerimeterRate = 0.015
    if hasattr(parameters, "adaptiveThreshWinSizeMin"):
        parameters.adaptiveThreshWinSizeMin = 3
    if hasattr(parameters, "adaptiveThreshWinSizeMax"):
        parameters.adaptiveThreshWinSizeMax = 53
    if hasattr(parameters, "adaptiveThreshWinSizeStep"):
        parameters.adaptiveThreshWinSizeStep = 4

    return dictionary, parameters


def marker_center(corners: np.ndarray) -> np.ndarray:
    return corners.reshape(4, 2).astype(np.float32).mean(axis=0)


def rotate_vector(vector: np.ndarray, angle_rad: float) -> np.ndarray:
    cosine = math.cos(angle_rad)
    sine = math.sin(angle_rad)

    rotation = np.array(
        [[cosine, -sine], [sine, cosine]],
        dtype=np.float32,
    )
    return rotation @ vector


def construct_ratio_rectangle(
    top_left: np.ndarray,
    bottom_right: np.ndarray,
    mirror: bool,
) -> np.ndarray:
    """
    Membentuk empat sudut rectangle dari dua ujung diagonal.

    Hasil urutan:
        0 = top-left
        1 = top-right
        2 = bottom-right
        3 = bottom-left
    """
    diagonal = bottom_right - top_left
    diagonal_length = float(np.linalg.norm(diagonal))

    if diagonal_length < 10.0:
        raise ValueError("Jarak antara ID 1 dan ID 2 terlalu dekat")

    diagonal_unit = diagonal / diagonal_length

    physical_diagonal = math.hypot(FIELD_WIDTH_M, FIELD_HEIGHT_M)

    width_px = (
        diagonal_length * FIELD_WIDTH_M / physical_diagonal
    )
    height_px = (
        diagonal_length * FIELD_HEIGHT_M / physical_diagonal
    )

    # Sudut antara diagonal dan sisi panjang rectangle.
    alpha = math.atan2(FIELD_HEIGHT_M, FIELD_WIDTH_M)

    direction = 1.0 if mirror else -1.0
    width_unit = rotate_vector(
        diagonal_unit,
        direction * alpha,
    )

    width_vector = width_unit * width_px
    height_vector = diagonal - width_vector

    # Menjaga panjang sisi hasil tetap konsisten akibat error numerik.
    height_norm = float(np.linalg.norm(height_vector))
    if height_norm > 0.0:
        height_vector *= height_px / height_norm

    calculated_bottom_right = (
        top_left + width_vector + height_vector
    )

    # Koreksi kecil agar sudut diagonal terakhir tepat pada pusat ID 2.
    correction = bottom_right - calculated_bottom_right
    width_vector += correction * 0.5
    height_vector += correction * 0.5

    top_right = top_left + width_vector
    bottom_left = top_left + height_vector

    return np.array(
        [
            top_left,
            top_right,
            bottom_right,
            bottom_left,
        ],
        dtype=np.float32,
    )


def create_pixel_to_field_transform(
    rectangle: np.ndarray,
) -> np.ndarray:
    """
    Membuat transformasi piksel ke koordinat lapangan.

    Koordinat:
        kiri bawah  = (0.0, 0.0)
        kanan bawah = (1.8, 0.0)
        kiri atas   = (0.0, 1.3)
        kanan atas  = (1.8, 1.3)
    """
    destination = np.array(
        [
            [0.0, FIELD_HEIGHT_M],
            [FIELD_WIDTH_M, FIELD_HEIGHT_M],
            [FIELD_WIDTH_M, 0.0],
            [0.0, 0.0],
        ],
        dtype=np.float32,
    )

    return cv2.getPerspectiveTransform(rectangle, destination)


def transform_point(
    point: np.ndarray,
    transform: np.ndarray,
) -> Tuple[float, float]:
    source = np.array(
        [[[float(point[0]), float(point[1])]]],
        dtype=np.float32,
    )

    result = cv2.perspectiveTransform(source, transform)[0, 0]

    return float(result[0]), float(result[1])


def draw_ratio_grid(
    frame: np.ndarray,
    rectangle: np.ndarray,
    grid_size_m: float,
) -> None:
    top_left, top_right, bottom_right, bottom_left = rectangle

    vertical_divisions = max(
        1,
        int(round(FIELD_WIDTH_M / grid_size_m)),
    )
    horizontal_divisions = max(
        1,
        int(round(FIELD_HEIGHT_M / grid_size_m)),
    )

    # Garis vertikal: dari sisi atas ke sisi bawah.
    for index in range(1, vertical_divisions):
        ratio = index / vertical_divisions

        point_top = (
            top_left * (1.0 - ratio)
            + top_right * ratio
        )
        point_bottom = (
            bottom_left * (1.0 - ratio)
            + bottom_right * ratio
        )

        cv2.line(
            frame,
            tuple(np.round(point_top).astype(int)),
            tuple(np.round(point_bottom).astype(int)),
            (120, 120, 120),
            1,
        )

    # Garis horizontal: dari sisi kiri ke sisi kanan.
    for index in range(1, horizontal_divisions):
        ratio = index / horizontal_divisions

        point_left = (
            top_left * (1.0 - ratio)
            + bottom_left * ratio
        )
        point_right = (
            top_right * (1.0 - ratio)
            + bottom_right * ratio
        )

        cv2.line(
            frame,
            tuple(np.round(point_left).astype(int)),
            tuple(np.round(point_right).astype(int)),
            (120, 120, 120),
            1,
        )


def draw_rectangle(
    frame: np.ndarray,
    rectangle: np.ndarray,
    grid_size_m: float,
) -> None:
    points = np.round(rectangle).astype(np.int32)

    cv2.polylines(
        frame,
        [points],
        True,
        (255, 0, 255),
        3,
        cv2.LINE_AA,
    )

    draw_ratio_grid(frame, rectangle, grid_size_m)

    labels = [
        "(0.0, 1.3)",
        "(1.8, 1.3)",
        "(1.8, 0.0)",
        "(0.0, 0.0)",
    ]

    for point, label in zip(points, labels):
        cv2.circle(
            frame,
            tuple(point),
            7,
            (255, 0, 255),
            -1,
        )
        cv2.putText(
            frame,
            label,
            (int(point[0]) + 8, int(point[1]) - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (255, 0, 255),
            2,
            cv2.LINE_AA,
        )


def robot_yaw_from_tag(
    corners: np.ndarray,
    front_edge: int,
    transform: np.ndarray,
) -> Tuple[float, np.ndarray, np.ndarray]:
    points = corners.reshape(4, 2).astype(np.float32)
    center = points.mean(axis=0)

    edge_start = front_edge
    edge_end = (front_edge + 1) % 4
    front_midpoint = (
        points[edge_start] + points[edge_end]
    ) * 0.5

    center_x, center_y = transform_point(center, transform)
    front_x, front_y = transform_point(front_midpoint, transform)

    yaw_rad = math.atan2(
        front_y - center_y,
        front_x - center_x,
    )

    return math.degrees(yaw_rad), center, front_midpoint


def main():
    args = parse_args()

    try:
        dictionary, parameters = create_detector()
    except RuntimeError as error:
        print(f"ERROR: {error}")
        return 1

    camera = cv2.VideoCapture(args.camera)

    if not camera.isOpened():
        print(
            f"ERROR: Kamera index {args.camera} tidak bisa dibuka. "
            "Coba --camera 1 atau --camera 2."
        )
        return 1

    camera.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)

    mirror = args.mirror
    previous_time = time.perf_counter()

    print("Tes rectangle dua AprilTag aktif")
    print("Family          : tag36h11")
    print(f"Sudut kiri atas : ID {args.top_left_id}")
    print(f"Sudut kanan bawah: ID {args.bottom_right_id}")
    print(f"Robot           : ID {args.robot_id}")
    print("Ukuran lapangan : 1.8 m x 1.3 m")
    print("Rasio rectangle : 1.8 : 1.3")
    print("Q = keluar, M = balik orientasi rectangle")

    while True:
        success, frame = camera.read()

        if not success or frame is None:
            print("WARNING: Frame kamera gagal dibaca")
            time.sleep(0.05)
            continue

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        gray = np.ascontiguousarray(gray)

        corners, ids, _ = cv2.aruco.detectMarkers(
            gray,
            dictionary,
            parameters=parameters,
        )

        detections: Dict[int, np.ndarray] = {}
        detected_ids = []

        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            for marker_corners, marker_id_array in zip(corners, ids):
                marker_id = int(marker_id_array[0])
                detections[marker_id] = marker_corners
                detected_ids.append(marker_id)

                center = marker_center(marker_corners)
                center_int = tuple(np.round(center).astype(int))

                cv2.circle(
                    frame,
                    center_int,
                    5,
                    (0, 255, 0),
                    -1,
                )
                cv2.putText(
                    frame,
                    f"ID {marker_id}",
                    (center_int[0] + 8, center_int[1] - 8),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.58,
                    (0, 255, 0),
                    2,
                    cv2.LINE_AA,
                )

        rectangle_ready = (
            args.top_left_id in detections
            and args.bottom_right_id in detections
        )

        if rectangle_ready:
            top_left_center = marker_center(
                detections[args.top_left_id]
            )
            bottom_right_center = marker_center(
                detections[args.bottom_right_id]
            )

            try:
                rectangle = construct_ratio_rectangle(
                    top_left_center,
                    bottom_right_center,
                    mirror,
                )

                transform = create_pixel_to_field_transform(
                    rectangle
                )

                draw_rectangle(
                    frame,
                    rectangle,
                    args.grid_size,
                )

                diagonal_px = float(
                    np.linalg.norm(
                        bottom_right_center - top_left_center
                    )
                )

                cv2.putText(
                    frame,
                    "FIELD 1.80 m x 1.30 m",
                    (
                        int(rectangle[0][0]),
                        max(25, int(rectangle[0][1]) - 18),
                    ),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.72,
                    (255, 0, 255),
                    2,
                    cv2.LINE_AA,
                )

                cv2.putText(
                    frame,
                    f"Diagonal kontrol: {diagonal_px:.1f} px | "
                    f"mirror={mirror}",
                    (15, 92),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.58,
                    (255, 0, 255),
                    2,
                    cv2.LINE_AA,
                )

                if args.robot_id in detections:
                    robot_corners = detections[args.robot_id]
                    robot_center = marker_center(robot_corners)

                    robot_x, robot_y = transform_point(
                        robot_center,
                        transform,
                    )

                    yaw_deg, center_px, front_px = (
                        robot_yaw_from_tag(
                            robot_corners,
                            args.front_edge,
                            transform,
                        )
                    )

                    center_int = tuple(
                        np.round(center_px).astype(int)
                    )
                    front_int = tuple(
                        np.round(front_px).astype(int)
                    )

                    cv2.arrowedLine(
                        frame,
                        center_int,
                        front_int,
                        (0, 0, 255),
                        3,
                        tipLength=0.28,
                    )

                    inside = (
                        0.0 <= robot_x <= FIELD_WIDTH_M
                        and 0.0 <= robot_y <= FIELD_HEIGHT_M
                    )

                    status = "INSIDE" if inside else "OUTSIDE"
                    color = (
                        (0, 255, 0)
                        if inside
                        else (0, 0, 255)
                    )

                    cv2.putText(
                        frame,
                        f"ROBOT ID {args.robot_id}: "
                        f"x={robot_x:.3f} m  "
                        f"y={robot_y:.3f} m  "
                        f"yaw={yaw_deg:.1f} deg  {status}",
                        (
                            max(10, center_int[0] - 230),
                            center_int[1] + 45,
                        ),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.65,
                        color,
                        2,
                        cv2.LINE_AA,
                    )

            except ValueError as error:
                cv2.putText(
                    frame,
                    str(error),
                    (15, 95),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (0, 0, 255),
                    2,
                    cv2.LINE_AA,
                )
        else:
            missing = []

            if args.top_left_id not in detections:
                missing.append(args.top_left_id)

            if args.bottom_right_id not in detections:
                missing.append(args.bottom_right_id)

            cv2.putText(
                frame,
                f"Menunggu tag diagonal ID: {missing}",
                (15, 95),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.68,
                (0, 0, 255),
                2,
                cv2.LINE_AA,
            )

        current_time = time.perf_counter()
        elapsed = current_time - previous_time
        previous_time = current_time
        fps = 1.0 / elapsed if elapsed > 0.0 else 0.0

        cv2.putText(
            frame,
            f"AprilTag tag36h11 | IDs: {sorted(detected_ids)}",
            (15, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.68,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )

        cv2.putText(
            frame,
            f"FPS: {fps:.1f} | Q: keluar | M: mirror",
            (15, 60),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.63,
            (255, 255, 0),
            2,
            cv2.LINE_AA,
        )

        cv2.imshow(
            "Rectangle AprilTag 1.8 x 1.3 m",
            frame,
        )

        key = cv2.waitKey(1) & 0xFF

        if key == ord("q"):
            break

        if key == ord("m"):
            mirror = not mirror
            print(f"Mirror rectangle: {mirror}")

    camera.release()
    cv2.destroyAllWindows()

    return 0


if __name__ == "__main__":
    sys.exit(main())
