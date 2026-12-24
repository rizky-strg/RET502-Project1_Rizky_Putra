#!/usr/bin/env python3
"""Standalone AprilTag-calibrated HSV preview.

Only pixels inside the 1.8 x 1.3 m rectangle constructed from AprilTag IDs 1
(top-left) and 2 (bottom-right) are analysed. AprilTag ID 3 defines a robot
exclusion zone, so red components on the robot body are ignored.
"""

import argparse
import math
from typing import Dict, Optional, Sequence, Tuple

import cv2
import numpy as np


FIELD_WIDTH_M = 1.8
FIELD_HEIGHT_M = 1.3
RECT_W = 700
RECT_H = 600
FIELD_MARGIN_M = 0.025
ROBOT_RED_EXCLUSION_M = 0.04
ROBOT_WHITE_EXCLUSION_M = 0.10


def circularity(contour: np.ndarray) -> float:
    area = float(cv2.contourArea(contour))
    perimeter = float(cv2.arcLength(contour, True))
    if area <= 0.0 or perimeter <= 0.0:
        return 0.0
    return 4.0 * math.pi * area / (perimeter * perimeter)


def marker_map(corners: Sequence[np.ndarray], ids: Optional[np.ndarray]) -> Dict[int, np.ndarray]:
    result: Dict[int, np.ndarray] = {}
    if ids is None:
        return result
    for marker_corners, marker_id in zip(corners, ids.flatten()):
        result[int(marker_id)] = marker_corners.reshape(4, 2).astype(np.float32)
    return result


def construct_ratio_rectangle(
    top_left: np.ndarray,
    bottom_right: np.ndarray,
    mirror: bool,
) -> np.ndarray:
    top_left = np.asarray(top_left, dtype=np.float32)
    bottom_right = np.asarray(bottom_right, dtype=np.float32)
    diagonal = bottom_right - top_left
    diagonal_length = float(np.linalg.norm(diagonal))
    if diagonal_length < 10.0:
        raise ValueError('Diagonal AprilTag terlalu pendek')

    physical_diagonal = math.hypot(FIELD_WIDTH_M, FIELD_HEIGHT_M)
    width_length = diagonal_length * FIELD_WIDTH_M / physical_diagonal
    diagonal_angle = math.atan2(float(diagonal[1]), float(diagonal[0]))
    alpha = math.atan2(FIELD_HEIGHT_M, FIELD_WIDTH_M)
    side = 1.0 if mirror else -1.0
    width_angle = diagonal_angle + side * alpha

    width_vector = np.asarray(
        [math.cos(width_angle), math.sin(width_angle)], dtype=np.float32
    ) * width_length
    height_vector = diagonal - width_vector
    top_right = top_left + width_vector
    bottom_left = top_left + height_vector
    return np.asarray(
        [top_left, top_right, bottom_right, bottom_left], dtype=np.float32
    )


class FieldHsvDetector:
    def __init__(self, mirror: bool = False) -> None:
        dictionary_id = cv2.aruco.DICT_APRILTAG_36h11
        if hasattr(cv2.aruco, 'Dictionary_get'):
            self.dictionary = cv2.aruco.Dictionary_get(dictionary_id)
        else:
            self.dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)

        if hasattr(cv2.aruco, 'DetectorParameters_create'):
            self.parameters = cv2.aruco.DetectorParameters_create()
        else:
            self.parameters = cv2.aruco.DetectorParameters()

        if hasattr(self.parameters, 'cornerRefinementMethod'):
            self.parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        if hasattr(self.parameters, 'minMarkerPerimeterRate'):
            self.parameters.minMarkerPerimeterRate = 0.005
        if hasattr(self.parameters, 'adaptiveThreshWinSizeMax'):
            self.parameters.adaptiveThreshWinSizeMax = 83

        self.detector = None
        if not hasattr(cv2.aruco, 'detectMarkers') and hasattr(cv2.aruco, 'ArucoDetector'):
            self.detector = cv2.aruco.ArucoDetector(self.dictionary, self.parameters)

        self.mirror = mirror
        self.homography: Optional[np.ndarray] = None
        self.raw_field_polygon: Optional[np.ndarray] = None

    def reset(self) -> None:
        self.homography = None
        self.raw_field_polygon = None

    def detect(self, gray: np.ndarray):
        gray = np.ascontiguousarray(gray, dtype=np.uint8)
        if hasattr(cv2.aruco, 'detectMarkers'):
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.dictionary, parameters=self.parameters
            )
        elif self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            raise RuntimeError('OpenCV AprilTag detector API tidak tersedia')
        return corners, ids

    def detect_upscaled(self, gray: np.ndarray, scale: float = 2.0):
        enlarged = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
        corners, ids = self.detect(enlarged)
        scaled = [corner.astype(np.float32) / scale for corner in corners]
        return scaled, ids

    @staticmethod
    def transform_markers(markers: Dict[int, np.ndarray], h: np.ndarray) -> Dict[int, np.ndarray]:
        result: Dict[int, np.ndarray] = {}
        for marker_id, polygon in markers.items():
            result[marker_id] = cv2.perspectiveTransform(
                polygon.reshape(1, 4, 2), h
            ).reshape(4, 2)
        return result

    @staticmethod
    def clear_tags_and_robot(
        mask: np.ndarray,
        markers: Dict[int, np.ndarray],
        robot_radius_m: float,
    ) -> np.ndarray:
        cleaned = mask.copy()
        clear = np.zeros_like(cleaned)

        for polygon in markers.values():
            cv2.fillConvexPoly(clear, np.round(polygon).astype(np.int32), 255)
        clear = cv2.dilate(
            clear,
            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (31, 31)),
        )

        robot = markers.get(3)
        if robot is not None:
            robot_mask = np.zeros_like(cleaned)
            cv2.fillConvexPoly(robot_mask, np.round(robot).astype(np.int32), 255)
            rx = max(8, int(robot_radius_m / FIELD_WIDTH_M * RECT_W))
            ry = max(8, int(robot_radius_m / FIELD_HEIGHT_M * RECT_H))
            robot_mask = cv2.dilate(
                robot_mask,
                cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * rx + 1, 2 * ry + 1)),
            )
            clear = cv2.bitwise_or(clear, robot_mask)

        cleaned[clear > 0] = 0
        return cleaned

    @staticmethod
    def field_roi() -> np.ndarray:
        roi = np.zeros((RECT_H, RECT_W), dtype=np.uint8)
        mx = max(1, int(FIELD_MARGIN_M / FIELD_WIDTH_M * RECT_W))
        my = max(1, int(FIELD_MARGIN_M / FIELD_HEIGHT_M * RECT_H))
        cv2.rectangle(roi, (mx, my), (RECT_W - 1 - mx, RECT_H - 1 - my), 255, -1)
        return roi

    def process(self, frame: np.ndarray):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids = self.detect(gray)
        raw_markers = marker_map(corners, ids)

        if self.homography is None and (1 not in raw_markers or 2 not in raw_markers):
            corners_2x, ids_2x = self.detect_upscaled(gray)
            for marker_id, polygon in marker_map(corners_2x, ids_2x).items():
                raw_markers.setdefault(marker_id, polygon)

        if self.homography is None and 1 in raw_markers and 2 in raw_markers:
            tl = np.mean(raw_markers[1], axis=0)
            br = np.mean(raw_markers[2], axis=0)
            self.raw_field_polygon = construct_ratio_rectangle(tl, br, self.mirror)
            dst = np.asarray(
                [[0, 0], [RECT_W - 1, 0], [RECT_W - 1, RECT_H - 1], [0, RECT_H - 1]],
                dtype=np.float32,
            )
            self.homography = cv2.getPerspectiveTransform(self.raw_field_polygon, dst)

        if self.homography is None or self.raw_field_polygon is None:
            waiting = frame.copy()
            cv2.aruco.drawDetectedMarkers(waiting, corners, ids)
            missing = [marker_id for marker_id in (1, 2) if marker_id not in raw_markers]
            cv2.putText(
                waiting,
                f'WAITING FIELD TAGS {missing} | detected={sorted(raw_markers)}',
                (12, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (0, 0, 255),
                2,
            )
            zero = np.zeros(frame.shape[:2], dtype=np.uint8)
            return waiting, zero, zero

        raw_roi = np.zeros(frame.shape[:2], dtype=np.uint8)
        cv2.fillConvexPoly(raw_roi, np.round(self.raw_field_polygon).astype(np.int32), 255)
        masked_raw = cv2.bitwise_and(frame, frame, mask=raw_roi)
        top = cv2.warpPerspective(
            masked_raw,
            self.homography,
            (RECT_W, RECT_H),
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=(0, 0, 0),
        )

        markers = self.transform_markers(raw_markers, self.homography)
        top_gray = cv2.cvtColor(top, cv2.COLOR_BGR2GRAY)
        top_corners, top_ids = self.detect(top_gray)
        for marker_id, polygon in marker_map(top_corners, top_ids).items():
            markers.setdefault(marker_id, polygon)

        hsv = cv2.cvtColor(top, cv2.COLOR_BGR2HSV)
        roi = self.field_roi()

        white = cv2.inRange(
            hsv,
            np.array([0, 0, 145], dtype=np.uint8),
            np.array([180, 90, 255], dtype=np.uint8),
        )
        white = cv2.bitwise_and(white, roi)
        white = cv2.morphologyEx(white, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        white = cv2.morphologyEx(white, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        white = self.clear_tags_and_robot(white, markers, ROBOT_WHITE_EXCLUSION_M)

        red = cv2.bitwise_or(
            cv2.inRange(
                hsv,
                np.array([0, 100, 35], dtype=np.uint8),
                np.array([12, 255, 255], dtype=np.uint8),
            ),
            cv2.inRange(
                hsv,
                np.array([168, 100, 35], dtype=np.uint8),
                np.array([180, 255, 255], dtype=np.uint8),
            ),
        )
        red = cv2.bitwise_and(red, roi)
        red = cv2.morphologyEx(red, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        red = cv2.morphologyEx(red, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        red = self.clear_tags_and_robot(red, markers, ROBOT_RED_EXCLUSION_M)

        output = top.copy()
        white_count = 0
        red_count = 0

        contours, _ = cv2.findContours(white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []
        for contour in contours:
            area = float(cv2.contourArea(contour))
            shape = circularity(contour)
            center, radius = cv2.minEnclosingCircle(contour)
            if 700.0 <= area <= 10000.0 and shape >= 0.60 and 15.0 <= radius <= 70.0:
                candidates.append((area, contour, center, radius))
        if candidates:
            _, contour, center, _ = max(candidates, key=lambda item: item[0])
            cv2.drawContours(output, [contour], -1, (255, 255, 0), 3)
            cv2.putText(
                output,
                'TARGET WHITE',
                (int(center[0]) + 8, int(center[1]) - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (255, 255, 255),
                2,
            )
            white_count = 1

        contours, _ = cv2.findContours(red, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        valid_red = []
        for contour in contours:
            area = float(cv2.contourArea(contour))
            if 180.0 <= area <= 3000.0 and circularity(contour) >= 0.55:
                valid_red.append(contour)
        valid_red.sort(key=lambda c: cv2.boundingRect(c)[0])

        for index, contour in enumerate(valid_red):
            moments = cv2.moments(contour)
            if moments['m00'] <= 0.0:
                continue
            cx = int(moments['m10'] / moments['m00'])
            cy = int(moments['m01'] / moments['m00'])
            cv2.drawContours(output, [contour], -1, (0, 0, 255), 3)
            cv2.putText(
                output,
                f'R{index + 1}',
                (cx + 6, cy - 6),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 0, 255),
                2,
            )
            red_count += 1

        roi_contours, _ = cv2.findContours(roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(output, roi_contours, -1, (255, 255, 0), 2)
        cv2.putText(
            output,
            f'WHITE={white_count} RED={red_count} | ROI=TAG[1,2] ROBOT=TAG3 | R=reset Q=keluar',
            (12, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 255, 255),
            2,
        )
        return output, white, red


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--image', type=str, default='')
    parser.add_argument('--mirror', action='store_true')
    args = parser.parse_args()

    detector = FieldHsvDetector(mirror=args.mirror)

    if args.image:
        frame = cv2.imread(args.image)
        if frame is None:
            raise SystemExit(f'Gagal membaca gambar: {args.image}')
        output, white, red = detector.process(frame)
        cv2.imshow('HSV Field ROI', output)
        cv2.imshow('White mask - field only', white)
        cv2.imshow('Red mask - field only', red)
        cv2.waitKey(0)
        return

    camera = cv2.VideoCapture(args.camera)
    if not camera.isOpened():
        raise SystemExit(f'Kamera {args.camera} tidak dapat dibuka')

    while True:
        ok, frame = camera.read()
        if not ok:
            break
        output, white, red = detector.process(frame)
        cv2.imshow('HSV Field ROI', output)
        cv2.imshow('White mask - field only', white)
        cv2.imshow('Red mask - field only', red)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord('q'), 27):
            break
        if key == ord('r'):
            detector.reset()

    camera.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
