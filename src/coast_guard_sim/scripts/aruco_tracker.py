#!/usr/bin/env python3
"""Deteksi ArUco dari kamera overhead -> pose robot di frame `map`.

Publish:
  /robot/pose_aruco   geometry_msgs/PoseStamped  pose titik poros roda robot (frame map)
  /aruco/debug_image  sensor_msgs/Image          gambar overhead + overlay (diperkecil)
  TF map -> base      jika publish_tf=true

Catatan kalibrasi (simulasi):
  Orientasi tekstur marker pada mesh belum tentu searah +X robot. Dengan
  auto_calibrate_yaw=true, offset yaw dihitung sekali dari ground-truth saat robot
  masih diam di posisi start (konstanta pemasangan marker, bukan koreksi per-frame).
  Pada robot nyata set auto_calibrate_yaw=false dan isi marker_yaw_offset_deg.
"""

import json
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from course_lib import (ArucoCompat, Course, bgr_to_imgmsg, latest_image_qos,  # noqa: E402
                        latest_reliable_image_qos, msg_to_bgr, quat_from_yaw,
                        subscribe_overhead_image, wrap, yaw_from_quat)


class ArucoTracker(Node):
    def __init__(self) -> None:
        super().__init__('aruco_tracker')
        self.declare_parameter('course_file', '')
        self.declare_parameter('image_topic', '/overhead_camera/image_raw')
        self.declare_parameter('pose_topic', '/robot/pose_aruco')
        self.declare_parameter('gt_topic', '/robot/pose_gt')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('base_frame', 'base')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('auto_calibrate_yaw', True)
        self.declare_parameter('calibration_samples', 8)
        self.declare_parameter('pose_filter_alpha', 0.7)
        self.declare_parameter('debug_every_n', 3)
        self.declare_parameter('debug_width_px', 900)
        self.declare_parameter('marker_yaw_offset_deg', float('nan'))
        self.declare_parameter('use_imu_yaw', False)
        self.declare_parameter('imu_topic', '/real/imu')
        self.declare_parameter('imu_fusion_alpha', 0.30)
        self.declare_parameter('imu_realtime_publish', False)
        self.declare_parameter('imu_realtime_max_hz', 50.0)
        self.declare_parameter('accept_marker_ids', [-1])
        self.declare_parameter('enable_mirror_fallback', True)
        self.declare_parameter('predict_hold_s', 0.0)
        self.declare_parameter('use_compressed', False)
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('enable_yellow_tracker', False)
        self.declare_parameter('yellow_as_fallback', True)
        self.declare_parameter('yellow_compare_max_err_m', 0.25)
        self.declare_parameter('hsv_yellow_low', [18, 65, 80])
        self.declare_parameter('hsv_yellow_high', [36, 255, 255])
        self.declare_parameter('yellow_min_area_m2', 0.0020)
        self.declare_parameter('yellow_max_area_m2', 0.0250)
        self.declare_parameter('yellow_yaw_offset_deg', 0.0)
        self.declare_parameter('front_black_v_max', 62)
        self.declare_parameter('front_black_min_area_m2', 0.00050)
        self.declare_parameter('yellow_max_yaw_jump_deg', 50.0)
        self.declare_parameter('yellow_flip_confirm_frames', 4)
        self.declare_parameter('arena_bounds_m', [0.0])

        course_file = str(self.get_parameter('course_file').value) or None
        self.course = Course(course_file)
        c = self.course
        self.aruco = ArucoCompat(c.aruco_dict_name, relaxed=False)
        self.aruco_relaxed = ArucoCompat(c.aruco_dict_name, relaxed=True)

        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.auto_cal = bool(self.get_parameter('auto_calibrate_yaw').value)
        self.cal_n = int(self.get_parameter('calibration_samples').value)
        self.alpha = float(self.get_parameter('pose_filter_alpha').value)
        self.debug_every = int(self.get_parameter('debug_every_n').value)
        self.debug_w = int(self.get_parameter('debug_width_px').value)
        self.use_imu_yaw = bool(self.get_parameter('use_imu_yaw').value)
        self.imu_alpha = float(self.get_parameter('imu_fusion_alpha').value)
        self.imu_realtime = bool(self.get_parameter('imu_realtime_publish').value)
        self.imu_realtime_dt = 1.0 / max(5.0, float(self.get_parameter('imu_realtime_max_hz').value))
        self.enable_mirror = bool(self.get_parameter('enable_mirror_fallback').value)
        self.predict_hold_s = float(self.get_parameter('predict_hold_s').value)
        ids_param = [int(x) for x in self.get_parameter('accept_marker_ids').value if int(x) >= 0]
        self.target_marker_ids = ids_param if ids_param else [c.robot_marker_id]

        yaw_off_param = float(self.get_parameter('marker_yaw_offset_deg').value)
        self.yaw_offset = (c.robot_marker_yaw_offset if math.isnan(yaw_off_param)
                           else math.radians(yaw_off_param))
        self.calibrated = not self.auto_cal
        self.cal_samples = []
        self.gt_yaw = None
        self.gt_time = 0.0
        self.imu_raw_yaw = None
        self.imu_time = 0.0
        self.imu_offset = None
        self.latest_cmd = Twist()
        self.last_cmd_time = 0.0

        self.enable_yellow = bool(self.get_parameter('enable_yellow_tracker').value)
        self.yellow_fallback = bool(self.get_parameter('yellow_as_fallback').value)
        self.yellow_max_err = float(self.get_parameter('yellow_compare_max_err_m').value)
        self.yellow_lo = np.array(self.get_parameter('hsv_yellow_low').value, dtype=np.uint8)
        self.yellow_hi = np.array(self.get_parameter('hsv_yellow_high').value, dtype=np.uint8)
        self.yellow_min_area = float(self.get_parameter('yellow_min_area_m2').value)
        self.yellow_max_area = float(self.get_parameter('yellow_max_area_m2').value)
        self.yellow_yaw_offset = math.radians(float(self.get_parameter('yellow_yaw_offset_deg').value))
        self.front_black_v_max = int(self.get_parameter('front_black_v_max').value)
        self.front_black_min_area = float(self.get_parameter('front_black_min_area_m2').value)
        self.yellow_max_yaw_jump = math.radians(float(self.get_parameter('yellow_max_yaw_jump_deg').value))
        self.yellow_flip_confirm = max(2, int(self.get_parameter('yellow_flip_confirm_frames').value))
        self.yellow_flip_streak = 0
        self.yellow_flip_yaw = None
        ab = [float(x) for x in self.get_parameter('arena_bounds_m').value]
        self.arena_bounds = ab if len(ab) == 4 else []
        self.yellow_body_offset = None  # (dx_fwd, dy_lat) dari pusat kuning -> poros robot saat ArUco+Kuning tampak
        self.motion_anchor_xy = None
        self.motion_yaw_clue = None

        self.mirrored = {}          # id -> True jika tekstur terlihat mirror
        self.frame_count = 0
        self.filt = None            # (x, y, sin, cos)
        self.last_uv = None
        self.last_det_time = None
        self.last_pub_time = None
        self.last_imu_pub_time = 0.0
        self.last_aruco_yaw = None
        self.last_aruco_time = None
        self.clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(4, 4))
        self.last_log = 0.0

        img_qos = latest_image_qos()
        self.pose_pub = self.create_publisher(
            PoseStamped, str(self.get_parameter('pose_topic').value), 10)
        self.yellow_pub = self.create_publisher(PoseStamped, '/robot/pose_yellow', 10)
        self.compare_pub = self.create_publisher(String, '/robot/vision_compare', 10)
        self.debug_pub = self.create_publisher(Image, '/aruco/debug_image', latest_reliable_image_qos())
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        use_comp = bool(self.get_parameter('use_compressed').value)
        subscribe_overhead_image(self, str(self.get_parameter('image_topic').value),
                                 self.on_image, use_comp, img_qos)
        self.create_subscription(PoseStamped, str(self.get_parameter('gt_topic').value),
                                 self.on_gt, 10)
        self.create_subscription(Twist, str(self.get_parameter('cmd_topic').value),
                                 self.on_cmd, 10)
        if self.use_imu_yaw:
            self.create_subscription(Imu, str(self.get_parameter('imu_topic').value),
                                     self.on_imu, 20)
        self.get_logger().info(
            f'ArUco tracker siap | dict={c.aruco_dict_name} robot_ids={self.target_marker_ids} '
            f'| yellow_compare={self.enable_yellow} (fallback={self.yellow_fallback}) '
            f'| imu_fusion={self.use_imu_yaw} (realtime={self.imu_realtime}) | predict_hold={self.predict_hold_s:.2f}s | '
            f'{c.meters_to_px(1.0):.0f} px/m')

    # ------------------------------------------------------------------
    def on_gt(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        self.gt_yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        self.gt_time = time.monotonic()

    def on_cmd(self, msg: Twist) -> None:
        self.latest_cmd = msg
        self.last_cmd_time = time.monotonic()

    def on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        self.imu_raw_yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
        now = time.monotonic()
        self.imu_time = now
        if (self.imu_realtime and self.use_imu_yaw and self.filt is not None
                and self.imu_offset is not None and self.last_det_time is not None):
            hold_win = max(0.35, self.predict_hold_s)
            if (now - self.last_det_time) <= hold_win and (now - self.last_imu_pub_time) >= self.imu_realtime_dt:
                fx, fy = float(self.filt[0]), float(self.filt[1])
                fyaw = wrap(self.imu_raw_yaw + self.imu_offset)
                if self.last_aruco_yaw is not None and abs(wrap(fyaw - self.last_aruco_yaw)) > math.radians(35):
                    return
                self.filt[2] = math.sin(fyaw)
                self.filt[3] = math.cos(fyaw)
                self._publish_pose(msg.header.stamp, fx, fy, fyaw)
                self.last_imu_pub_time = now

    def _detect(self, gray, allow_full_upscale: bool = True):
        """Return {id: corners(4,2) dalam koordinat gambar asli}."""
        W = gray.shape[1]
        found = {}
        corners, ids = self.aruco.detect(gray)
        if ids is not None:
            for quad, mid in zip(corners, ids.ravel()):
                found[int(mid)] = quad.reshape(4, 2).astype(float)
        wanted = set(self.target_marker_ids)
        missing = wanted - set(found)
        # Fallback 1: ROI 1.5x upscale + sharpen + CLAHE di sekitar posisi terakhir (1 pass cepat)
        if missing and self.last_uv is not None:
            H_g, W_g = gray.shape[:2]
            cx, cy = int(round(self.last_uv[0])), int(round(self.last_uv[1]))
            half = 180
            x0, y0 = max(0, cx - half), max(0, cy - half)
            x1, y1 = min(W_g, cx + half), min(H_g, cy + half)
            if (x1 - x0) > 40 and (y1 - y0) > 40:
                crop = gray[y0:y1, x0:x1]
                up = cv2.resize(crop, None, fx=1.5, fy=1.5, interpolation=cv2.INTER_LINEAR)
                blur = cv2.GaussianBlur(up, (0, 0), 1.6)
                sharp = cv2.addWeighted(up, 1.75, blur, -0.75, 0)
                c_r, ids_r = self.aruco_relaxed.detect(self.clahe.apply(sharp))
                if ids_r is not None:
                    for quad, mid in zip(c_r, ids_r.ravel()):
                        mid = int(mid)
                        if mid in missing:
                            pts = quad.reshape(4, 2).astype(float) / 1.5
                            pts[:, 0] += x0
                            pts[:, 1] += y0
                            found[mid] = pts
                    missing = wanted - set(found)
        # Fallback 2: hanya saat pose benar-benar hilang (bukan saat kuning aktif), tiap 4 frame
        lost_long = (self.last_det_time is None) or ((time.monotonic() - self.last_det_time) > 0.25)
        if allow_full_upscale and missing and lost_long and self.frame_count % 4 == 1:
            H_g, W_g = gray.shape[:2]
            y0, y1 = int(H_g * 0.12), int(H_g * 0.88)
            up_full = cv2.resize(gray[y0:y1, :], None, fx=1.5, fy=1.5, interpolation=cv2.INTER_LINEAR)
            c_u, ids_u = self.aruco_relaxed.detect(up_full)
            if ids_u is not None:
                for quad, mid in zip(c_u, ids_u.ravel()):
                    mid = int(mid)
                    if mid in missing:
                        pts = quad.reshape(4, 2).astype(float) / 1.5
                        pts[:, 1] += y0
                        found[mid] = pts
                missing = wanted - set(found)
        # tekstur bisa tampak mirror (simulasi URDF); nonaktifkan di robot fisik agar CPU lebih cepat
        if missing and self.enable_mirror and (self.frame_count % 3 == 0 or any(self.mirrored.get(m) for m in missing)):
            corners_f, ids_f = self.aruco.detect(cv2.flip(gray, 1))
            if ids_f is not None:
                for quad, mid in zip(corners_f, ids_f.ravel()):
                    mid = int(mid)
                    if mid in missing:
                        pts = quad.reshape(4, 2).astype(float)
                        pts[:, 0] = (W - 1) - pts[:, 0]
                        found[mid] = pts
                        if not self.mirrored.get(mid):
                            self.mirrored[mid] = True
                            self.get_logger().warn(
                                f'Marker ID {mid} terdeteksi hanya pada gambar ter-mirror; '
                                'tekstur dianggap mirror dan dikompensasi.')
        return found

    @staticmethod
    def _up_yaw(quad: np.ndarray) -> float:
        """Arah 'atas' marker (tepi atas teks) dalam frame map (+x kanan, +y atas)."""
        top = 0.5 * (quad[0] + quad[1])
        bottom = 0.5 * (quad[3] + quad[2])
        up = top - bottom                      # piksel: y ke bawah
        return math.atan2(-up[1], up[0])

    def _detect_yellow(self, img: np.ndarray, now: float):
        """Deteksi warna kuning dek robot sebagai pembanding & fallback pose ArUco."""
        c = self.course
        small = cv2.resize(img, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
        gray_h = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        ppm_h = c.meters_to_px(1.0, c.robot_marker_z) * 0.5
        if ppm_h <= 1.0:
            return None

        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.yellow_lo, self.yellow_hi)
        kernel = np.ones((3, 3), dtype=np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        for cnt in contours:
            hull = cv2.convexHull(cnt)
            hull_area_px = cv2.contourArea(hull)
            area_px = cv2.contourArea(cnt)
            area_m2 = hull_area_px / (ppm_h ** 2)
            if area_px < 0.35 * hull_area_px:
                continue
            if not (self.yellow_min_area <= area_m2 <= self.yellow_max_area):
                continue
            rect = cv2.minAreaRect(hull)
            (cx_h, cy_h), (w_h, h_h), ang_deg = rect
            if min(w_h, h_h) < 4.0:
                continue
            aspect = max(w_h, h_h) / min(w_h, h_h)
            fill = hull_area_px / max(1e-6, w_h * h_h)
            if aspect > 1.95 or fill < 0.45:
                continue

            cx, cy = cx_h * 2.0, cy_h * 2.0
            mx, my = c.px_to_map(cx, cy, c.robot_marker_z)
            if len(self.arena_bounds) == 4:
                bx0, bx1, by0, by1 = self.arena_bounds
                if not (bx0 - 0.15 <= mx <= bx1 + 0.15 and by0 - 0.15 <= my <= by1 + 0.15):
                    continue
            elif not (0.0 <= mx <= c.size and 0.0 <= my <= c.size):
                continue

            score = hull_area_px
            if self.last_uv is not None:
                d_px = math.hypot(cx - self.last_uv[0], cy - self.last_uv[1])
                score -= 0.15 * d_px
            if best is None or score > best[0]:
                best = (score, rect, hull, area_m2, cx, cy, mx, my)

        if best is None:
            return None

        _, rect, best_hull, area_m2, cx, cy, mx, my = best
        (cx_h, cy_h), (w_h, h_h), ang_deg = rect
        side_h = 0.5 * (w_h + h_h)
        H_h, W_h = gray_h.shape

        # Estimasi kecerahan lantai sekitar robot untuk menilai sisi depan sasis (kontras & lebih gelap)
        yy, xx = np.ogrid[:H_h, :W_h]
        dist_h = np.hypot(xx - cx_h, yy - cy_h)
        ring = gray_h[(dist_h > 1.3 * side_h) & (dist_h < 1.9 * side_h)]
        floor_val = float(np.median(ring)) if ring.size >= 12 else float(np.median(gray_h))

        # Perbarui clue arah gerak maju jika sedang jalan lurus
        moving_fwd = ((now - self.last_cmd_time) < 0.4
                      and float(self.latest_cmd.linear.x) > 0.03
                      and abs(float(self.latest_cmd.angular.z)) < 0.35)
        if moving_fwd:
            if self.motion_anchor_xy is None:
                self.motion_anchor_xy = (mx, my)
            else:
                dm = math.hypot(mx - self.motion_anchor_xy[0], my - self.motion_anchor_xy[1])
                if dm >= 0.035:
                    self.motion_yaw_clue = math.atan2(my - self.motion_anchor_xy[1],
                                                      mx - self.motion_anchor_xy[0])
                    self.motion_anchor_xy = (mx, my)
        else:
            self.motion_anchor_xy = None

        theta0 = math.radians(ang_deg)
        chosen_yaw = None
        best_score = 0.0
        front_kind = None
        front_uv = None
        prev_yaw_ref = (
            math.atan2(self.filt[2], self.filt[3])
            if (self.filt is not None and self.last_det_time is not None and (now - self.last_det_time) <= 1.2)
            else None
        )

        # Cari penanda warna depan:
        #   1) Bulatan/titik hitam DI DALAM hull kotak kuning (bebas gangguan ban & bayangan!)
        #   2) Bulatan pink/ungu di sekitar kotak kuning
        #   3) Bulatan hitam pekat (V <= front_black_v_max) di dek depan di luar kuning (abaikan dek coklat & ban tipis)
        roi_r = int(math.ceil(2.0 * side_h))
        rx0, ry0 = max(0, int(round(cx_h)) - roi_r), max(0, int(round(cy_h)) - roi_r)
        rx1, ry1 = min(W_h, int(round(cx_h)) + roi_r), min(H_h, int(round(cy_h)) + roi_r)
        if (rx1 - rx0) > 10 and (ry1 - ry0) > 10:
            roi_hsv = hsv[ry0:ry1, rx0:rx1]
            roi_ym = mask[ry0:ry1, rx0:rx1]
            rcx, rcy = cx_h - rx0, cy_h - ry0

            def _find_patch(pmask, min_area_m2, min_dp_r=0.45, max_dp_r=1.85, max_asp=1.85, min_fill=0.50):
                pmask = cv2.morphologyEx(pmask, cv2.MORPH_OPEN, kernel)
                pmask = cv2.morphologyEx(pmask, cv2.MORPH_CLOSE, kernel)
                pcnts, _ = cv2.findContours(pmask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                cands_p = []
                for pc in pcnts:
                    pa = cv2.contourArea(pc)
                    pa_m2 = pa / (ppm_h ** 2)
                    if pa_m2 < min_area_m2 or pa_m2 > self.yellow_max_area:
                        continue
                    prect = cv2.minAreaRect(pc)
                    (pcx, pcy), (pw, ph), _ = prect
                    if min(pw, ph) < 2.5:
                        continue
                    if max(pw, ph) / min(pw, ph) > max_asp:
                        continue
                    if (pa / max(1e-6, pw * ph)) < min_fill:
                        continue
                    dp = math.hypot(pcx - rcx, pcy - rcy)
                    if not (min_dp_r * side_h <= dp <= max_dp_r * side_h):
                        continue
                    fx_c, fy_c = pcx + rx0, pcy + ry0
                    cand_y = wrap(math.atan2(-(fy_c - cy_h), fx_c - cx_h) + self.yellow_yaw_offset)
                    cands_p.append((pa, fx_c, fy_c, cand_y))
                if not cands_p:
                    return None
                if prev_yaw_ref is not None:
                    near = [t for t in cands_p if abs(wrap(t[3] - prev_yaw_ref)) <= math.radians(65.0)]
                    if near:
                        best_t = max(
                            near,
                            key=lambda t: t[0] * max(0.25, 1.0 - 0.55 * abs(wrap(t[3] - prev_yaw_ref)) / math.pi),
                        )
                        return best_t[:3]
                return max(cands_p, key=lambda t: t[0])[:3]

            # 1) Cek bulatan hitam tepat di dalam area kotak kuning (tanpa dilate agar kabel/ban luar tidak masuk)
            hull_roi = np.zeros(roi_hsv.shape[:2], dtype=np.uint8)
            cv2.drawContours(hull_roi, [best_hull - np.array([[[rx0, ry0]]])], -1, 255, -1)
            in_dark = cv2.inRange(roi_hsv, np.array([0, 0, 0], dtype=np.uint8),
                                  np.array([180, 140, 82], dtype=np.uint8))
            in_dark = cv2.bitwise_and(in_dark, hull_roi)
            in_dark = cv2.bitwise_and(in_dark, cv2.bitwise_not(roi_ym))
            in_hit = _find_patch(in_dark, 0.00014, min_dp_r=0.10, max_dp_r=0.95, max_asp=2.0, min_fill=0.45)

            if in_hit is not None:
                _, fx_h, fy_h = in_hit
                chosen_yaw = wrap(math.atan2(-(fy_h - cy_h), fx_h - cx_h) + self.yellow_yaw_offset)
                front_kind = 'BLACK'
                front_uv = (fx_h * 2.0, fy_h * 2.0)
                best_score = in_hit[0]
            else:
                pink_mask = cv2.inRange(roi_hsv, np.array([136, 55, 70], dtype=np.uint8),
                                        np.array([170, 255, 255], dtype=np.uint8))
                p_hit = _find_patch(pink_mask, 0.00035, min_dp_r=0.25, max_dp_r=1.85, max_asp=2.5, min_fill=0.42)
                if p_hit is not None:
                    _, fx_h, fy_h = p_hit
                    chosen_yaw = wrap(math.atan2(-(fy_h - cy_h), fx_h - cx_h) + self.yellow_yaw_offset)
                    front_kind = 'PINK'
                    front_uv = (fx_h * 2.0, fy_h * 2.0)
                    best_score = p_hit[0]
                else:
                    black_mask = cv2.inRange(roi_hsv, np.array([0, 0, 0], dtype=np.uint8),
                                             np.array([180, 110, self.front_black_v_max], dtype=np.uint8))
                    b_hit = _find_patch(black_mask, self.front_black_min_area, min_dp_r=0.45, max_dp_r=1.85,
                                        max_asp=1.75, min_fill=0.55)
                    if b_hit is not None:
                        _, fx_h, fy_h = b_hit
                        chosen_yaw = wrap(math.atan2(-(fy_h - cy_h), fx_h - cx_h) + self.yellow_yaw_offset)
                        front_kind = 'BLACK'
                        front_uv = (fx_h * 2.0, fy_h * 2.0)
                        best_score = b_hit[0]

        if chosen_yaw is None:
            cands = []
            for k in range(4):
                th = theta0 + k * (math.pi * 0.5)
                ux, uy = math.cos(th), math.sin(th)
                vx, vy = -uy, ux
                vals = []
                for du in np.linspace(0.62 * side_h, 0.98 * side_h, 5):
                    for dv in np.linspace(-0.28 * side_h, 0.28 * side_h, 4):
                        px_i = int(round(cx_h + du * ux + dv * vx))
                        py_i = int(round(cy_h + du * uy + dv * vy))
                        if 0 <= px_i < W_h and 0 <= py_i < H_h:
                            vals.append(float(gray_h[py_i, px_i]))
                if vals:
                    arr = np.array(vals, dtype=float)
                    front_score = float(np.mean(np.maximum(0.0, floor_val - arr)) + 0.8 * np.std(arr))
                else:
                    front_score = 0.0
                cand_yaw = wrap(math.atan2(-uy, ux) + self.yellow_yaw_offset)
                cands.append((front_score, cand_yaw))

            prev_yaw = math.atan2(self.filt[2], self.filt[3]) if self.filt is not None else None
            if prev_yaw is None:
                best_score, chosen_yaw = max(cands, key=lambda t: t[0])
            else:
                max_fs = max(fs for fs, _ in cands)
                def _rank(item):
                    fs, cyaw = item
                    cont = -abs(wrap(cyaw - prev_yaw))
                    if self.motion_yaw_clue is not None and moving_fwd:
                        cont -= 0.45 * abs(wrap(cyaw - self.motion_yaw_clue))
                    if max_fs > 1e-3:
                        cont += 0.20 * (fs / max_fs)
                    return cont
                best_score, chosen_yaw = max(cands, key=_rank)

        box_full = cv2.boxPoints(rect) * 2.0
        return {
            'x': float(mx), 'y': float(my), 'yaw': float(chosen_yaw),
            'u': float(cx), 'v': float(cy), 'box': box_full,
            'area_m2': float(area_m2), 'front_score': float(best_score),
            'front_kind': front_kind, 'front_uv': front_uv,
        }

    def _publish_pose_msg(self, pub, stamp, x: float, y: float, yaw: float) -> None:
        out = PoseStamped()
        out.header.stamp = stamp
        out.header.frame_id = self.map_frame
        out.pose.position.x, out.pose.position.y = float(x), float(y)
        qx, qy, qz, qw = quat_from_yaw(yaw)
        out.pose.orientation.x, out.pose.orientation.y = qx, qy
        out.pose.orientation.z, out.pose.orientation.w = qz, qw
        pub.publish(out)

    def on_image(self, msg) -> None:
        self.frame_count += 1
        img = msg_to_bgr(msg)
        c = self.course
        stamp = msg.header.stamp

        # ---------------- robot ----------------
        now = time.monotonic()
        yellow = self._detect_yellow(img, now) if self.enable_yellow else None
        aruco_recent = (self.last_aruco_time is not None and (now - self.last_aruco_time) < 1.5)
        run_aruco = (not self.enable_yellow) or (yellow is None) or aruco_recent or (self.frame_count % 8 == 0)
        if run_aruco:
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            found = self._detect(gray, allow_full_upscale=(yellow is None))
        else:
            found = {}
        robot_text = 'robot: sensor tidak terlihat'
        matched_id = next((mid for mid in self.target_marker_ids if mid in found), None)

        aruco_pose = None
        if matched_id is not None:
            self.last_aruco_time = now
            quad = found[matched_id]
            u, v = quad.mean(axis=0)
            mx, my = c.px_to_map(u, v, c.robot_marker_z)
            up_yaw = self._up_yaw(quad)

            if not self.calibrated:
                fresh = self.gt_yaw is not None and (now - self.gt_time) < 0.5
                if fresh:
                    self.cal_samples.append(wrap(self.gt_yaw - up_yaw))
                if len(self.cal_samples) >= self.cal_n:
                    s = np.mean(np.sin(self.cal_samples))
                    k = np.mean(np.cos(self.cal_samples))
                    self.yaw_offset = math.atan2(s, k)
                    self.calibrated = True
                    self.get_logger().info(
                        f'Offset yaw marker terkalibrasi = {math.degrees(self.yaw_offset):.1f} deg '
                        '(isi marker_yaw_offset_deg di course.yaml untuk robot nyata).')
                robot_text = f'kalibrasi yaw {len(self.cal_samples)}/{self.cal_n}'
            yaw = wrap(up_yaw + self.yaw_offset)
            self.last_aruco_yaw = yaw
            if self.use_imu_yaw and self.imu_raw_yaw is not None and (now - self.imu_time) < 0.6:
                diff = wrap(yaw - self.imu_raw_yaw)
                if self.imu_offset is None:
                    self.imu_offset = diff
                else:
                    self.imu_offset = wrap(self.imu_offset + 0.15 * wrap(diff - self.imu_offset))
                imu_map_yaw = wrap(self.imu_raw_yaw + self.imu_offset)
                a_imu = self.imu_alpha
                yaw = math.atan2(
                    (1.0 - a_imu) * math.sin(yaw) + a_imu * math.sin(imu_map_yaw),
                    (1.0 - a_imu) * math.cos(yaw) + a_imu * math.cos(imu_map_yaw),
                )
            bx = mx - c.robot_marker_fwd * math.cos(yaw)
            by = my - c.robot_marker_fwd * math.sin(yaw)
            aruco_pose = (bx, by, yaw, float(u), float(v))

        # Konversi posisi warna kuning ke titik poros robot (memakai offset yang terkalibrasi bila ArUco pernah terlihat)
        yellow_axle = None
        if yellow is not None:
            yyaw = yellow['yaw']
            if self.yellow_body_offset is not None:
                df, dl = self.yellow_body_offset
                cy_cos, cy_sin = math.cos(yyaw), math.sin(yyaw)
                yx = yellow['x'] + df * cy_cos - dl * cy_sin
                yy = yellow['y'] + df * cy_sin + dl * cy_cos
            else:
                yx, yy = yellow['x'], yellow['y']
            yellow_axle = (yx, yy, yyaw)
            self._publish_pose_msg(self.yellow_pub, stamp, yx, yy, yyaw)

        # Pembandingan ArUco vs Warna Kuning (outlier guard + kalibrasi offset)
        diff_cm = None
        diff_yaw_deg = None
        aruco_valid = aruco_pose is not None
        if aruco_pose is not None and yellow_axle is not None:
            ax, ay, ayaw, _, _ = aruco_pose
            yx, yy, yyaw = yellow_axle
            d_cmp = math.hypot(ax - yx, ay - yy)
            diff_cm = d_cmp * 100.0
            diff_yaw_deg = math.degrees(abs(wrap(ayaw - yyaw)))
            if self.yellow_body_offset is not None and d_cmp > self.yellow_max_err:
                aruco_valid = False
            else:
                # Pelajari offset badan dari pusat kuning -> poros ArUco saat kedua sensor sepakat
                dx_w, dy_w = ax - yellow['x'], ay - yellow['y']
                c_a, s_a = math.cos(ayaw), math.sin(ayaw)
                off_f = dx_w * c_a + dy_w * s_a
                off_l = -dx_w * s_a + dy_w * c_a
                if abs(wrap(ayaw - yyaw)) <= math.radians(35.0) and math.hypot(off_f, off_l) <= 0.045:
                    if self.yellow_body_offset is None:
                        self.yellow_body_offset = (off_f, off_l)
                    else:
                        self.yellow_body_offset = (
                            0.85 * self.yellow_body_offset[0] + 0.15 * off_f,
                            0.85 * self.yellow_body_offset[1] + 0.15 * off_l,
                        )

        source = 'NONE'
        if aruco_valid:
            self.yellow_flip_streak = 0
            self.yellow_flip_yaw = None
            bx, by, yaw, u, v = aruco_pose
            self.last_uv = (u, v)
            self.last_det_time = now
            if self.filt is None:
                self.filt = np.array([bx, by, math.sin(yaw), math.cos(yaw)])
            else:
                a = self.alpha
                self.filt = a * np.array([bx, by, math.sin(yaw), math.cos(yaw)]) + (1 - a) * self.filt
            fx, fy = float(self.filt[0]), float(self.filt[1])
            fyaw = math.atan2(self.filt[2], self.filt[3])
            self._publish_pose(stamp, fx, fy, fyaw)
            self.last_pub_time = now
            source = 'ARUCO+YELLOW' if yellow is not None else 'ARUCO'
            cmp_txt = f' | dY={diff_cm:.1f}cm' if diff_cm is not None else ''
            robot_text = f'robot({source}) x={fx:.2f} y={fy:.2f} yaw={math.degrees(fyaw):.0f}{cmp_txt}'
        elif yellow_axle is not None and self.yellow_fallback:
            yx, yy, yyaw = yellow_axle
            confirmed_flip = False
            if self.filt is not None and self.last_det_time is not None and (now - self.last_det_time) <= 1.5:
                prev_yaw = math.atan2(self.filt[2], self.filt[3])
                dyaw = abs(wrap(yyaw - prev_yaw))
                if dyaw > self.yellow_max_yaw_jump:
                    if (self.yellow_flip_yaw is not None
                            and abs(wrap(yyaw - self.yellow_flip_yaw)) <= math.radians(30.0)):
                        self.yellow_flip_streak += 1
                    else:
                        self.yellow_flip_streak = 1
                    self.yellow_flip_yaw = yyaw
                    if self.yellow_flip_streak < self.yellow_flip_confirm:
                        yyaw = prev_yaw
                        if self.yellow_body_offset is not None:
                            df, dl = self.yellow_body_offset
                            cy_cos, cy_sin = math.cos(yyaw), math.sin(yyaw)
                            yx = yellow['x'] + df * cy_cos - dl * cy_sin
                            yy = yellow['y'] + df * cy_sin + dl * cy_cos
                        else:
                            yx, yy = yellow['x'], yellow['y']
                    else:
                        confirmed_flip = True
                        self.yellow_flip_streak = 0
                        self.yellow_flip_yaw = None
                else:
                    self.yellow_flip_streak = 0
                    self.yellow_flip_yaw = None
            self.last_uv = (yellow['u'], yellow['v'])
            self.last_det_time = now
            if self.filt is None:
                self.filt = np.array([yx, yy, math.sin(yyaw), math.cos(yyaw)])
            else:
                a_pos = self.alpha
                a_yaw = 1.0 if confirmed_flip else min(self.alpha, 0.45)
                sn = a_yaw * math.sin(yyaw) + (1.0 - a_yaw) * self.filt[2]
                cs = a_yaw * math.cos(yyaw) + (1.0 - a_yaw) * self.filt[3]
                nrm = math.hypot(sn, cs)
                if nrm > 1e-6:
                    sn, cs = sn / nrm, cs / nrm
                self.filt = np.array([
                    a_pos * yx + (1.0 - a_pos) * self.filt[0],
                    a_pos * yy + (1.0 - a_pos) * self.filt[1],
                    sn,
                    cs,
                ])
            fx, fy = float(self.filt[0]), float(self.filt[1])
            fyaw = math.atan2(self.filt[2], self.filt[3])
            self._publish_pose(stamp, fx, fy, fyaw)
            self.last_pub_time = now
            source = 'YELLOW'
            robot_text = f'robot(YELLOW) x={fx:.2f} y={fy:.2f} yaw={math.degrees(fyaw):.0f}'
        elif (self.predict_hold_s > 0.0 and self.filt is not None and self.last_det_time is not None
              and (now - self.last_det_time) <= self.predict_hold_s):
            dt = 0.05 if self.last_pub_time is None else max(0.005, min(0.15, now - self.last_pub_time))
            fx, fy = float(self.filt[0]), float(self.filt[1])
            fyaw = math.atan2(self.filt[2], self.filt[3])
            if self.use_imu_yaw and self.imu_raw_yaw is not None and self.imu_offset is not None and (now - self.imu_time) < 0.6:
                fyaw = wrap(self.imu_raw_yaw + self.imu_offset)
                if (now - self.last_cmd_time) < 0.4:
                    v_lin = float(self.latest_cmd.linear.x)
                    fx += v_lin * math.cos(fyaw) * dt
                    fy += v_lin * math.sin(fyaw) * dt
                self.filt = np.array([fx, fy, math.sin(fyaw), math.cos(fyaw)])
                mu, mv = c.map_to_px(fx + c.robot_marker_fwd * math.cos(fyaw),
                                     fy + c.robot_marker_fwd * math.sin(fyaw), c.robot_marker_z)
                self.last_uv = (float(mu), float(mv))
            self._publish_pose(stamp, fx, fy, fyaw)
            self.last_pub_time = now
            source = 'HOLD'
            robot_text = f'robot(HOLD) x={fx:.2f} y={fy:.2f} yaw={math.degrees(fyaw):.0f}'

        self.compare_pub.publish(String(data=json.dumps({
            'source': source,
            'aruco': bool(aruco_valid),
            'yellow': bool(yellow is not None),
            'front': yellow.get('front_kind') if yellow is not None else None,
            'diff_cm': round(diff_cm, 2) if diff_cm is not None else None,
            'diff_yaw_deg': round(diff_yaw_deg, 1) if diff_yaw_deg is not None else None,
        })))

        if source == 'NONE' and now - self.last_log > 5.0 and self.frame_count > 30:
            self.last_log = now
            self.get_logger().warn(
                'Marker ArUco & warna kuning robot tidak terdeteksi. Cek /aruco/debug_image atau pencahayaan.')

        if self.debug_every > 0 and self.frame_count % self.debug_every == 0 and self.debug_pub.get_subscription_count() > 0:
            self._publish_debug(img, found, yellow, robot_text, msg.header)

    def _publish_pose(self, stamp, x, y, yaw) -> None:
        self._publish_pose_msg(self.pose_pub, stamp, x, y, yaw)
        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.map_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x, tf.transform.translation.y = float(x), float(y)
            qx, qy, qz, qw = quat_from_yaw(yaw)
            tf.transform.rotation.x, tf.transform.rotation.y = qx, qy
            tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
            self.tf_broadcaster.sendTransform(tf)

    def _publish_debug(self, img, found, yellow, text, header) -> None:
        vis = img.copy()
        for mid, quad in found.items():
            pts = quad.astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(vis, [pts], True, (255, 255, 0), 3)
            u, v = quad.mean(axis=0)
            cv2.putText(vis, f'ID {mid}', (int(u) + 12, int(v) - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.1, (255, 255, 0), 3)
        if yellow is not None:
            ypts = yellow['box'].astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(vis, [ypts], True, (0, 235, 255), 3)
            uc, vc = int(round(yellow['u'])), int(round(yellow['v']))
            tx, ty = self.course.map_to_px(
                yellow['x'] + 0.16 * math.cos(yellow['yaw']),
                yellow['y'] + 0.16 * math.sin(yellow['yaw']),
                self.course.robot_marker_z,
            )
            cv2.arrowedLine(vis, (uc, vc), (int(round(tx)), int(round(ty))),
                            (0, 210, 255), 3, tipLength=0.35)
            y_lbl = f"YELLOW+{yellow['front_kind']}" if yellow.get('front_kind') else 'YELLOW'
            cv2.putText(vis, y_lbl, (uc + 14, vc + 26),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 235, 255), 2)
            if yellow.get('front_uv') is not None:
                fu, fv = int(round(yellow['front_uv'][0])), int(round(yellow['front_uv'][1]))
                cv2.circle(vis, (fu, fv), 12, (255, 0, 255), -1)
        cv2.putText(vis, text, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 3)
        scale = self.debug_w / vis.shape[1]
        vis = cv2.resize(vis, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        self.debug_pub.publish(bgr_to_imgmsg(vis, header))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArucoTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
