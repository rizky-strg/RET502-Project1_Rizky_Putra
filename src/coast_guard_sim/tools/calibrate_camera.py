#!/usr/bin/env python3
"""Alat kalibrasi 4 sudut lapangan untuk kamera overhead nyata.

Cara pakai (cukup pilih salah satu sumber):
  1) Dari ROS topic (saat v4l2_camera aktif):
       ros2 run coast_guard_sim calibrate_camera.py
  2) Langsung dari webcam USB tanpa ROS:
       python3 calibrate_camera.py --device /dev/video0

Klik 4 sudut lapangan BERURUTAN searah jarum jam:
  1. Kiri-Atas   (North-West: map (0, size))
  2. Kanan-Atas  (North-East: map (size, size))
  3. Kanan-Bawah (South-East: map (size, 0))
  4. Kiri-Bawah  (South-West: map (0, 0))

Tombol keyboard:
  [S] = Simpan kalibrasi ke ~/.config/coast_guard_sim/camera_calib.yaml
  [R] = Reset titik klik
  [Q] = Keluar
"""

import argparse
import os
import sys
import threading

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
from course_lib import Course, imgmsg_to_bgr  # noqa: E402

DEFAULT_CALIB_PATH = os.path.expanduser('~/.config/coast_guard_sim/camera_calib.yaml')
CORNER_NAMES = [
    '1. Kiri-Atas (NW)',
    '2. Kanan-Atas (NE)',
    '3. Kanan-Bawah (SE)',
    '4. Kiri-Bawah (SW)',
]


class CalibratorUI:
    def __init__(self, course: Course, calib_path: str) -> None:
        self.c = course
        self.calib_path = calib_path
        self.points = []
        self.frame = None
        self.lock = threading.Lock()

        c = self.c
        self.dst = np.array([
            c.map_to_px(0.0, c.size, 0.0),
            c.map_to_px(c.size, c.size, 0.0),
            c.map_to_px(c.size, 0.0, 0.0),
            c.map_to_px(0.0, 0.0, 0.0),
        ], dtype=np.float32)

    def set_frame(self, img: np.ndarray) -> None:
        with self.lock:
            self.frame = img.copy()

    def on_mouse(self, event, x, y, flags, param) -> None:
        if event == cv2.EVENT_LBUTTONDOWN and len(self.points) < 4:
            self.points.append([float(x), float(y)])
            print(f'Titik {len(self.points)}/4 ({CORNER_NAMES[len(self.points) - 1]}): ({x}, {y})')

    def save(self) -> None:
        if len(self.points) != 4:
            print('Pilih dulu ke-4 sudut lapangan sebelum menyimpan!')
            return
        os.makedirs(os.path.dirname(self.calib_path), exist_ok=True)
        with self.lock:
            h, w = self.frame.shape[:2] if self.frame is not None else (0, 0)
        data = {
            'field_size_m': float(self.c.size),
            'image_width': int(w),
            'image_height': int(h),
            'corners_px': self.points,
        }
        with open(self.calib_path, 'w', encoding='utf-8') as f:
            yaml.safe_dump(data, f, sort_keys=False)
        print(f'Kalibrasi BERHASIL disimpan ke: {self.calib_path}')

    def run_loop(self) -> None:
        win = 'Kalibrasi Kamera Overhead (Klik 4 Sudut Lapangan)'
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        cv2.setMouseCallback(win, self.on_mouse)

        while True:
            with self.lock:
                cur = None if self.frame is None else self.frame.copy()

            if cur is None:
                blank = np.zeros((480, 720, 3), dtype=np.uint8)
                cv2.putText(blank, 'Menunggu gambar kamera...', (140, 240),
                            cv2.FONT_HERSHEY_DUPLEX, 0.9, (0, 220, 255), 2)
                cv2.imshow(win, blank)
            else:
                vis = cur.copy()
                for idx, pt in enumerate(self.points):
                    px = (int(round(pt[0])), int(round(pt[1])))
                    cv2.circle(vis, px, 7, (0, 255, 255), -1)
                    cv2.putText(vis, str(idx + 1), (px[0] + 10, px[1] - 8),
                                cv2.FONT_HERSHEY_DUPLEX, 0.7, (0, 255, 255), 2)
                if len(self.points) >= 2:
                    arr = np.array(self.points, dtype=np.int32).reshape(-1, 1, 2)
                    cv2.polylines(vis, [arr], len(self.points) == 4, (0, 255, 0), 2)

                prompt = (f'Klik: {CORNER_NAMES[len(self.points)]}'
                          if len(self.points) < 4
                          else '4 sudut OK! Tekan [S]=Simpan  [R]=Reset  [Q]=Keluar')
                cv2.rectangle(vis, (0, 0), (vis.shape[1], 44), (20, 24, 30), -1)
                cv2.putText(vis, prompt, (14, 29), cv2.FONT_HERSHEY_DUPLEX, 0.65, (0, 235, 255), 1, cv2.LINE_AA)
                cv2.imshow(win, vis)

                if len(self.points) == 4:
                    src = np.array(self.points, dtype=np.float32)
                    H = cv2.getPerspectiveTransform(src, self.dst)
                    warped = cv2.warpPerspective(cur, H, (self.c.cam_w, self.c.cam_h),
                                                 borderValue=(245, 240, 240))
                    # Gambar grid verifikasi
                    for i in range(self.c.grid_cells + 1):
                        g = i * self.c.size / self.c.grid_cells
                        u0, v0 = self.c.map_to_px(g, 0.0, 0.0)
                        u1, v1 = self.c.map_to_px(g, self.c.size, 0.0)
                        cv2.line(warped, (int(u0), int(v0)), (int(u1), int(v1)), (0, 220, 255), 1)
                        u0, v0 = self.c.map_to_px(0.0, g, 0.0)
                        u1, v1 = self.c.map_to_px(self.c.size, g, 0.0)
                        cv2.line(warped, (int(u0), int(v0)), (int(u1), int(v1)), (0, 220, 255), 1)
                    prev = cv2.resize(warped, (640, 640))
                    cv2.imshow('Preview Hasil Top-Down + Grid', prev)

            key = cv2.waitKey(30) & 0xFF
            if key in (ord('q'), 27):
                break
            elif key == ord('r'):
                self.points.clear()
                try:
                    cv2.destroyWindow('Preview Hasil Top-Down + Grid')
                except Exception:
                    pass
                print('Titik di-reset.')
            elif key == ord('s'):
                self.save()

        cv2.destroyAllWindows()


def main() -> None:
    parser = argparse.ArgumentParser(description='Kalibrasi 4 sudut lapangan kamera overhead')
    parser.add_argument('--course', default='', help='Path ke course.yaml (opsional)')
    parser.add_argument('--topic', default='/real_camera/image_raw', help='Topic ROS kamera nyata')
    parser.add_argument('--device', default='', help='Device OpenCV langsung (mis. /dev/video0 atau 0)')
    parser.add_argument('--out', default=DEFAULT_CALIB_PATH, help='Lokasi output YAML kalibrasi')
    args, _ = parser.parse_known_args()

    course_path = args.course
    if not course_path:
        try:
            from ament_index_python.packages import get_package_share_directory
            cand = os.path.join(get_package_share_directory('coast_guard_sim'), 'config', 'course_real.yaml')
            if os.path.exists(cand):
                course_path = cand
        except Exception:
            cand = os.path.normpath(os.path.join(HERE, '..', 'config', 'course_real.yaml'))
            if os.path.exists(cand):
                course_path = cand

    course = Course(course_path or None)
    print(f'Menggunakan konfigurasi arena: {course.path_file} ({course.size:.2f} x {course.size:.2f} m)')
    ui = CalibratorUI(course, os.path.expanduser(args.out))

    if args.device:
        dev = int(args.device) if args.device.isdigit() else args.device
        cap = cv2.VideoCapture(dev)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        if not cap.isOpened():
            print(f'Gagal membuka kamera {args.device}')
            return

        def grab():
            while cap.isOpened():
                ok, frame = cap.read()
                if ok:
                    ui.set_frame(frame)
        t = threading.Thread(target=grab, daemon=True)
        t.start()
        ui.run_loop()
        cap.release()
    else:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image

        rclpy.init()
        node = rclpy.create_node('camera_calibrator')
        node.create_subscription(
            Image, args.topic,
            lambda msg: ui.set_frame(imgmsg_to_bgr(msg)),
            qos_profile_sensor_data)

        spin_t = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        spin_t.start()
        try:
            ui.run_loop()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
