#!/usr/bin/env python3
"""Konversi feed kamera USB nyata (/real_camera/image_raw) menjadi gambar top-down
1280x1280 (/overhead_camera/image_raw) yang identik secara geometri dengan kamera Gazebo.

Jika file kalibrasi 4 sudut lapangan (~/.config/coast_guard_sim/camera_calib.yaml) tersedia,
node menerapkan perspective transform (homography) tepat ke area lapangan (0..size_m) pada
canvas 1280x1280 serta menutupi area luar lapangan dengan putih bersih agar benda di luar
arena tidak mengganggu deteksi warna HSV.
"""

import os
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from course_lib import (Course, bgr_to_compressed, bgr_to_imgmsg, imgmsg_to_bgr,  # noqa: E402
                        latest_image_qos)

DEFAULT_CALIB_PATH = os.path.expanduser('~/.config/coast_guard_sim/camera_calib.yaml')


class RealCameraRectifier(Node):
    def __init__(self) -> None:
        super().__init__('real_camera_rectifier')
        self.declare_parameter('course_file', '')
        self.declare_parameter('input_topic', '/real_camera/image_raw')
        self.declare_parameter('output_topic', '/overhead_camera/image_raw')
        self.declare_parameter('calib_file', DEFAULT_CALIB_PATH)
        self.declare_parameter('use_calibration', True)
        self.declare_parameter('mask_outside', True)
        self.declare_parameter('outside_margin_m', 0.08)
        self.declare_parameter('mask_left_pct', 0.0)
        self.declare_parameter('mask_right_pct', 0.0)
        self.declare_parameter('use_compressed', False)
        self.declare_parameter('jpeg_quality', 85)
        self.declare_parameter('direct_camera', False)
        self.declare_parameter('video_device', '/dev/video2')
        self.declare_parameter('pixel_format', 'MJPG')
        self.declare_parameter('camera_width', 1920)
        self.declare_parameter('camera_height', 1080)
        self.declare_parameter('camera_fps', 60)

        course_file = str(self.get_parameter('course_file').value) or None
        self.c = Course(course_file)
        self.calib_file = os.path.expanduser(str(self.get_parameter('calib_file').value))
        self.use_calib = bool(self.get_parameter('use_calibration').value)
        self.mask_outside = bool(self.get_parameter('mask_outside').value)
        self.margin_m = float(self.get_parameter('outside_margin_m').value)
        self.mask_left_pct = float(self.get_parameter('mask_left_pct').value)
        self.mask_right_pct = float(self.get_parameter('mask_right_pct').value)
        self.use_compressed = bool(self.get_parameter('use_compressed').value)
        self.jpeg_quality = int(self.get_parameter('jpeg_quality').value)
        self.direct_camera = bool(self.get_parameter('direct_camera').value)
        self.video_device = str(self.get_parameter('video_device').value)
        self.pixel_format = str(self.get_parameter('pixel_format').value).upper()
        self.cam_cap_w = int(self.get_parameter('camera_width').value)
        self.cam_cap_h = int(self.get_parameter('camera_height').value)
        self.cam_cap_fps = int(self.get_parameter('camera_fps').value)

        self.src_corners = None
        self.calib_wh = (0, 0)
        self.H = None
        self.H_src_wh = None
        self.calib_mtime = 0.0
        self.field_mask = self._build_field_mask()

        self._cap = None
        self._stop_evt = threading.Event()
        self._frame_cond = threading.Condition()
        self._pending_frame = None
        self._grab_thread = None
        self._proc_thread = None

        if self.use_calib:
            self._load_calibration()
        else:
            self.get_logger().info('Mode kamera apa adanya (use_calibration=false): rasio asli kamera dipertahankan.')

        img_qos = latest_image_qos()
        out_topic = str(self.get_parameter('output_topic').value)
        self.pub = self.create_publisher(Image, out_topic, img_qos)
        self.pub_comp = (self.create_publisher(CompressedImage, f'{out_topic}/compressed', img_qos)
                         if self.use_compressed else None)
        if self.direct_camera:
            self._start_direct_capture()
        else:
            self.create_subscription(
                Image, str(self.get_parameter('input_topic').value),
                self.on_image, img_qos)

        # Cek ulang file kalibrasi tiap 2 detik (memungkinkan kalibrasi live tanpa restart)
        self.create_timer(2.0, self._check_calib_reload)
        src_desc = (f'{self.video_device} ({self.pixel_format} {self.cam_cap_w}x{self.cam_cap_h}@{self.cam_cap_fps})'
                    if self.direct_camera else str(self.get_parameter('input_topic').value))
        self.get_logger().info(
            f'Real camera rectifier siap | in={src_desc} '
            f'-> out={self.get_parameter("output_topic").value} ({self.c.cam_w}x{self.c.cam_h})')

    def _build_field_mask(self) -> np.ndarray:
        c = self.c
        m = self.margin_m
        pts = np.array([
            c.map_to_px(-m, c.size + m, 0.0),
            c.map_to_px(c.size + m, c.size + m, 0.0),
            c.map_to_px(c.size + m, -m, 0.0),
            c.map_to_px(-m, -m, 0.0),
        ], dtype=np.int32)
        mask = np.zeros((c.cam_h, c.cam_w), dtype=np.uint8)
        cv2.fillPoly(mask, [pts], 255)
        return mask

    def _load_calibration(self) -> None:
        if not os.path.exists(self.calib_file):
            self.src_corners = None
            self.calib_wh = (0, 0)
            self.H = None
            self.H_src_wh = None
            self.get_logger().warn(
                f'File kalibrasi belum ada ({self.calib_file}). '
                'Jalankan calibrate_camera.py agar proyeksi lapangan akurat.')
            return
        try:
            with open(self.calib_file, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
            corners = np.array(data['corners_px'], dtype=np.float32).reshape(4, 2)
            self.src_corners = corners
            self.calib_wh = (int(data.get('image_width', 0)), int(data.get('image_height', 0)))
            self.H = None
            self.H_src_wh = None
            self.calib_mtime = os.path.getmtime(self.calib_file)
            self.get_logger().info(
                f'Kalibrasi homography dimuat dari {self.calib_file} (ref={self.calib_wh[0]}x{self.calib_wh[1]})')
        except Exception as exc:
            self.get_logger().error(f'Gagal memuat kalibrasi {self.calib_file}: {exc}')
            self.src_corners = None
            self.calib_wh = (0, 0)
            self.H = None
            self.H_src_wh = None

    def _ensure_homography(self, iw: int, ih: int) -> None:
        if self.src_corners is None:
            return
        if self.H is not None and self.H_src_wh == (iw, ih):
            return
        corners = self.src_corners.copy()
        cw, ch = self.calib_wh
        if cw > 0 and ch > 0 and (cw != iw or ch != ih):
            sx, sy = float(iw) / float(cw), float(ih) / float(ch)
            corners[:, 0] *= sx
            corners[:, 1] *= sy
            self.get_logger().info(
                f'Menyesuaikan titik kalibrasi {cw}x{ch} -> {iw}x{ih} (skala {sx:.2f}x, {sy:.2f}y)')
        c = self.c
        dst = np.array([
            c.map_to_px(0.0, c.size, 0.0),
            c.map_to_px(c.size, c.size, 0.0),
            c.map_to_px(c.size, 0.0, 0.0),
            c.map_to_px(0.0, 0.0, 0.0),
        ], dtype=np.float32)
        self.H = cv2.getPerspectiveTransform(corners, dst)
        self.H_src_wh = (iw, ih)

    def _check_calib_reload(self) -> None:
        if not self.use_calib:
            return
        if os.path.exists(self.calib_file):
            mt = os.path.getmtime(self.calib_file)
            if mt != self.calib_mtime:
                self._load_calibration()

    def _start_direct_capture(self) -> None:
        """Buka kamera V4L2 langsung dengan MJPG agar FPS tinggi & minim latency."""
        cap = cv2.VideoCapture(self.video_device, cv2.CAP_V4L2)
        if len(self.pixel_format) == 4:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.pixel_format))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.cam_cap_w)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.cam_cap_h)
        cap.set(cv2.CAP_PROP_FPS, self.cam_cap_fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            self.get_logger().error(f'Gagal membuka kamera langsung di {self.video_device}!')
            return
        self._cap = cap
        aw = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        ah = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        af = float(cap.get(cv2.CAP_PROP_FPS))
        self.get_logger().info(
            f'Direct MJPG camera aktif: {self.video_device} -> {aw}x{ah} @ {af:.0f} FPS requested'
        )
        self._grab_thread = threading.Thread(target=self._grab_loop, daemon=True)
        self._proc_thread = threading.Thread(target=self._proc_loop, daemon=True)
        self._grab_thread.start()
        self._proc_thread.start()

    def _grab_loop(self) -> None:
        while not self._stop_evt.is_set() and self._cap is not None:
            ok, frame = self._cap.read()
            if not ok or frame is None:
                time.sleep(0.005)
                continue
            stamp = self.get_clock().now().to_msg()
            with self._frame_cond:
                self._pending_frame = (frame, stamp)
                self._frame_cond.notify()

    def _proc_loop(self) -> None:
        from std_msgs.msg import Header
        while not self._stop_evt.is_set():
            with self._frame_cond:
                while self._pending_frame is None and not self._stop_evt.is_set():
                    self._frame_cond.wait(timeout=0.2)
                if self._stop_evt.is_set():
                    break
                frame, stamp = self._pending_frame
                self._pending_frame = None
            hdr = Header()
            hdr.stamp = stamp
            hdr.frame_id = 'camera'
            self._process_and_publish(frame, hdr)

    def _process_and_publish(self, bgr: np.ndarray, header) -> None:
        c = self.c
        w, h = c.cam_w, c.cam_h
        ih, iw = bgr.shape[:2]
        if self.use_calib:
            self._ensure_homography(iw, ih)

        if self.use_calib and self.H is not None:
            out = cv2.warpPerspective(
                bgr, self.H, (w, h),
                flags=cv2.INTER_LINEAR,
                borderMode=cv2.BORDER_CONSTANT,
                borderValue=(245, 240, 240),
            )
            if self.mask_outside:
                out[self.field_mask == 0] = (245, 240, 240)
        else:
            # Kamera apa adanya (menjaga rasio 1:1 tanpa distorsi/peregangan)
            if max(ih, iw) != w or w != h:
                scale = min(float(w) / float(iw), float(h) / float(ih))
                nw, nh = max(1, int(round(iw * scale))), max(1, int(round(ih * scale)))
                bgr = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_AREA)
                ih, iw = bgr.shape[:2]
            out = np.full((h, w, 3), (245, 240, 240), dtype=np.uint8)
            y0 = (h - ih) // 2
            x0 = (w - iw) // 2
            out[y0:y0 + ih, x0:x0 + iw] = bgr
            if self.mask_left_pct > 0.0:
                out[:, :int(w * self.mask_left_pct)] = (245, 240, 240)
            if self.mask_right_pct > 0.0:
                out[:, int(w * (1.0 - self.mask_right_pct)):] = (245, 240, 240)

        if self.pub_comp is not None:
            self.pub_comp.publish(bgr_to_compressed(out, header=header, quality=self.jpeg_quality))
        if (not self.use_compressed) or self.pub.get_subscription_count() > 0:
            self.pub.publish(bgr_to_imgmsg(out, header=header))

    def on_image(self, msg: Image) -> None:
        self._process_and_publish(imgmsg_to_bgr(msg), msg.header)

    def destroy_node(self) -> bool:
        self._stop_evt.set()
        with self._frame_cond:
            self._frame_cond.notify_all()
        for th in (self._grab_thread, self._proc_thread):
            if th is not None and th.is_alive():
                th.join(timeout=1.0)
        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:
                pass
            self._cap = None
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RealCameraRectifier()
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
