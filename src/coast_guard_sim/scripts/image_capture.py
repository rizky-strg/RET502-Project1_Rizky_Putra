#!/usr/bin/env python3
"""Ambil gambar dari kamera overhead saat robot BERDAMPINGAN dengan objek biru (no.11) / hijau (no.12).

Syarat pengambilan (dicek tiap frame kamera, jadi real-time):
  * jarak pusat robot - pusat objek <= side_radius_m (robot di samping objek), dan
  * navigator berada pada state OBJ_11_AT / OBJ_12_AT (robot sudah sejajar dengan objek).
    Jika navigator tidak aktif (mode manual / teleop) cukup syarat jarak.
Posisi objek memakai deteksi kamera (/objects/*), sehingga tetap benar bila objek digeser.

Output : <capture_dir>/objek11_biru_full.png, objek11_biru_crop.png, objek12_hijau_full.png, objek12_hijau_crop.png
         -> nama TETAP: setiap simulasi dijalankan, file-file ini DITIMPA dengan hasil terbaru.
         <capture_dir>/riwayat/<tanggal_jam-run-mulai>/ -> arsip: satu folder per run (nama folder = jam run mulai),
         isi: 11_biru_<jam>_full.png, 12_hijau_<jam>_crop.png, hasil_capture_<jam>.png, info.txt
         (folder run tertua dihapus otomatis bila lebih dari history_keep_runs, default 10)
         capture_log.csv (ditambah satu baris per capture), /mission/event (JSON),
         /mission/blue_image, /mission/green_image
Hasil: 2 gambar (robot di samping objek biru, robot di samping objek hijau) per run.
Saat robot FINISH (navigator -> DONE) kedua gambar digabung menjadi satu ringkasan
<capture_dir>/hasil_capture_terbaru.png dan LANGSUNG DIBUKA dengan penampil gambar bawaan (xdg-open).
Matikan dengan parameter open_on_finish:=false.
JAM CAPTURE (jam sebenarnya, bukan waktu simulasi) tertulis di setiap gambar, di ringkasan, dan di
<capture_dir>/info_hasil_terbaru.txt. Gambar yang bukan dari run ini ditandai 'DATA LAMA'.
Pengambilan di-reset tiap misi dimulai lagi (state navigator -> GATES), jadi menjalankan ulang misi tanpa
menutup simulasi juga memperbarui file.
"""

import csv
import json
import math
import os
import re
import shutil
import subprocess
import sys
from datetime import datetime

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import Image
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from course_lib import (Course, latest_image_qos, msg_to_bgr,  # noqa: E402
                        subscribe_overhead_image, yaw_from_quat)

TOPICS = {'blue': '/mission/blue_image', 'green': '/mission/green_image'}
NAV_AT = {'blue': 'OBJ_11_AT', 'green': 'OBJ_12_AT'}
COLOR_BGR = {'blue': (255, 120, 0), 'green': (60, 220, 60)}
NAME_ID = {'blue': 'biru', 'green': 'hijau'}


class ImageCapture(Node):
    def __init__(self) -> None:
        super().__init__('image_capture')
        self.declare_parameter('course_file', '')
        self.declare_parameter('image_topic', '/overhead_camera/image_raw')
        self.declare_parameter('pose_topic', '/robot/pose_aruco')
        self.declare_parameter('capture_dir', '~/coast_guard_captures')
        self.declare_parameter('fallback_s', 2.0)
        self.declare_parameter('crop_window_m', 1.4)
        self.declare_parameter('keep_history', True)
        self.declare_parameter('open_on_finish', True)
        self.declare_parameter('history_keep_runs', 10)
        self.declare_parameter('use_compressed', False)

        course_file = str(self.get_parameter('course_file').value) or None
        self.c = Course(course_file)
        self.capture_dir = os.path.expanduser(str(self.get_parameter('capture_dir').value))
        os.makedirs(self.capture_dir, exist_ok=True)
        self.fallback_s = float(self.get_parameter('fallback_s').value)
        self.crop_m = float(self.get_parameter('crop_window_m').value)
        self.keep_history = bool(self.get_parameter('keep_history').value)
        self.open_on_finish = bool(self.get_parameter('open_on_finish').value)
        self.opened = False
        self.run_start = datetime.now()      # jam misi dimulai (diperbarui saat navigator masuk GATES)
        self.capture_info = {}               # warna -> dict(waktu, robot, jarak, file)
        self.finish_time = None
        self.history_dir = os.path.join(self.capture_dir, 'riwayat')
        self.keep_runs = int(self.get_parameter('history_keep_runs').value)
        self._run_dir_made = None

        self.pose = None
        self.nav_state = None
        self.obj = {}                 # warna -> (x, y, yaw, waktu_monotonic)
        self.inside_since = {}
        self.done = {}
        self.node_t0 = self.get_clock().now().nanoseconds * 1e-9

        latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                             history=QoSHistoryPolicy.KEEP_LAST)
        self.image_pubs = {k: self.create_publisher(Image, t, latched) for k, t in TOPICS.items()}
        self.event_pub = self.create_publisher(String, '/mission/event', 10)
        self.create_subscription(PoseStamped, str(self.get_parameter('pose_topic').value), self.on_pose, 20)
        self.create_subscription(String, '/navigator/state', self.on_nav, 10)
        for color in ('blue', 'green'):
            self.create_subscription(PoseStamped, f'/objects/{color}',
                                     lambda m, k=color: self.on_obj(k, m), 10)
        subscribe_overhead_image(
            self, str(self.get_parameter('image_topic').value),
            self.on_image, bool(self.get_parameter('use_compressed').value), latest_image_qos())

        self.csv_path = os.path.join(self.capture_dir, 'capture_log.csv')
        if not os.path.exists(self.csv_path):
            with open(self.csv_path, 'w', newline='', encoding='utf-8') as f:
                csv.writer(f).writerow(['wall_time', 'objek_no', 'warna', 'sim_time_s', 'robot_x', 'robot_y',
                                        'objek_x', 'objek_y', 'jarak_m', 'objek_terdeteksi',
                                        'file_full', 'file_crop'])
        self.get_logger().info(f'Image capture siap -> {self.capture_dir}')

    def on_pose(self, msg: PoseStamped) -> None:
        self.pose = (msg.pose.position.x, msg.pose.position.y)

    def on_nav(self, msg: String) -> None:
        # misi baru dimulai dari IDLE/DONE -> boleh mengambil gambar lagi (jangan reset hanya karena LOST_POSE)
        if msg.data == 'GATES' and self.nav_state in (None, 'IDLE', 'DONE'):
            self.done.clear()
            self.inside_since.clear()
            self.opened = False
            self.run_start = datetime.now()
            self.capture_info = {}
            self.finish_time = None
            self.get_logger().info('Misi baru dimulai: pengambilan gambar di-reset (file terbaru akan ditimpa).')
        if msg.data == 'DONE' and self.nav_state != 'DONE' and not self.opened:
            self.opened = True
            self.finish_time = datetime.now()
            self.show_results()
        self.nav_state = msg.data

    def on_obj(self, color, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        self.obj[color] = (msg.pose.position.x, msg.pose.position.y, yaw_from_quat(q.x, q.y, q.z, q.w),
                           self.get_clock().now().nanoseconds * 1e-9)

    def obj_pose(self, color):
        """(x, y, yaw, terdeteksi) - deteksi kamera bila segar, kalau tidak posisi awal course.yaml."""
        o = self.obj.get(color)
        now = self.get_clock().now().nanoseconds * 1e-9
        if o is not None and now - o[3] < 2.0:
            return o[0], o[1], o[2], True
        b = self.c.box_by_color[color]
        return float(b['center'][0]), float(b['center'][1]), b['yaw'], False

    def nav_allows(self, color) -> bool:
        if self.nav_state in (None, 'IDLE', 'DONE'):
            return True                      # mode manual: cukup jarak
        return self.nav_state == NAV_AT[color]

    # ------------------------------------------------------------------
    def on_image(self, msg) -> None:
        if self.pose is None:
            return
        rx, ry = self.pose
        now = self.get_clock().now().nanoseconds * 1e-9
        img = None
        for color, box in self.c.box_by_color.items():
            if self.done.get(color):
                continue
            ox, oy, oyaw, detected = self.obj_pose(color)
            dist = math.hypot(rx - ox, ry - oy)
            if dist > self.c.side_radius or not self.nav_allows(color):
                self.inside_since.pop(color, None)
                continue
            self.inside_since.setdefault(color, now)
            waited = now - self.inside_since[color]
            if detected or waited >= self.fallback_s:
                if img is None:
                    img = msg_to_bgr(msg)
                self.capture(color, box, img, (ox, oy, oyaw), detected, msg, dist)

    def capture(self, color, box, img, opos, detected, msg, dist) -> None:
        c = self.c
        self.done[color] = True
        no = box['number']
        now_dt = datetime.now()
        time_text = now_dt.strftime('%Y-%m-%d %H:%M:%S')
        name = f'objek{no}_{NAME_ID[color]}'
        sim_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        rx, ry = self.pose

        vis = img.copy()
        # kotak di sekeliling objek (mengikuti ukuran & sudut objek)
        hx, hy = box['size'][0] / 2 + 0.03, box['size'][1] / 2 + 0.03
        yaw = opos[2]
        corners = []
        for sx, sy in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)):
            px = opos[0] + sx * math.cos(yaw) - sy * math.sin(yaw)
            py = opos[1] + sx * math.sin(yaw) + sy * math.cos(yaw)
            corners.append(c.map_to_px(px, py, box['height']))
        cv2.polylines(vis, [np.array(corners, np.int32).reshape(-1, 1, 2)], True, (0, 255, 255), 3)
        ru, rv = c.map_to_px(rx, ry, c.robot_marker_z)
        cv2.circle(vis, (int(ru), int(rv)), int(c.meters_to_px(0.14)), (255, 0, 255), 3)
        label = (f'OBJEK {no} ({color.upper()}) - robot berdampingan | t={sim_t:.1f}s | '
                 f'robot=({rx:.2f},{ry:.2f}) | jarak={dist:.2f}m')
        cv2.putText(vis, label, (20, 48), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 5)
        cv2.putText(vis, label, (20, 48), cv2.FONT_HERSHEY_SIMPLEX, 1.0, COLOR_BGR[color], 2)
        clock = f'JAM CAPTURE: {time_text}  |  run mulai {self.run_start.strftime("%H:%M:%S")}'
        cv2.putText(vis, clock, (20, 100), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 0), 6)
        cv2.putText(vis, clock, (20, 100), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 215, 255), 3)

        mu, mv = c.map_to_px(0.5 * (rx + opos[0]), 0.5 * (ry + opos[1]), 0.0)
        half = int(c.meters_to_px(self.crop_m / 2.0))
        h, w = vis.shape[:2]
        u0, v0 = int(max(0, mu - half)), int(max(0, mv - half))
        u1, v1 = int(min(w, mu + half)), int(min(h, mv + half))
        crop = vis[v0:v1, u0:u1].copy()
        if crop.size == 0:
            crop = vis.copy()
        band = np.full((38, crop.shape[1], 3), 30, np.uint8)
        cv2.putText(band, time_text, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 215, 255), 2)
        crop = np.vstack([crop, band])

        # nama tetap -> ditimpa tiap run; ditulis ke file sementara lalu di-rename agar file tidak pernah setengah jadi
        f_full = os.path.join(self.capture_dir, f'{name}_full.png')
        f_crop = os.path.join(self.capture_dir, f'{name}_crop.png')
        for path, image in ((f_full, vis), (f_crop, crop)):
            tmp = path[:-4] + '.tmp.png'
            cv2.imwrite(tmp, image)
            os.replace(tmp, path)
        if self.keep_history:
            short = f'{no}_{NAME_ID[color]}_{now_dt:%H%M%S}'
            rd = self.run_dir()
            cv2.imwrite(os.path.join(rd, short + '_full.png'), vis)
            cv2.imwrite(os.path.join(rd, short + '_crop.png'), crop)
        self.capture_info[color] = {'no': no, 'time': now_dt, 'robot': (rx, ry), 'dist': dist, 'file': f_full}
        self.write_info()
        if rclpy.ok():
            try:
                self.image_pubs[color].publish(bgr_to_imgmsg(crop, msg.header))
            except Exception:
                pass
        with open(self.csv_path, 'a', newline='', encoding='utf-8') as f:
            csv.writer(f).writerow([now_dt.isoformat(timespec='seconds'), no, color, f'{sim_t:.2f}',
                                    f'{rx:.3f}', f'{ry:.3f}', f'{opos[0]:.3f}', f'{opos[1]:.3f}',
                                    f'{dist:.3f}', detected, f_full, f_crop])
        mission = 'underwater_imaging' if color == 'blue' else 'surface_imaging'
        self.event_pub.publish(String(data=json.dumps({
            'mission': mission, 'object_no': no, 'box_color': color, 'detected': bool(detected),
            'file': f_full, 'file_crop': f_crop, 'sim_time_s': round(sim_t, 2)})))
        self.get_logger().info(f'GAMBAR DISIMPAN (menimpa file terbaru) objek {no} ({color}), robot berdampingan, '
                               f'jarak {dist:.2f} m | jam {time_text} -> {f_full}')

    # ------------------------------------------------------------------
    def run_dir(self) -> str:
        """Folder arsip run ini: riwayat/<YYYY-MM-DD_HH-MM-SS jam run mulai>. Dibuat ulang bila terhapus."""
        path = os.path.join(self.history_dir, self.run_start.strftime('%Y-%m-%d_%H-%M-%S'))
        os.makedirs(path, exist_ok=True)
        if self._run_dir_made != path:
            self._run_dir_made = path
            self.prune_history()
        return path

    def prune_history(self) -> None:
        """Hapus folder run tertua bila melebihi history_keep_runs. Hanya menyentuh folder ber-pola tanggal_jam."""
        if self.keep_runs <= 0:
            return
        pat = re.compile(r'^\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}$')
        runs = sorted(d for d in os.listdir(self.history_dir)
                      if pat.match(d) and os.path.isdir(os.path.join(self.history_dir, d)))
        for old in runs[:-self.keep_runs]:
            shutil.rmtree(os.path.join(self.history_dir, old), ignore_errors=True)

    def write_info(self) -> None:
        """Tulis info_hasil_terbaru.txt: jam tiap capture, supaya jelas mana hasil terbaru."""
        lines = ['HASIL CAPTURE TERBARU', '=' * 60,
                 f'Run mulai       : {self.run_start:%Y-%m-%d %H:%M:%S}']
        for color, label in (('blue', 'Objek 11 (BIRU)  '), ('green', 'Objek 12 (HIJAU) ')):
            inf = self.capture_info.get(color)
            if inf is None:
                lines.append(f'{label}: belum diambil pada run ini')
            else:
                lines.append(f'{label}: {inf["time"]:%Y-%m-%d %H:%M:%S}  robot=({inf["robot"][0]:.2f}, '
                             f'{inf["robot"][1]:.2f}) m  jarak={inf["dist"]:.2f} m')
                lines.append(f'                  file: {os.path.basename(inf["file"])}')
        lines.append('Finish          : ' + (f'{self.finish_time:%Y-%m-%d %H:%M:%S}' if self.finish_time
                                             else 'belum (misi berjalan)'))
        path = os.path.join(self.capture_dir, 'info_hasil_terbaru.txt')
        tmp = path + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            f.write('\n'.join(lines) + '\n')
        os.replace(tmp, path)
        if self.keep_history:
            with open(os.path.join(self.run_dir(), 'info.txt'), 'w', encoding='utf-8') as f:
                f.write('\n'.join(lines) + '\n')

    def build_summary(self):
        """Gabungkan crop objek 11 (biru) dan 12 (hijau) menjadi satu gambar ringkasan. Return path atau None.
        Tiap panel memuat JAM CAPTURE; panel yang bukan dari run ini ditandai 'DATA LAMA' (merah)."""
        tiles = []
        for color, label in (('blue', 'OBJEK 11 - BIRU'), ('green', 'OBJEK 12 - HIJAU')):
            path = os.path.join(self.capture_dir, f'objek{self.c.box_by_color[color]["number"]}_{NAME_ID[color]}_crop.png')
            img = cv2.imread(path) if os.path.exists(path) else None
            if img is None:
                continue
            inf = self.capture_info.get(color)
            if inf is not None:
                stamp_text, stamp_col = inf['time'].strftime('%H:%M:%S'), COLOR_BGR[color]
            else:
                mt = datetime.fromtimestamp(os.path.getmtime(path))
                stamp_text, stamp_col = 'LAMA ' + mt.strftime('%d/%m %H:%M'), (60, 60, 255)
            img = cv2.resize(img, (640, 640), interpolation=cv2.INTER_CUBIC)
            cv2.rectangle(img, (0, 0), (639, 639), stamp_col, 6)
            band = np.full((60, 640, 3), 40, np.uint8)
            cv2.putText(band, label, (12, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.9, COLOR_BGR[color], 2)
            (tw, _), _ = cv2.getTextSize(stamp_text, cv2.FONT_HERSHEY_SIMPLEX, 0.85, 2)
            cv2.putText(band, stamp_text, (640 - tw - 12, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.85, stamp_col, 2)
            tiles.append(np.vstack([band, img]))
        if not tiles:
            return None
        row = np.hstack(tiles)
        head = np.full((70, row.shape[1], 3), 20, np.uint8)
        fin = self.finish_time or datetime.now()
        text = (f'HASIL CAPTURE | {fin:%Y-%m-%d} | run mulai {self.run_start:%H:%M:%S} | '
                f'selesai {fin:%H:%M:%S}')
        cv2.putText(head, text, (16, 47), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
        out = os.path.join(self.capture_dir, 'hasil_capture_terbaru.png')
        tmp = out[:-4] + '.tmp.png'
        cv2.imwrite(tmp, np.vstack([head, row]))
        os.replace(tmp, out)
        if self.keep_history:
            shutil.copy(out, os.path.join(self.run_dir(), f'hasil_capture_{fin:%H%M%S}.png'))
        return out

    def show_results(self) -> None:
        """Dipanggil saat robot finish: buat ringkasan lalu buka otomatis."""
        self.write_info()
        out = self.build_summary()
        if out is None:
            self.get_logger().warn('Finish tercapai tetapi belum ada gambar capture untuk dibuka.')
            return
        self.get_logger().info(f'FINISH - hasil capture: {out}')
        if not self.open_on_finish:
            return
        if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
            self.get_logger().warn('Tidak ada layar (DISPLAY) - gambar tidak dibuka otomatis.')
            return
        opener = shutil.which('xdg-open')
        if opener is None:
            self.get_logger().warn('xdg-open tidak ditemukan - buka manual: ' + out)
            return
        try:
            subprocess.Popen([opener, out], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                             start_new_session=True)
        except OSError as exc:
            self.get_logger().warn(f'Gagal membuka gambar otomatis: {exc}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImageCapture()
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
