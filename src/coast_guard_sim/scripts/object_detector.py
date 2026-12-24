#!/usr/bin/env python3
"""Deteksi objek lapangan dan gerbang dinamis dari kamera overhead (segmentasi warna HSV).

Output topic:
  /objects/blue               objek BIRU persegi panjang (no. 11)   PoseStamped
  /objects/green              objek HIJAU persegi panjang (no. 12)  PoseStamped
  /objects/finish             3 BOLA BIRU berjajar (no. 13)         PoseStamped
  /objects/gates              Daftar gerbang dinamis (JSON String)  std_msgs/String
  /overhead_camera/annotated  Live annotated top-down view          sensor_msgs/Image

Juga menampilkan jendela GUI OpenCV ("Overhead Camera - Coast Guard Vision") jika DISPLAY tersedia.
"""

import json
import math
import os
import sys

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from course_lib import (Course, bgr_to_imgmsg, compute_gate_geometry,  # noqa: E402
                        latest_image_qos, latest_reliable_image_qos, msg_to_bgr,
                        quat_from_yaw, subscribe_overhead_image, wrap, yaw_from_quat)

HSV = {
    'blue': (np.array([100, 160, 70]), np.array([130, 255, 255])),
    'green': (np.array([35, 80, 60]), np.array([85, 255, 255])),
    'red1': (np.array([0, 100, 70]), np.array([10, 255, 255])),
    'red2': (np.array([170, 100, 70]), np.array([180, 255, 255])),
}


def min_cost_bipartite(cost: np.ndarray):
    """Hungarian algorithm murni Python untuk memasangkan bola merah-hijau optimal 1-ke-1."""
    r_cnt, c_cnt = cost.shape
    n = max(r_cnt, c_cnt)
    if n == 0:
        return []
    a = np.full((n + 1, n + 1), 1e9, dtype=float)
    a[1:r_cnt + 1, 1:c_cnt + 1] = cost
    u = np.zeros(n + 1)
    v = np.zeros(n + 1)
    p = np.zeros(n + 1, dtype=int)
    way = np.zeros(n + 1, dtype=int)
    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = np.full(n + 1, 1e12)
        used = np.zeros(n + 1, dtype=bool)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = 1e12
            j1 = 0
            for j in range(1, n + 1):
                if not used[j]:
                    cur = a[i0, j] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(n + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break
    res = []
    for j in range(1, c_cnt + 1):
        if 1 <= p[j] <= r_cnt and cost[p[j] - 1, j - 1] < 1e5:
            res.append((p[j] - 1, j - 1))
    return res


def make_gate_dict(gid: int, red_xy, green_xy, ug: dict, flip_dir: bool = False, last_seen: float = 0.0) -> dict:
    nx, ny = float(ug['normal'][0]), float(ug['normal'][1])
    heading = float(ug['heading'])
    app = [float(ug['approach'][0]), float(ug['approach'][1])]
    ext = [float(ug['exit'][0]), float(ug['exit'][1])]
    if flip_dir:
        nx, ny = -nx, -ny
        heading = wrap(heading + math.pi)
        app, ext = ext, app
    return {
        'id': int(gid),
        'red': [float(red_xy[0]), float(red_xy[1])],
        'green': [float(green_xy[0]), float(green_xy[1])],
        'center': [float(ug['center'][0]), float(ug['center'][1])],
        'normal': [nx, ny],
        'heading': heading,
        'gap': float(ug['gap']),
        'approach': app,
        'exit': ext,
        'last_seen': float(last_seen),
    }


class ObjectDetector(Node):
    def __init__(self) -> None:
        super().__init__('object_detector')
        self.declare_parameter('course_file', '')
        self.declare_parameter('image_topic', '/overhead_camera/image_raw')
        self.declare_parameter('publish_hz', 10.0)
        self.declare_parameter('work_scale', 0.5)
        self.declare_parameter('show_gui', True)
        self.declare_parameter('use_compressed', False)

        self.declare_parameter('hsv_blue_low', [100, 160, 70])
        self.declare_parameter('hsv_blue_high', [130, 255, 255])
        self.declare_parameter('hsv_green_low', [35, 80, 60])
        self.declare_parameter('hsv_green_high', [85, 255, 255])
        self.declare_parameter('hsv_red1_low', [0, 100, 70])
        self.declare_parameter('hsv_red1_high', [10, 255, 255])
        self.declare_parameter('hsv_red2_low', [170, 100, 70])
        self.declare_parameter('hsv_red2_high', [180, 255, 255])
        self.declare_parameter('min_blob_area_m2', 0.003)
        self.declare_parameter('pair_min_m', 0.15)
        self.declare_parameter('pair_max_m', 1.50)
        self.declare_parameter('box_min_dim_m', 0.12)
        self.declare_parameter('box_min_aspect', 1.3)
        self.declare_parameter('box_min_area_ratio', 0.45)
        self.declare_parameter('only_detected_gates', False)
        self.declare_parameter('order_from_robot', False)
        self.declare_parameter('auto_gate_direction', False)
        self.declare_parameter('lock_gates_on_start', False)
        self.declare_parameter('obstacle_clearance_m', 0.0)
        self.declare_parameter('arena_bounds_m', [0.0])
        self.declare_parameter('robot_mask_radius_m', 0.095)

        self.min_blob_area = float(self.get_parameter('min_blob_area_m2').value)
        self.pair_min_m = float(self.get_parameter('pair_min_m').value)
        self.pair_max_m = float(self.get_parameter('pair_max_m').value)
        self.box_min_dim_m = float(self.get_parameter('box_min_dim_m').value)
        self.box_min_aspect = float(self.get_parameter('box_min_aspect').value)
        self.box_min_area_ratio = float(self.get_parameter('box_min_area_ratio').value)
        self.only_detected_gates = bool(self.get_parameter('only_detected_gates').value)
        self.order_from_robot = bool(self.get_parameter('order_from_robot').value)
        self.auto_gate_direction = bool(self.get_parameter('auto_gate_direction').value)
        self.lock_gates_on_start = bool(self.get_parameter('lock_gates_on_start').value)
        self.gates_locked = False
        self.obstacle_clearance_m = float(self.get_parameter('obstacle_clearance_m').value)
        ab = [float(x) for x in self.get_parameter('arena_bounds_m').value]
        self.arena_bounds = ab if len(ab) == 4 else []
        self.robot_mask_r = float(self.get_parameter('robot_mask_radius_m').value)
        self.next_dyn_gate_id = 1

        self.hsv = {
            'blue': (np.array(self.get_parameter('hsv_blue_low').value, dtype=np.uint8),
                     np.array(self.get_parameter('hsv_blue_high').value, dtype=np.uint8)),
            'green': (np.array(self.get_parameter('hsv_green_low').value, dtype=np.uint8),
                      np.array(self.get_parameter('hsv_green_high').value, dtype=np.uint8)),
            'red1': (np.array(self.get_parameter('hsv_red1_low').value, dtype=np.uint8),
                     np.array(self.get_parameter('hsv_red1_high').value, dtype=np.uint8)),
            'red2': (np.array(self.get_parameter('hsv_red2_low').value, dtype=np.uint8),
                     np.array(self.get_parameter('hsv_red2_high').value, dtype=np.uint8)),
        }

        course_file = str(self.get_parameter('course_file').value) or None
        self.c = Course(course_file)
        self.scale = float(self.get_parameter('work_scale').value)
        self.min_period = 1.0 / float(self.get_parameter('publish_hz').value)
        self.show_gui = bool(self.get_parameter('show_gui').value)
        self.last_pub = 0.0
        self.state = {}          # nama -> (x, y, yaw)
        self.seen_logged = set()

        c = self.c
        self.blue_box = c.box_by_color['blue']
        self.green_box = c.box_by_color['green']
        self.box_area = float(self.blue_box['size'][0] * self.blue_box['size'][1])
        self.ball_area = math.pi * (c.ball_radius ** 2)
        self.disc_area = math.pi * (c.finish_radius ** 2)
        self.finish_h = c.finish_height
        # px per meter pada gambar kerja (lantai)
        self.ppm = c.meters_to_px(1.0, 0.0) * self.scale

        # Inisialisasi riwayat gerbang dari course.yaml agar ID 1..10 konsisten
        self.gates_history = {}
        for g in c.gates:
            idx = int(g['index'])
            geom = compute_gate_geometry(g['red'], g['green'], approach_dist=c.gate_approach)
            self.gates_history[idx] = {
                'id': idx,
                'red': [float(g['red'][0]), float(g['red'][1])],
                'green': [float(g['green'][0]), float(g['green'][1])],
                'center': [float(geom['center'][0]), float(geom['center'][1])],
                'normal': [float(geom['normal'][0]), float(geom['normal'][1])],
                'heading': float(geom['heading']),
                'gap': float(geom['gap'])
            }

        self.obj_pubs = {n: self.create_publisher(PoseStamped, f'/objects/{n}', 10)
                         for n in ('blue', 'green', 'finish')}
        self.gates_pub = self.create_publisher(String, '/objects/gates', 10)
        self.present_pub = self.create_publisher(String, '/objects/present', 10)
        img_qos = latest_image_qos()
        self.annotated_pub = self.create_publisher(Image, '/overhead_camera/annotated', latest_reliable_image_qos())

        self.declare_parameter('pose_topic', '/robot/pose_gt')
        self.planned_path = []
        self.robot_pose = None
        self.yellow_pose = None
        self.vision_compare = None
        self.create_subscription(Path, '/navigator/planned_path', self.on_planned_path, 10)
        self.create_subscription(PoseStamped, str(self.get_parameter('pose_topic').value), self.on_robot_pose, 10)
        self.create_subscription(PoseStamped, '/robot/pose_yellow', self.on_yellow_pose, 10)
        self.create_subscription(String, '/robot/vision_compare', self.on_vision_compare, 10)

        self.nav_state = 'IDLE'
        self.led_status = {'red': False, 'green': False, 'blue': False}
        self.create_subscription(String, '/navigator/state', self.on_nav_state, 10)
        self.create_subscription(String, '/robot/led_status', self.on_led_status, 10)
        use_comp = bool(self.get_parameter('use_compressed').value)
        subscribe_overhead_image(self, str(self.get_parameter('image_topic').value),
                                 self.on_image, use_comp, img_qos)

        self.latest_disp = np.zeros((768, 768, 3), dtype=np.uint8)
        self._disp_dirty = True
        cv2.putText(self.latest_disp, "Menghubungkan ke Kamera Overhead...", (120, 384),
                    cv2.FONT_HERSHEY_DUPLEX, 0.70, (160, 200, 220), 1, cv2.LINE_AA)

        if self.show_gui and os.environ.get('DISPLAY'):
            try:
                cv2.startWindowThread()
                cv2.namedWindow("Overhead Camera - Coast Guard Vision", cv2.WINDOW_NORMAL)
                cv2.resizeWindow("Overhead Camera - Coast Guard Vision", 768, 768)
                cv2.imshow("Overhead Camera - Coast Guard Vision", self.latest_disp)
                cv2.waitKey(1)
            except Exception:
                pass
            # Timer 30 Hz untuk event pump GUI agar lancar dan tidak pernah freeze
            self.create_timer(0.033, self._pump_gui)

        self.get_logger().info('Object & Dynamic Gate Detector siap (Webcam View Atas aktif).')

    def _pump_gui(self) -> None:
        if not self.show_gui:
            return
        try:
            if self._disp_dirty and self.latest_disp is not None:
                self._disp_dirty = False
                cv2.imshow("Overhead Camera - Coast Guard Vision", self.latest_disp)
            cv2.waitKey(1)
        except Exception:
            pass

    def on_nav_state(self, msg: String) -> None:
        st = msg.data.strip()
        self.nav_state = st
        if self.lock_gates_on_start:
            if st == 'IDLE':
                self.gates_locked = False
            elif st:
                self.gates_locked = True

    def on_led_status(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            self.led_status['red'] = bool(d.get('red', False))
            self.led_status['green'] = bool(d.get('green', False))
            self.led_status['blue'] = bool(d.get('blue', False))
        except Exception:
            pass

    def on_planned_path(self, msg: Path) -> None:
        self.planned_path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def on_robot_pose(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        self.robot_pose = (msg.pose.position.x, msg.pose.position.y,
                           yaw_from_quat(q.x, q.y, q.z, q.w))

    def on_yellow_pose(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        self.yellow_pose = (msg.pose.position.x, msg.pose.position.y,
                            yaw_from_quat(q.x, q.y, q.z, q.w))

    def on_vision_compare(self, msg: String) -> None:
        try:
            self.vision_compare = json.loads(msg.data)
        except Exception:
            pass

    # ------------------------------------------------------------------
    def _blobs(self, hsv, color_key):
        if color_key == 'red':
            m1 = cv2.inRange(hsv, self.hsv['red1'][0], self.hsv['red1'][1])
            m2 = cv2.inRange(hsv, self.hsv['red2'][0], self.hsv['red2'][1])
            mask = cv2.bitwise_or(m1, m2)
        else:
            lo, hi = self.hsv[color_key]
            mask = cv2.inRange(hsv, lo, hi)

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out = []
        for cnt in contours:
            area_m2 = cv2.contourArea(cnt) / (self.ppm ** 2)
            if area_m2 < self.min_blob_area:
                continue
            (cx, cy), (w, h), ang = cv2.minAreaRect(cnt)
            if min(w, h) < 1:
                continue
            aspect = max(w, h) / min(w, h)
            per = cv2.arcLength(cnt, True)
            circ = 4.0 * math.pi * cv2.contourArea(cnt) / (per * per + 1e-9)
            long_deg = ang if w >= h else ang + 90.0
            yaw = wrap(-math.radians(long_deg))
            (ex, ey), er = cv2.minEnclosingCircle(cnt)
            out.append({
                'area': area_m2, 'aspect': aspect, 'circ': circ,
                'rect': (cx, cy), 'size_px': (w, h),
                'circle': (ex, ey), 'radius_px': er,
                'yaw': yaw, 'cnt': cnt
            })
        return out

    def _box_candidate(self, blobs):
        best = None
        for b in blobs:
            min_dim_m = min(b['size_px']) / self.ppm
            if (self.box_min_aspect <= b['aspect'] <= 2.8 and min_dim_m >= self.box_min_dim_m
                    and self.box_min_area_ratio * self.box_area <= b['area'] <= 2.2 * self.box_area):
                diff = abs(b['aspect'] - 1.8) + abs(b['area'] - self.box_area) / self.box_area
                if best is None or diff < best[0]:
                    best = (diff, b)
        return best[1] if best else None

    def _ball_candidates(self, blobs):
        balls = []
        for b in blobs:
            if b['aspect'] < 1.9 and b['circ'] >= 0.35 and 0.25 * self.ball_area <= b['area'] <= 4.0 * self.ball_area:
                if self.robot_pose is not None and self.robot_mask_r > 0.0:
                    ex, ey = b['circle']
                    bx, by = self.c.px_to_map(ex / self.scale, ey / self.scale, self.c.ball_radius)
                    if math.hypot(bx - self.robot_pose[0], by - self.robot_pose[1]) < self.robot_mask_r:
                        continue
                balls.append(b)
        return balls

    def _finish_group(self, blobs):
        discs = [b for b in blobs if b['aspect'] < 1.9 and b['circ'] >= 0.50 and
                 0.35 * self.disc_area <= b['area'] <= 3.5 * self.disc_area]
        if len(discs) < 3:
            return None
        pts = np.array([d['circle'] for d in discs], dtype=float)
        sp_px = self.c.finish_spacing * self.ppm
        best = None
        for i in range(len(pts)):
            d = np.linalg.norm(pts - pts[i], axis=1)
            near = np.where(d < 1.35 * sp_px)[0]
            if len(near) >= 3 and (best is None or len(near) > len(best)):
                best = near
        if best is None:
            return None
        grp = pts[best][:3] if len(best) == 3 else pts[best]
        line = cv2.fitLine(grp.astype(np.float32), cv2.DIST_L2, 0, 0.01, 0.01).ravel()
        vx, vy = float(line[0]), float(line[1])
        centre = grp.mean(axis=0)
        return centre[0], centre[1], vx, vy, grp

    def on_image(self, msg) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_pub < self.min_period:
            return
        self.last_pub = now
        img = msg_to_bgr(msg)
        small = cv2.resize(img, None, fx=self.scale, fy=self.scale, interpolation=cv2.INTER_AREA)
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        c = self.c

        # 1. Deteksi Blobs
        blue_blobs = self._blobs(hsv, 'blue')
        green_blobs = self._blobs(hsv, 'green')
        red_blobs = self._blobs(hsv, 'red')

        found = {}
        # Objek 11 (Kotak Biru)
        b_box = self._box_candidate(blue_blobs)
        if b_box:
            u, v = np.array(b_box['rect']) / self.scale
            x, y = c.px_to_map(u, v, self.blue_box['height'] * 0.5)
            found['blue'] = (x, y, b_box['yaw'])

        # Objek 12 (Kotak Hijau)
        g_box = self._box_candidate(green_blobs)
        if g_box:
            u, v = np.array(g_box['rect']) / self.scale
            x, y = c.px_to_map(u, v, self.green_box['height'] * 0.5)
            found['green'] = (x, y, g_box['yaw'])

        # Objek 13 (Finish 3 Bola Biru)
        finish_res = self._finish_group(blue_blobs)
        if finish_res:
            u, v = finish_res[0] / self.scale, finish_res[1] / self.scale
            x, y = c.px_to_map(u, v, self.finish_h * 0.5)
            yaw = math.atan2(-finish_res[3], finish_res[2])
            yaw = wrap(2 * yaw) / 2
            found['finish'] = (x, y, yaw)

        # 2. Deteksi Bola Gerbang Merah & Hijau
        red_balls = self._ball_candidates(red_blobs)
        green_balls = self._ball_candidates([b for b in green_blobs if b != g_box])

        red_pts = []
        for rb in red_balls:
            u, v = np.array(rb['circle']) / self.scale
            rx, ry = c.px_to_map(u, v, c.ball_radius)
            red_pts.append((rx, ry, rb['circle']))

        green_pts = []
        for gb in green_balls:
            u, v = np.array(gb['circle']) / self.scale
            gx, gy = c.px_to_map(u, v, c.ball_radius)
            green_pts.append((gx, gy, gb['circle']))

        # 3. Dynamic Pairing: Hungarian minimum-cost 1-to-1 matching
        detected_pairs = []
        if red_pts and green_pts:
            cost_mat = np.full((len(red_pts), len(green_pts)), 1e6, dtype=float)
            for ri, (rx, ry, _) in enumerate(red_pts):
                for gi, (gx, gy, _) in enumerate(green_pts):
                    d = math.hypot(gx - rx, gy - ry)
                    if self.pair_min_m <= d <= self.pair_max_m:
                        cost_mat[ri, gi] = d
            for ri, gi in min_cost_bipartite(cost_mat):
                rx, ry, r_px = red_pts[ri]
                gx, gy, g_px = green_pts[gi]
                geom = compute_gate_geometry((rx, ry), (gx, gy), approach_dist=c.gate_approach)
                detected_pairs.append({
                    'red': (rx, ry),
                    'green': (gx, gy),
                    'red_px': r_px,
                    'green_px': g_px,
                    'geom': geom
                })

        # Buang pasangan duplikat yang terlalu berimpit (<8 cm) akibat pantulan/noise warna
        dedup_pairs = []
        for p in sorted(detected_pairs, key=lambda item: item['geom']['gap']):
            cx, cy = p['geom']['center']
            if all(math.hypot(cx - q['geom']['center'][0], cy - q['geom']['center'][1]) >= 0.08
                   for q in dedup_pairs):
                dedup_pairs.append(p)

        # 4. Asosiasikan ke ID Gerbang agar nomor gerbang berurutan & konsisten
        unassigned_pairs = list(dedup_pairs)
        active_gates = {}
        if self.only_detected_gates:
            if not hasattr(self, 'live_gate_tracks'):
                self.live_gate_tracks = {}
            if self.lock_gates_on_start and self.gates_locked and self.live_gate_tracks:
                # Kunci penuh ID & posisi gerbang setelah START: tidak pernah buat ID baru/lompat ke gerbang lain
                new_tracks = {}
                for gid, old in sorted(self.live_gate_tracks.items()):
                    best_p_idx, best_d = None, 1e9
                    for p_idx, pair in enumerate(unassigned_pairs):
                        d = math.hypot(pair['geom']['center'][0] - old['center'][0],
                                       pair['geom']['center'][1] - old['center'][1])
                        dot = (pair['geom']['normal'][0] * old['normal'][0]
                               + pair['geom']['normal'][1] * old['normal'][1])
                        if d < 0.08 and abs(dot) > 0.75 and d < best_d:
                            best_d, best_p_idx = d, p_idx
                    if best_p_idx is not None:
                        matched = unassigned_pairs.pop(best_p_idx)
                        nr = [0.75 * old['red'][0] + 0.25 * matched['red'][0],
                              0.75 * old['red'][1] + 0.25 * matched['red'][1]]
                        ng = [0.75 * old['green'][0] + 0.25 * matched['green'][0],
                              0.75 * old['green'][1] + 0.25 * matched['green'][1]]
                        ug = compute_gate_geometry(nr, ng, approach_dist=c.gate_approach)
                        flip = (ug['normal'][0] * old['normal'][0] + ug['normal'][1] * old['normal'][1]) < 0.0
                        g_data = make_gate_dict(gid, nr, ng, ug, flip_dir=flip, last_seen=now)
                    else:
                        g_data = old
                    new_tracks[gid] = g_data
                    active_gates[gid] = g_data
                self.live_gate_tracks = new_tracks
            elif self.order_from_robot and self.nav_state == 'IDLE' and self.robot_pose is not None and unassigned_pairs:
                # Saat menunggu START: urutkan G01..GN berantai mulai dari gerbang terdekat robot
                rx_p, ry_p, ryaw_p = self.robot_pose
                rem = list(unassigned_pairs)
                ordered = []
                cur_xy = (rx_p, ry_p)
                first = True
                while rem:
                    def _cost(p, cxy=cur_xy, is_first=first):
                        cx, cy = p['geom']['center']
                        d = math.hypot(cx - cxy[0], cy - cxy[1])
                        if is_first:
                            ang = math.atan2(cy - cxy[1], cx - cxy[0])
                            d += 0.12 * abs(wrap(ang - ryaw_p))
                        return d
                    rem.sort(key=_cost)
                    nxt = rem.pop(0)
                    ordered.append(nxt)
                    cur_xy = nxt['geom']['center']
                    first = False

                new_tracks = {}
                prev_xy = (rx_p, ry_p)
                for idx_g, pair in enumerate(ordered, start=1):
                    ug = pair['geom']
                    cx, cy = ug['center']
                    flip = False
                    if self.auto_gate_direction:
                        dvx, dvy = cx - prev_xy[0], cy - prev_xy[1]
                        if (ug['normal'][0] * dvx + ug['normal'][1] * dvy) < 0.0:
                            flip = True
                    prev_xy = (cx, cy)
                    old = self.live_gate_tracks.get(idx_g)
                    if old is not None and math.hypot(cx - old['center'][0], cy - old['center'][1]) < 0.25:
                        nr = [0.6 * old['red'][0] + 0.4 * pair['red'][0],
                              0.6 * old['red'][1] + 0.4 * pair['red'][1]]
                        ng = [0.6 * old['green'][0] + 0.4 * pair['green'][0],
                              0.6 * old['green'][1] + 0.4 * pair['green'][1]]
                        ug = compute_gate_geometry(nr, ng, approach_dist=c.gate_approach)
                        g_data = make_gate_dict(idx_g, nr, ng, ug, flip_dir=flip, last_seen=now)
                    else:
                        g_data = make_gate_dict(idx_g, pair['red'], pair['green'], ug, flip_dir=flip, last_seen=now)
                    new_tracks[idx_g] = g_data
                    active_gates[idx_g] = g_data
                self.live_gate_tracks = new_tracks
                self.next_dyn_gate_id = len(ordered) + 1
            else:
                new_tracks = {}
                for gid, old in list(self.live_gate_tracks.items()):
                    best_p_idx, best_d = None, 1e9
                    for p_idx, pair in enumerate(unassigned_pairs):
                        d = math.hypot(pair['geom']['center'][0] - old['center'][0],
                                       pair['geom']['center'][1] - old['center'][1])
                        if d < 0.45 and d < best_d:
                            best_d, best_p_idx = d, p_idx
                    if best_p_idx is not None:
                        matched = unassigned_pairs.pop(best_p_idx)
                        nr = [0.6 * old['red'][0] + 0.4 * matched['red'][0],
                              0.6 * old['red'][1] + 0.4 * matched['red'][1]]
                        ng = [0.6 * old['green'][0] + 0.4 * matched['green'][0],
                              0.6 * old['green'][1] + 0.4 * matched['green'][1]]
                        ug = compute_gate_geometry(nr, ng, approach_dist=c.gate_approach)
                        flip = (ug['normal'][0] * old['normal'][0] + ug['normal'][1] * old['normal'][1]) < 0.0
                        g_data = make_gate_dict(gid, nr, ng, ug, flip_dir=flip, last_seen=now)
                        new_tracks[gid] = g_data
                        active_gates[gid] = g_data
                    elif now - old.get('last_seen', now) < 1.5:
                        new_tracks[gid] = old
                        active_gates[gid] = old
                for pair in unassigned_pairs:
                    gid = self.next_dyn_gate_id
                    self.next_dyn_gate_id += 1
                    ug = pair['geom']
                    g_data = make_gate_dict(gid, pair['red'], pair['green'], ug, flip_dir=False, last_seen=now)
                    new_tracks[gid] = g_data
                    active_gates[gid] = g_data
                self.live_gate_tracks = new_tracks
        else:
            for idx in sorted(self.gates_history.keys()):
                old = self.gates_history[idx]
                best_p_idx = None
                best_d = 1e9
                for p_idx, pair in enumerate(unassigned_pairs):
                    d = math.hypot(pair['geom']['center'][0] - old['center'][0],
                                   pair['geom']['center'][1] - old['center'][1])
                    if d < 1.8 and d < best_d:
                        best_d = d
                        best_p_idx = p_idx
                if best_p_idx is not None:
                    matched = unassigned_pairs.pop(best_p_idx)
                    new_r = [0.6 * old['red'][0] + 0.4 * matched['red'][0],
                             0.6 * old['red'][1] + 0.4 * matched['red'][1]]
                    new_g = [0.6 * old['green'][0] + 0.4 * matched['green'][0],
                             0.6 * old['green'][1] + 0.4 * matched['green'][1]]
                    updated_geom = compute_gate_geometry(new_r, new_g, approach_dist=c.gate_approach)
                    g_data = {
                        'id': idx,
                        'red': new_r,
                        'green': new_g,
                        'center': [float(updated_geom['center'][0]), float(updated_geom['center'][1])],
                        'normal': [float(updated_geom['normal'][0]), float(updated_geom['normal'][1])],
                        'heading': float(updated_geom['heading']),
                        'gap': float(updated_geom['gap']),
                        'approach': [float(updated_geom['approach'][0]), float(updated_geom['approach'][1])],
                        'exit': [float(updated_geom['exit'][0]), float(updated_geom['exit'][1])]
                    }
                    self.gates_history[idx] = g_data
                    active_gates[idx] = g_data
                else:
                    active_gates[idx] = old

        # 5. Publish Pose Objek 11, 12, 13
        for name, (x, y, yaw) in found.items():
            old = self.state.get(name)
            if old is not None and math.hypot(x - old[0], y - old[1]) < 0.08:
                x = 0.7 * old[0] + 0.3 * x
                y = 0.7 * old[1] + 0.3 * y
                s = 0.7 * math.sin(2 * old[2]) + 0.3 * math.sin(2 * yaw)
                k = 0.7 * math.cos(2 * old[2]) + 0.3 * math.cos(2 * yaw)
                yaw = 0.5 * math.atan2(s, k)
            self.state[name] = (x, y, yaw)
            out = PoseStamped()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = 'map'
            out.pose.position.x, out.pose.position.y = float(x), float(y)
            qx, qy, qz, qw = quat_from_yaw(yaw)
            out.pose.orientation.x, out.pose.orientation.y = qx, qy
            out.pose.orientation.z, out.pose.orientation.w = qz, qw
            self.obj_pubs[name].publish(out)

        # 6. Publish Dynamic Gates JSON & daftar objek yang tampak di frame ini
        gates_msg = String()
        gates_msg.data = json.dumps(list(active_gates.values()))
        self.gates_pub.publish(gates_msg)
        self.present_pub.publish(String(data=json.dumps({
            'present': sorted(found.keys()),
            'gates_count': len(active_gates),
        })))

        # 7. Render Annotated Webcam View ("Webcam View Atas") - Tactical Naval ASV HUD
        disp = img.copy()
        h_w = disp.shape[1]
        h_h = disp.shape[0]

        # A. Tactical Viewfinder Surveillance Corners
        b_len = 50
        for (bx, by, dx, dy) in [(45, 80, b_len, b_len), (h_w - 45, 80, -b_len, b_len),
                                 (45, h_h - 60, b_len, -b_len), (h_w - 45, h_h - 60, -b_len, -b_len)]:
            cv2.line(disp, (bx, by), (bx + dx, by), (130, 180, 220), 2, cv2.LINE_AA)
            cv2.line(disp, (bx, by), (bx, by + dy), (130, 180, 220), 2, cv2.LINE_AA)

        # Cardinal Orientation Guides
        for text, pt in [('NORTH ^', (h_w // 2 - 28, 84)), ('SOUTH v', (h_w // 2 - 28, h_h - 60)),
                         ('< WEST', (22, h_h // 2 + 5)), ('EAST >', (h_w - 74, h_h // 2 + 5))]:
            cv2.putText(disp, text, pt, cv2.FONT_HERSHEY_DUPLEX, 0.40, (120, 165, 200), 1, cv2.LINE_AA)

        # Center Radar Crosshair
        cx_mid, cy_mid = h_w // 2, h_h // 2
        cv2.circle(disp, (cx_mid, cy_mid), 36, (120, 170, 210), 1, cv2.LINE_AA)
        cv2.circle(disp, (cx_mid, cy_mid), 4, (120, 170, 210), -1)
        cv2.line(disp, (cx_mid - 48, cy_mid), (cx_mid - 12, cy_mid), (120, 170, 210), 1, cv2.LINE_AA)
        cv2.line(disp, (cx_mid + 12, cy_mid), (cx_mid + 48, cy_mid), (120, 170, 210), 1, cv2.LINE_AA)
        cv2.line(disp, (cx_mid, cy_mid - 48), (cx_mid, cy_mid - 12), (120, 170, 210), 1, cv2.LINE_AA)
        cv2.line(disp, (cx_mid, cy_mid + 12), (cx_mid, cy_mid + 48), (120, 170, 210), 1, cv2.LINE_AA)

        # B. Gambar Jalur Rencana (A* Path Planning) dengan Efek Laser Glow
        if self.planned_path and len(self.planned_path) >= 2:
            pts_px = []
            for px, py in self.planned_path:
                u, v = c.map_to_px(px, py, 0.0)
                pts_px.append([int(round(u)), int(round(v))])
            if len(pts_px) >= 2:
                pts_arr = np.array(pts_px, dtype=np.int32).reshape((-1, 1, 2))
                # Outer glow
                cv2.polylines(disp, [pts_arr], False, (0, 130, 255), 6, cv2.LINE_AA)
                # Inner line
                cv2.polylines(disp, [pts_arr], False, (0, 235, 255), 2, cv2.LINE_AA)
                # Waypoint beacon di titik tujuan
                end_pt = (pts_px[-1][0], pts_px[-1][1])
                cv2.circle(disp, end_pt, 8, (0, 255, 255), -1)
                cv2.circle(disp, end_pt, 14, (0, 150, 255), 2, cv2.LINE_AA)
                cv2.circle(disp, end_pt, 20, (0, 100, 255), 1, cv2.LINE_AA)

        # A2. Batas Arena Keamanan (Dinding Kayu / Keep-in Zone)
        if len(self.arena_bounds) == 4:
            bx0, bx1, by0, by1 = self.arena_bounds
            p_tl = c.map_to_px(bx0, by1, 0.0)
            p_br = c.map_to_px(bx1, by0, 0.0)
            tl = (int(round(p_tl[0])), int(round(p_tl[1])))
            br = (int(round(p_br[0])), int(round(p_br[1])))
            cv2.rectangle(disp, tl, br, (0, 200, 255), 2, cv2.LINE_AA)
            cv2.putText(disp, "BATAS ARENA AMAN", (tl[0] + 8, tl[1] + 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 200, 255), 1, cv2.LINE_AA)

        # C. Gambar Bola Gerbang Merah & Hijau (Concentric Range Rings + Batas Aman)
        safe_r_px = int(round(c.meters_to_px(self.obstacle_clearance_m))) if self.obstacle_clearance_m > 0.0 else 0
        for rx, ry, r_px in red_pts:
            u, v = int(round(r_px[0] / self.scale)), int(round(r_px[1] / self.scale))
            if safe_r_px > 14:
                cv2.circle(disp, (u, v), safe_r_px, (0, 120, 255), 1, cv2.LINE_AA)
            cv2.circle(disp, (u, v), 14, (0, 0, 235), 2, cv2.LINE_AA)
            cv2.circle(disp, (u, v), 5, (0, 0, 255), -1)

        for gx, gy, g_px in green_pts:
            u, v = int(round(g_px[0] / self.scale)), int(round(g_px[1] / self.scale))
            if safe_r_px > 14:
                cv2.circle(disp, (u, v), safe_r_px, (0, 185, 110), 1, cv2.LINE_AA)
            cv2.circle(disp, (u, v), 14, (0, 235, 0), 2, cv2.LINE_AA)
            cv2.circle(disp, (u, v), 5, (0, 255, 0), -1)

        # D. Gambar Koridor & Arah Gerbang Dinamis
        for gid, g in active_gates.items():
            ru, rv = c.map_to_px(g['red'][0], g['red'][1], c.ball_radius)
            gu, gv = c.map_to_px(g['green'][0], g['green'][1], c.ball_radius)
            cu, cv_pt = c.map_to_px(g['center'][0], g['center'][1], c.ball_radius)
            if not (0 <= cu < disp.shape[1] and 0 <= cv_pt < disp.shape[0]):
                continue

            r_pt = (int(round(ru)), int(round(rv)))
            g_pt = (int(round(gu)), int(round(gv)))
            c_pt = (int(round(cu)), int(round(cv_pt)))

            # Corridor line
            cv2.line(disp, r_pt, g_pt, (200, 215, 235), 2, cv2.LINE_AA)
            # Midpoint transit diamond
            cv2.drawMarker(disp, c_pt, (0, 245, 255), markerType=cv2.MARKER_DIAMOND, markerSize=12, thickness=2)

            # Directional vector arrow (ringkas agar fokus di titik tengah checkpoint)
            nx, ny = g['normal']
            arr_len = 0.09 if c.size <= 2.5 else 0.30
            arr_x = g['center'][0] + nx * arr_len
            arr_y = g['center'][1] + ny * arr_len
            au, av = c.map_to_px(arr_x, arr_y, c.ball_radius)
            cv2.arrowedLine(disp, c_pt, (int(round(au)), int(round(av))), (0, 215, 255), 2, tipLength=0.32)

            # High-contrast Gate ID Badge
            gx_tag, gy_tag = c_pt[0] - 18, c_pt[1] - 14
            cv2.rectangle(disp, (gx_tag - 4, gy_tag - 14), (gx_tag + 38, gy_tag + 4), (20, 25, 32), -1)
            cv2.rectangle(disp, (gx_tag - 4, gy_tag - 14), (gx_tag + 38, gy_tag + 4), (80, 110, 140), 1)
            cv2.putText(disp, f"G{gid:02d}", (gx_tag, gy_tag),
                        cv2.FONT_HERSHEY_DUPLEX, 0.40, (255, 255, 255), 1, cv2.LINE_AA)

        # E. Gambar Objek 11 (Biru), 12 (Hijau), 13 (Finish Dock) dengan Reticle Taktis
        def draw_tactical_target(pts_rect, color, label):
            cv2.polylines(disp, [pts_rect], True, color, 2, cv2.LINE_AA)
            for i in range(4):
                p1 = pts_rect[i]
                p2 = pts_rect[(i + 1) % 4]
                p0 = pts_rect[(i - 1) % 4]
                v1 = (p2 - p1).astype(float)
                v0 = (p0 - p1).astype(float)
                l1, l0 = np.linalg.norm(v1), np.linalg.norm(v0)
                if l1 > 0:
                    v1 = (v1 / l1 * min(18.0, l1 * 0.35)).astype(int)
                if l0 > 0:
                    v0 = (v0 / l0 * min(18.0, l0 * 0.35)).astype(int)
                cv2.line(disp, tuple(p1), tuple(p1 + v1), (255, 255, 255), 3, cv2.LINE_AA)
                cv2.line(disp, tuple(p1), tuple(p1 + v0), (255, 255, 255), 3, cv2.LINE_AA)
            cx_o = int(np.mean(pts_rect[:, 0]))
            cy_o = int(np.mean(pts_rect[:, 1]))
            cv2.drawMarker(disp, (cx_o, cy_o), color, cv2.MARKER_CROSS, 14, 1, cv2.LINE_AA)
            # High-contrast tag pill
            tag_w = len(label) * 9 + 18
            cv2.rectangle(disp, (cx_o - tag_w // 2, cy_o - 42), (cx_o + tag_w // 2, cy_o - 18), (20, 24, 30), -1)
            cv2.rectangle(disp, (cx_o - tag_w // 2, cy_o - 42), (cx_o + tag_w // 2, cy_o - 18), color, 1)
            cv2.putText(disp, label, (cx_o - tag_w // 2 + 8, cy_o - 25), cv2.FONT_HERSHEY_DUPLEX, 0.44, (255, 255, 255), 1, cv2.LINE_AA)

        if b_box:
            pts = cv2.boxPoints(((b_box['rect'][0] / self.scale, b_box['rect'][1] / self.scale),
                                 (b_box['size_px'][0] / self.scale, b_box['size_px'][1] / self.scale),
                                 -math.degrees(b_box['yaw']))).astype(np.int32)
            draw_tactical_target(pts, (255, 140, 0), "OBJ-11 [BLUE]")

        if g_box:
            pts = cv2.boxPoints(((g_box['rect'][0] / self.scale, g_box['rect'][1] / self.scale),
                                 (g_box['size_px'][0] / self.scale, g_box['size_px'][1] / self.scale),
                                 -math.degrees(g_box['yaw']))).astype(np.int32)
            draw_tactical_target(pts, (0, 230, 80), "OBJ-12 [GREEN]")

        if finish_res:
            fu, fv = int(round(finish_res[0] / self.scale)), int(round(finish_res[1] / self.scale))
            cv2.circle(disp, (fu, fv), 24, (255, 160, 0), 2, cv2.LINE_AA)
            cv2.circle(disp, (fu, fv), 12, (255, 200, 0), 1, cv2.LINE_AA)
            cv2.drawMarker(disp, (fu, fv), (255, 160, 0), markerType=cv2.MARKER_CROSS, markerSize=18, thickness=1)
            cv2.rectangle(disp, (fu - 80, fv - 44), (fu + 80, fv - 20), (20, 24, 30), -1)
            cv2.rectangle(disp, (fu - 80, fv - 44), (fu + 80, fv - 20), (255, 160, 0), 1)
            cv2.putText(disp, "OBJ-13 [FINISH DOCK]", (fu - 74, fv - 27),
                        cv2.FONT_HERSHEY_DUPLEX, 0.44, (255, 255, 255), 1, cv2.LINE_AA)

        # F. Gambar Robot DT-14 ASV & 3 Lampu LED
        led_blue_on = self.led_status['blue'] or (self.nav_state == 'OBJ_11_AT')
        led_green_on = self.led_status['green'] or (self.nav_state == 'OBJ_12_AT')
        led_red_on = self.led_status['red'] or (self.nav_state == 'DONE')

        if self.yellow_pose is not None and (self.vision_compare is None or self.vision_compare.get('yellow')):
            yx, yy, yyaw = self.yellow_pose
            yu, yv = c.map_to_px(yx, yy, c.robot_marker_z)
            yc = (int(round(yu)), int(round(yv)))
            if 0 <= yc[0] < disp.shape[1] and 0 <= yc[1] < disp.shape[0]:
                cv2.drawMarker(disp, yc, (0, 235, 255), markerType=cv2.MARKER_DIAMOND, markerSize=14, thickness=2)
                ytu, ytv = c.map_to_px(yx + math.cos(yyaw) * 0.16, yy + math.sin(yyaw) * 0.16, c.robot_marker_z)
                cv2.arrowedLine(disp, yc, (int(round(ytu)), int(round(ytv))), (0, 220, 255), 2, tipLength=0.35)

        if self.robot_pose is not None:
            rx, ry, ryaw = self.robot_pose
            ru, rv = c.map_to_px(rx, ry, c.robot_marker_z)
            rc = (int(round(ru)), int(round(rv)))

            # Hull footprint robot DT-14 (panjang 0.130m, lebar 0.136m)
            # Ditambahkan haluan runcing (bow) agar orientasi ASV maritim sangat jelas
            half_l = 0.065
            half_w = 0.068
            cos_y, sin_y = math.cos(ryaw), math.sin(ryaw)
            hull_coords = [
                (-half_l, -half_w),
                (half_l * 0.5, -half_w),
                (half_l * 1.15, 0.0),      # Ujung haluan (bow)
                (half_l * 0.5, half_w),
                (-half_l, half_w)
            ]
            f_pts = []
            for (lx, ly) in hull_coords:
                gx = rx + lx * cos_y - ly * sin_y
                gy = ry + lx * sin_y + ly * cos_y
                pu, pv = c.map_to_px(gx, gy, c.robot_marker_z)
                f_pts.append([int(round(pu)), int(round(pv))])
            cv2.fillPoly(disp, [np.array(f_pts, dtype=np.int32)], (35, 42, 52))
            cv2.polylines(disp, [np.array(f_pts, dtype=np.int32)], True, (240, 245, 255), 2, cv2.LINE_AA)

            # Tactical Radar sweeping rings
            cv2.circle(disp, rc, 24, (0, 180, 255), 1, cv2.LINE_AA)
            cv2.circle(disp, rc, 6, (255, 255, 255), -1)

            # Heading pointer vector
            tip_x = rx + math.cos(ryaw) * 0.26
            tip_y = ry + math.sin(ryaw) * 0.26
            tu, tv = c.map_to_px(tip_x, tip_y, c.robot_marker_z)
            cv2.arrowedLine(disp, rc, (int(round(tu)), int(round(tv))), (0, 70, 255), 2, tipLength=0.35)

            # Label DT-14 ASV
            cv2.putText(disp, "DT-14 [LIVE]", (rc[0] + 20, rc[1] + 5),
                        cv2.FONT_HERSHEY_DUPLEX, 0.44, (255, 255, 255), 1, cv2.LINE_AA)

            # 3 Lampu LED fisik pada bodi robot (sesuai URDF: X=+0.050m, Y=-0.035, 0.000, +0.035)
            led_configs = [
                (0.050, -0.035, led_red_on, (0, 0, 255), (0, 0, 70)),      # Merah (kanan)
                (0.050, 0.000, led_green_on, (0, 255, 0), (0, 70, 0)),     # Hijau (tengah)
                (0.050, 0.035, led_blue_on, (255, 210, 0), (70, 40, 0))   # Biru (kiri)
            ]
            for (ox, oy, is_on, bgr_on, bgr_off) in led_configs:
                lx = rx + ox * cos_y - oy * sin_y
                ly = ry + ox * sin_y + oy * cos_y
                lu, lv = c.map_to_px(lx, ly, c.robot_marker_z + 0.01)
                l_pt = (int(round(lu)), int(round(lv)))
                if 0 <= l_pt[0] < disp.shape[1] and 0 <= l_pt[1] < disp.shape[0]:
                    if is_on:
                        # Halo berpendar terang
                        cv2.circle(disp, l_pt, 16, bgr_on, 1, cv2.LINE_AA)
                        cv2.circle(disp, l_pt, 11, bgr_on, 2, cv2.LINE_AA)
                        cv2.circle(disp, l_pt, 6, (255, 255, 255), -1)
                        cv2.circle(disp, l_pt, 4, bgr_on, -1)
                    else:
                        cv2.circle(disp, l_pt, 4, bgr_off, -1)
                        cv2.circle(disp, l_pt, 5, (50, 60, 70), 1, cv2.LINE_AA)

        # G. Top HUD Bar (High-Tech Naval Command Dashboard)
        cv2.rectangle(disp, (0, 0), (h_w, 64), (20, 24, 30), -1)
        cv2.line(disp, (0, 64), (h_w, 64), (140, 190, 230), 2)
        cv2.line(disp, (0, 66), (h_w, 66), (40, 80, 120), 1)

        # 1. Title Badge (Left)
        cv2.rectangle(disp, (14, 10), (330, 54), (30, 38, 48), -1)
        cv2.rectangle(disp, (14, 10), (330, 54), (75, 100, 130), 1)
        cv2.putText(disp, "DT-14 COAST GUARD ASV", (26, 32), cv2.FONT_HERSHEY_DUPLEX, 0.54, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(disp, "OVERHEAD TACTICAL HUD [LIVE]", (26, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (160, 205, 230), 1, cv2.LINE_AA)

        # 2. Gate Counter Badge (Center-Left)
        target_gates = len(active_gates) if self.only_detected_gates else len(c.gates)
        g_col = (0, 240, 140) if (len(detected_pairs) > 0 and len(detected_pairs) == target_gates) else (0, 190, 255)
        cv2.rectangle(disp, (342, 10), (510, 54), (30, 38, 48), -1)
        cv2.rectangle(disp, (342, 10), (510, 54), (75, 100, 130), 1)
        gate_label = f"GATES: {len(detected_pairs)}" if self.only_detected_gates else f"GATES: {len(detected_pairs)}/{len(c.gates)}"
        cv2.putText(disp, gate_label, (358, 38), cv2.FONT_HERSHEY_DUPLEX, 0.54, g_col, 1, cv2.LINE_AA)

        # 3. Mission Status Pill (Center)
        is_idle = (self.nav_state == 'IDLE')
        if is_idle:
            st_text, st_col = "[READY] PRESS [ENTER]", (0, 215, 255)
        elif self.nav_state == 'GATES':
            st_text, st_col = "> NAVIGATING GATES [LIVE]", (0, 240, 140)
        elif self.nav_state == 'OBJ_11_APPROACH':
            st_text, st_col = "> EN ROUTE: BALOK BIRU (11)", (255, 190, 0)
        elif self.nav_state == 'OBJ_11_AT':
            st_text, st_col = "* PHOTO CAPTURE: BALOK BIRU (11)", (255, 230, 0)
        elif self.nav_state == 'OBJ_12_APPROACH':
            st_text, st_col = "> EN ROUTE: BALOK HIJAU (12)", (100, 240, 100)
        elif self.nav_state == 'OBJ_12_AT':
            st_text, st_col = "* PHOTO CAPTURE: BALOK HIJAU (12)", (0, 255, 100)
        elif self.nav_state == 'FINISH_APPROACH':
            st_text, st_col = "> EN ROUTE: FINISH DOCK (13)", (0, 215, 255)
        elif self.nav_state == 'DONE':
            st_text, st_col = "* MISSION COMPLETE", (0, 235, 255)
        else:
            st_text, st_col = f"STATUS: {self.nav_state}", (0, 255, 140)

        cv2.rectangle(disp, (522, 10), (840, 54), (30, 38, 48), -1)
        cv2.rectangle(disp, (522, 10), (840, 54), (75, 100, 130), 1)
        cv2.putText(disp, st_text, (536, 38), cv2.FONT_HERSHEY_DUPLEX, 0.48, st_col, 1, cv2.LINE_AA)

        # 4. LED Telemetry Pod (Right)
        cv2.rectangle(disp, (852, 10), (h_w - 14, 54), (30, 38, 48), -1)
        cv2.rectangle(disp, (852, 10), (h_w - 14, 54), (75, 100, 130), 1)
        cv2.putText(disp, "LEDS:", (864, 38), cv2.FONT_HERSHEY_DUPLEX, 0.46, (180, 200, 220), 1, cv2.LINE_AA)

        # LED Merah
        col_r = (0, 0, 255) if led_red_on else (0, 0, 75)
        cv2.circle(disp, (935, 32), 8, col_r, -1)
        if led_red_on:
            cv2.circle(disp, (935, 32), 12, col_r, 1, cv2.LINE_AA)
            cv2.circle(disp, (935, 32), 4, (255, 255, 255), -1)
        cv2.putText(disp, "R:DONE", (949, 37), cv2.FONT_HERSHEY_DUPLEX, 0.44, col_r, 1, cv2.LINE_AA)

        # LED Hijau
        col_g = (0, 255, 0) if led_green_on else (0, 75, 0)
        cv2.circle(disp, (1048, 32), 8, col_g, -1)
        if led_green_on:
            cv2.circle(disp, (1048, 32), 12, col_g, 1, cv2.LINE_AA)
            cv2.circle(disp, (1048, 32), 4, (255, 255, 255), -1)
        cv2.putText(disp, "G:FOTO", (1062, 37), cv2.FONT_HERSHEY_DUPLEX, 0.44, col_g, 1, cv2.LINE_AA)

        # LED Biru
        col_b = (255, 210, 0) if led_blue_on else (80, 40, 0)
        cv2.circle(disp, (1160, 32), 8, col_b, -1)
        if led_blue_on:
            cv2.circle(disp, (1160, 32), 12, col_b, 1, cv2.LINE_AA)
            cv2.circle(disp, (1160, 32), 4, (255, 255, 255), -1)
        cv2.putText(disp, "B:FOTO", (1174, 37), cv2.FONT_HERSHEY_DUPLEX, 0.44, col_b, 1, cv2.LINE_AA)

        # H. Bottom Tactical Telemetry Bar
        cv2.rectangle(disp, (0, h_h - 48), (h_w, h_h), (20, 24, 30), -1)
        cv2.line(disp, (0, h_h - 48), (h_w, h_h - 48), (140, 190, 230), 1)

        if self.robot_pose is not None:
            rx, ry, ryaw = self.robot_pose
            deg_yaw = (math.degrees(ryaw)) % 360
            src_tag = ''
            if self.vision_compare:
                src = self.vision_compare.get('source', '')
                fk = self.vision_compare.get('front')
                dc = self.vision_compare.get('diff_cm')
                if src:
                    short_src = 'ARUCO+YLW' if src == 'ARUCO+YELLOW' else src
                    f_str = f'+{fk}' if fk else ''
                    src_tag = f"  [{short_src}{f_str}" + (f" d={dc:.1f}cm" if dc is not None else "") + "]"
            pose_str = f"ROBOT POSE: X={rx:+.2f}m  Y={ry:+.2f}m | HDG: {deg_yaw:05.1f} DEG{src_tag}"
        else:
            pose_str = "ROBOT POSE: ACQUIRING SENSOR FIX..."

        cv2.putText(disp, pose_str, (20, h_h - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (210, 225, 245), 1, cv2.LINE_AA)
        cv2.putText(disp, f"THEME: {c.theme_name.upper()}  |  ARENA: {c.size:.1f} x {c.size:.1f}m  |  CAM: {c.cam_w}x{c.cam_h}",
                    (670, h_h - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (160, 200, 230), 1, cv2.LINE_AA)

        need_ann = self.annotated_pub.get_subscription_count() > 0
        need_gui = self.show_gui and os.environ.get('DISPLAY')
        if need_ann or need_gui:
            disp_small = disp if disp.shape[1] <= 768 else cv2.resize(disp, (768, 768), interpolation=cv2.INTER_AREA)
            if need_ann:
                self.annotated_pub.publish(bgr_to_imgmsg(disp_small, header=msg.header))
            if need_gui:
                self.latest_disp = disp_small
                self._disp_dirty = True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
