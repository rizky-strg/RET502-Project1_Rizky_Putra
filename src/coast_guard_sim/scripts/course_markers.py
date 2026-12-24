#!/usr/bin/env python3
"""Publish lapangan sebagai MarkerArray (/course/markers) agar tampil 3D di RViz.

Statis : lantai, grid + huruf A-E / angka 1-5, dinding.
Dinamis: 10 pasang bola merah-hijau (mengikuti deteksi kamera dinamis /objects/gates),
         objek 11 (BIRU), 12 (HIJAU), 13 (FINISH, biru bulat).
         Posisinya mengikuti deteksi kamera secara real-time.
"""

import json
import math
import os
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from course_lib import Course, quat_from_yaw, yaw_from_quat  # noqa: E402

BLUE = (0.05, 0.20, 0.95, 1.0)
GREEN = (0.10, 0.80, 0.20, 1.0)
LABEL = {'blue': 'BIRU', 'green': 'HIJAU'}


class CourseMarkers(Node):
    def __init__(self) -> None:
        super().__init__('course_markers')
        self.declare_parameter('course_file', '')
        self.declare_parameter('frame', 'map')
        self.declare_parameter('pose_topic', '')
        course_file = str(self.get_parameter('course_file').value) or None
        self.c = Course(course_file)
        self.frame = str(self.get_parameter('frame').value)
        qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         history=QoSHistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(MarkerArray, '/course/markers', qos)
        self.static = self.build_static()

        # Posisi awal objek dinamis
        self.live = {
            'blue': (float(self.c.box_by_color['blue']['center'][0]), float(self.c.box_by_color['blue']['center'][1]),
                     self.c.box_by_color['blue']['yaw']),
            'green': (float(self.c.box_by_color['green']['center'][0]), float(self.c.box_by_color['green']['center'][1]),
                      self.c.box_by_color['green']['yaw']),
            'finish': (float(self.c.finish_center[0]), float(self.c.finish_center[1]), self.c.finish_yaw),
        }

        # Posisi dinamis 10 pasang gerbang
        self.live_gates = {}
        for g in self.c.gates:
            idx = int(g['index'])
            self.live_gates[idx] = {
                'id': idx,
                'red': [float(g['red'][0]), float(g['red'][1])],
                'green': [float(g['green'][0]), float(g['green'][1])],
                'center': [float(g['center'][0]), float(g['center'][1])]
            }

        for name in self.live:
            self.create_subscription(PoseStamped, f'/objects/{name}', lambda m, n=name: self.on_obj(n, m), 10)
        self.create_subscription(String, '/objects/gates', self.on_gates, 10)

        # Pose robot & status navigasi untuk visualisasi lampu LED di RViz
        self.robot_pose = None
        self.nav_state = 'IDLE'
        pose_topic = str(self.get_parameter('pose_topic').value).strip()
        if pose_topic:
            self.create_subscription(PoseStamped, pose_topic, self.on_robot_pose, 10)
        else:
            self.create_subscription(PoseStamped, '/robot/pose_gt', self.on_robot_pose, 10)
            self.create_subscription(PoseStamped, '/robot/pose_aruco', self.on_robot_pose, 10)
        self.create_subscription(String, '/navigator/state', self.on_nav_state, 10)

        self.publish()
        self.create_timer(0.2, self.publish)

    def on_robot_pose(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        self.robot_pose = (msg.pose.position.x, msg.pose.position.y, yaw_from_quat(q.x, q.y, q.z, q.w))

    def on_nav_state(self, msg: String) -> None:
        self.nav_state = msg.data.strip()

    def on_obj(self, name, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        self.live[name] = (msg.pose.position.x, msg.pose.position.y, yaw_from_quat(q.x, q.y, q.z, q.w))

    def on_gates(self, msg: String) -> None:
        try:
            gates = json.loads(msg.data)
            for g in gates:
                self.live_gates[int(g['id'])] = g
        except Exception:
            pass

    def mk(self, mid, kind, x, y, z, sx, sy, sz, rgba, yaw=0.0, ns='course', text=None):
        m = Marker()
        m.header.frame_id = self.frame
        m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
        qx, qy, qz, qw = quat_from_yaw(yaw)
        m.pose.orientation.x, m.pose.orientation.y = qx, qy
        m.pose.orientation.z, m.pose.orientation.w = qz, qw
        m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
        m.color.r, m.color.g, m.color.b, m.color.a = [float(v) for v in rgba]
        if text is not None:
            m.text = text
        return m

    def build_static(self):
        c = self.c
        out = []
        mid = 0
        s = c.size
        # Lantai
        out.append(self.mk(mid, Marker.CUBE, s / 2, s / 2, -0.005, s, s, 0.01, c.floor_rgba, ns='floor'))
        mid += 1
        # Lantai luar lapangan (putih bersih)
        out.append(self.mk(mid, Marker.CUBE, s / 2, s / 2, -0.010, s + 4.0, s + 4.0, 0.005,
                           tuple(c.outside_rgba), ns='outside_floor'))
        mid += 1
        n = c.grid_cells
        cell = s / n
        gcol = tuple(c.grid_rgba[:3]) + (1.0,)
        # Garis Grid
        for i in range(1, n):
            out.append(self.mk(mid, Marker.CUBE, i * cell, s / 2, 0.002, 0.012, s, 0.002, gcol, ns='grid'))
            mid += 1
            out.append(self.mk(mid, Marker.CUBE, s / 2, i * cell, 0.002, s, 0.012, 0.002, gcol, ns='grid'))
            mid += 1

        # Dinding Pembatas Maritim (Sesuai Tema Lapangan: Coastal Navy + Golden Sand Cap & Safety Corners)
        t, h = c.wall_t, c.wall_h
        wall_rgba = tuple(c.wall_rgba)
        navy_cap = tuple(c.wall_cap_rgba)
        corner_rgba = tuple(c.corner_rgba)
        off = s / 2 + t / 2

        # 4 Dinding utama
        for (x, y, sx, sy) in [(s / 2, s + t / 2, s + 2 * t, t), (s / 2, -t / 2, s + 2 * t, t),
                               (s + t / 2, s / 2, t, s), (-t / 2, s / 2, t, s)]:
            out.append(self.mk(mid, Marker.CUBE, x, y, h / 2, sx, sy, h, wall_rgba, ns='wall'))
            mid += 1
            # List atas dinding navy
            out.append(self.mk(mid, Marker.CUBE, x, y, h + 0.005, sx, sy, 0.01, navy_cap, ns='wall_cap'))
            mid += 1

        # 4 Tiang sudut keselamatan oranye
        for cx in (-t / 2, s + t / 2):
            for cy in (-t / 2, s + t / 2):
                out.append(self.mk(mid, Marker.CUBE, cx, cy, (h + 0.04) / 2, t * 1.5, t * 1.5, h + 0.04,
                                   corner_rgba, ns='corner_posts'))
                mid += 1

        return out

    def dynamic(self):
        c = self.c
        out = []

        # 1. Objek 11 & 12
        for name, color in (('blue', BLUE), ('green', GREEN)):
            b = c.box_by_color[name]
            x, y, yaw = self.live[name]
            h = b['height']
            out.append(self.mk(0, Marker.CUBE, x, y, h / 2, b['size'][0], b['size'][1], h, color,
                               yaw=yaw, ns=f'objek{b["number"]}'))

        # 2. Objek 13 (Finish 3 Bola Biru)
        x, y, fyaw = self.live['finish']
        for k, p in enumerate(c.finish_balls(x, y, fyaw)):
            out.append(self.mk(k, Marker.CYLINDER, p[0], p[1], c.finish_height / 2, 2 * c.finish_radius,
                               2 * c.finish_radius, c.finish_height, BLUE, ns='objek13'))

        # 3. Gerbang Dinamis 1..10 (Bola merah, hijau, garis ambang - tanpa label angka)
        r = c.ball_radius
        for gid, g in self.live_gates.items():
            rx, ry = g['red']
            gx, gy = g['green']
            cx, cy = g['center']
            dx, dy = gx - rx, gy - ry
            gate_len = (dx ** 2 + dy ** 2) ** 0.5
            yaw_gate = yaw_from_quat(0, 0, 0, 1) if gate_len < 1e-6 else math.atan2(dy, dx)

            # Bola Merah
            out.append(self.mk(gid * 4, Marker.SPHERE, rx, ry, r, 2 * r, 2 * r, 2 * r,
                               (0.95, 0.08, 0.08, 1.0), ns='live_ball_red'))
            # Bola Hijau
            out.append(self.mk(gid * 4 + 1, Marker.SPHERE, gx, gy, r, 2 * r, 2 * r, 2 * r,
                               (0.08, 0.88, 0.15, 1.0), ns='live_ball_green'))
            # Garis ambang lantai tipis semi-transparan (Tactical Threshold)
            out.append(self.mk(gid * 4 + 2, Marker.CUBE, cx, cy, 0.003, gate_len, 0.025, 0.003,
                               (0.15, 0.85, 1.0, 0.35), yaw=yaw_gate, ns='live_gate_threshold'))

        # 4. Tiga Lampu Indikator LED pada Robot di RViz (Merah, Hijau, Biru)
        if self.robot_pose is not None:
            rx, ry, ryaw = self.robot_pose
            led_blue_on = (self.nav_state == 'OBJ_11_AT')
            led_green_on = (self.nav_state == 'OBJ_12_AT')
            led_red_on = (self.nav_state == 'DONE')

            led_configs = [
                # (mid, ns, ox, oy, is_on, col_on, col_off)
                (9001, 'led_red', 0.050, -0.035, led_red_on, (1.0, 0.05, 0.05, 1.0), (0.28, 0.02, 0.02, 0.4)),
                (9002, 'led_green', 0.050, 0.000, led_green_on, (0.05, 1.0, 0.15, 1.0), (0.02, 0.28, 0.02, 0.4)),
                (9003, 'led_blue', 0.050, 0.035, led_blue_on, (0.08, 0.65, 1.0, 1.0), (0.02, 0.05, 0.28, 0.4)),
            ]

            cos_y = math.cos(ryaw)
            sin_y = math.sin(ryaw)

            for mid, ns_name, ox, oy, is_on, col_on, col_off in led_configs:
                lx = rx + ox * cos_y - oy * sin_y
                ly = ry + ox * sin_y + oy * cos_y
                lz = 0.135

                col = col_on if is_on else col_off
                sz = 0.026 if is_on else 0.014
                out.append(self.mk(mid, Marker.SPHERE, lx, ly, lz, sz, sz, sz, col, ns=ns_name))
                if is_on:
                    halo_col = (col[0], col[1], col[2], 0.35)
                    out.append(self.mk(mid + 10, Marker.SPHERE, lx, ly, lz, 0.055, 0.055, 0.055, halo_col, ns=ns_name + '_halo'))

        return out

    def publish(self) -> None:
        arr = MarkerArray()
        arr.markers = list(self.static) + self.dynamic()
        self.pub.publish(arr)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CourseMarkers()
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
