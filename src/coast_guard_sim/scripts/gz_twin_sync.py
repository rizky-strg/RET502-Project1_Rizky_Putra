#!/usr/bin/env python3
"""Sinkronisasi posisi objek nyata (gerbang, kotak 11/12, finish 13) & pose awal robot
ke model Gazebo Harmonic pada mode Digital Twin.

Jika bola gerbang atau kotak diambil dari arena fisik, model pasangannya di Gazebo
otomatis disembunyikan ke bawah lantai (z = -0.50 m) agar isi Gazebo selalu sama
dengan arena nyata.
"""

import json
import math
import os
import shutil
import subprocess
import sys
import time
from typing import Dict, Optional, Set, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from course_lib import Course, wrap, yaw_from_quat  # noqa: E402


class GzTwinSync(Node):
    def __init__(self) -> None:
        super().__init__('gz_twin_sync')
        self.declare_parameter('course_file', '')
        self.declare_parameter('world_name', 'coast_guard_world')
        self.declare_parameter('pose_topic', '/robot/pose_aruco')
        self.declare_parameter('sync_robot_initial_pose', True)
        self.declare_parameter('continuous_robot_sync', False)
        self.declare_parameter('sync_rate_hz', 3.0)
        self.declare_parameter('move_threshold_m', 0.04)
        self.declare_parameter('yaw_threshold_deg', 5.0)
        self.declare_parameter('object_hide_timeout_s', 0.9)

        course_file = str(self.get_parameter('course_file').value) or None
        self.c = Course(course_file)
        self.world = str(self.get_parameter('world_name').value)
        self.sync_robot_init = bool(self.get_parameter('sync_robot_initial_pose').value)
        self.continuous_robot = bool(self.get_parameter('continuous_robot_sync').value)
        self.move_thr = float(self.get_parameter('move_threshold_m').value)
        self.yaw_thr = math.radians(float(self.get_parameter('yaw_threshold_deg').value))
        self.hide_timeout = float(self.get_parameter('object_hide_timeout_s').value)
        self.gz_ok = shutil.which('gz') is not None

        self.robot_pose: Optional[Tuple[float, float, float]] = None
        self.robot_initialized = False
        self.obj_poses: Dict[str, Tuple[float, float, float]] = {}
        self.obj_last_seen: Dict[str, float] = {}
        self.present_set: Set[str] = set()
        self.present_msgs = 0
        self.gates: Dict[int, dict] = {}
        self.gates_received = False
        self.last_sent: Dict[str, Tuple[float, float, float, float]] = {}

        self.create_subscription(PoseStamped, str(self.get_parameter('pose_topic').value), self.on_robot_pose, 10)
        for name in ('blue', 'green', 'finish'):
            self.create_subscription(
                PoseStamped, f'/objects/{name}', lambda m, n=name: self.on_obj(n, m), 10)
        self.create_subscription(String, '/objects/gates', self.on_gates, 10)
        self.create_subscription(String, '/objects/present', self.on_present, 10)

        period = 1.0 / max(0.5, float(self.get_parameter('sync_rate_hz').value))
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(period, self.sync, clock=self.wall_clock)

        if self.gz_ok:
            self.get_logger().info(f'Gazebo Twin Sync aktif (world={self.world}, auto-hide aktif)')
        else:
            self.get_logger().warn('Command `gz` tidak ditemukan; Gazebo object sync nonaktif')

    def on_robot_pose(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        self.robot_pose = (msg.pose.position.x, msg.pose.position.y, yaw_from_quat(q.x, q.y, q.z, q.w))

    def on_obj(self, name: str, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        self.obj_poses[name] = (msg.pose.position.x, msg.pose.position.y, yaw_from_quat(q.x, q.y, q.z, q.w))
        self.obj_last_seen[name] = time.monotonic()

    def on_present(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            self.present_set = set(d.get('present', []))
            now = time.monotonic()
            for name in self.present_set:
                self.obj_last_seen[name] = now
            self.present_msgs += 1
        except Exception:
            pass

    def on_gates(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self.gates = {int(g['id']): g for g in data}
            self.gates_received = True
        except Exception:
            pass

    def set_pose(self, entity: str, mx: float, my: float, z: float, yaw: float = 0.0) -> bool:
        wx, wy = self.c.map_to_world(mx, my)
        qz = math.sin(yaw * 0.5)
        qw = math.cos(yaw * 0.5)
        req = (f'name: "{entity}" '
               f'position: {{x: {wx:.4f}, y: {wy:.4f}, z: {z:.4f}}} '
               f'orientation: {{x: 0.0, y: 0.0, z: {qz:.6f}, w: {qw:.6f}}}')
        cmd = ['gz', 'service', '-s', f'/world/{self.world}/set_pose',
               '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
               '--timeout', '600', '--req', req]
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=1.0, check=False)
            return res.returncode == 0
        except Exception:
            return False

    def _sync_if_moved(self, key: str, entity: str, mx: float, my: float, z: float, yaw: float,
                       sym_180: bool = False) -> None:
        prev = self.last_sent.get(key)
        if prev is not None:
            dist = math.hypot(mx - prev[0], my - prev[1])
            dz = abs(z - prev[2])
            dyaw = abs(wrap(yaw - prev[3]))
            if sym_180:
                dyaw = min(dyaw, abs(math.pi - dyaw))
            if dist < self.move_thr and dz < 0.05 and dyaw < self.yaw_thr:
                return
        if self.set_pose(entity, mx, my, z, yaw):
            self.last_sent[key] = (mx, my, z, yaw)

    def sync(self) -> None:
        if not self.gz_ok:
            return
        now = time.monotonic()

        # 1. Pose awal robot Gazebo disamakan dengan robot nyata saat pertama kali terdeteksi
        if self.robot_pose is not None and (self.continuous_robot or (self.sync_robot_init and not self.robot_initialized)):
            rx, ry, ryaw = self.robot_pose
            if self.set_pose('robot', rx, ry, 0.045, ryaw):
                self.robot_initialized = True
                if not self.continuous_robot:
                    self.get_logger().info(f'Pose awal robot Gazebo disamakan ke ({rx:.2f}, {ry:.2f}, {math.degrees(ryaw):.1f} deg)')

        # 2. Objek 11 & 12 (tampilkan bila ada, sembunyikan di z=-0.50 bila diambil)
        for color in ('blue', 'green'):
            b = self.c.box_by_color[color]
            ent = f'objek{b["number"]}_{color}'
            visible = color in self.present_set or (now - self.obj_last_seen.get(color, -1e9)) <= self.hide_timeout
            if visible and color in self.obj_poses:
                x, y, yaw = self.obj_poses[color]
                self._sync_if_moved(color, ent, x, y, b['height'] / 2.0, yaw, sym_180=True)
            elif self.present_msgs >= 5:
                self._sync_if_moved(color, ent, -1.0, -1.0, -0.50, 0.0)

        # 3. Finish 13
        ent_fin = f'objek{self.c.finish_number}_finish_3_bola_biru'
        fin_vis = 'finish' in self.present_set or (now - self.obj_last_seen.get('finish', -1e9)) <= self.hide_timeout
        if fin_vis and 'finish' in self.obj_poses:
            x, y, fyaw = self.obj_poses['finish']
            self._sync_if_moved('finish', ent_fin, x, y, self.c.finish_height / 2.0, fyaw - math.pi / 2.0, sym_180=True)
        elif self.present_msgs >= 5:
            self._sync_if_moved('finish', ent_fin, -1.0, -1.0, -0.50, 0.0)

        # 4. Gerbang Dinamis (gerbang yang diambil dari lantai ikut disembunyikan di Gazebo)
        if not self.gates_received:
            return
        r = self.c.ball_radius
        max_gid = len(self.c.gates)
        for gid in range(1, max_gid + 1):
            g = self.gates.get(gid)
            for col in ('red', 'green'):
                ent = f'gate{gid:02d}_{col}'
                if g is not None:
                    bx, by = float(g[col][0]), float(g[col][1])
                    self._sync_if_moved(ent, ent, bx, by, r, 0.0)
                else:
                    self._sync_if_moved(ent, ent, -1.0, -1.0, -0.50, 0.0)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GzTwinSync()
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
