#!/usr/bin/env python3
"""Mission manager: position-log 7 tahap + SOG/COG, mengikuti tampilan monitoring.

Tahap (sesuai "Position-log"):
  1 Preparation   2 Start   3 Floating ball set 1-10   4 Mission Surface Imaging
  5 Mission Underwater      6 Docking                  7 Finish

Input : pose_topic (PoseStamped, map), /mission/event (String JSON dari image_capture),
        /navigator/state (String)
Output: /mission/status (String JSON, 2 Hz), /mission/log (String, tiap perubahan tahap),
        /mission/sog (Float32, m/s), /mission/cog (Float32, derajat dari utara searah jarum jam)
        /mission/command (String) - dipublish ulang jika perlu start/stop manual
"""

import json
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Float32, String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from course_lib import Course, seg_intersect, yaw_from_quat  # noqa: E402

STAGES = ['Preparation', 'Start', 'Floating ball set 1-10',
          'Mission Surface Imaging', 'Mission Underwater', 'Docking', 'Finish']


class MissionManager(Node):
    def __init__(self) -> None:
        super().__init__('mission_manager')
        self.declare_parameter('course_file', '')
        self.declare_parameter('pose_topic', '/robot/pose_aruco')
        self.declare_parameter('sog_window_s', 1.0)
        course_file = str(self.get_parameter('course_file').value) or None
        self.course = Course(course_file)
        self.sog_window = float(self.get_parameter('sog_window_s').value)

        self.pose = None
        self.prev_xy = None
        self.history = []           # (t, x, y)
        self.sog = 0.0
        self.cog = 0.0
        self.gates_passed = {}      # index -> waktu
        self.flags = {name: False for name in STAGES}
        self.flags_time = {}
        self.t_start = None
        self.nav_state = 'IDLE'
        self.left_start = False
        self.finish_obj = None
        self.events = []

        self.status_pub = self.create_publisher(String, '/mission/status', 10)
        self.log_pub = self.create_publisher(String, '/mission/log', 10)
        self.sog_pub = self.create_publisher(Float32, '/mission/sog', 10)
        self.cog_pub = self.create_publisher(Float32, '/mission/cog', 10)
        self.create_subscription(PoseStamped, str(self.get_parameter('pose_topic').value), self.on_pose, 20)
        self.create_subscription(String, '/mission/event', self.on_event, 10)
        self.create_subscription(String, '/navigator/state', self.on_nav_state, 10)
        self.create_subscription(PoseStamped, '/objects/finish', self.on_finish_obj, 10)
        self.create_timer(0.5, self.publish_status)
        self.get_logger().info('Mission manager siap.')

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def mark(self, stage: str, detail: str = '') -> None:
        if self.flags[stage]:
            return
        self.flags[stage] = True
        t = self.now()
        self.flags_time[stage] = t
        elapsed = 0.0 if self.t_start is None else t - self.t_start
        text = f'[{elapsed:6.1f}s] {stage}' + (f' - {detail}' if detail else '')
        self.get_logger().info(text)
        self.log_pub.publish(String(data=text))

    def on_finish_obj(self, msg: PoseStamped) -> None:
        self.finish_obj = (msg.pose.position.x, msg.pose.position.y)

    def on_nav_state(self, msg: String) -> None:
        prev = self.nav_state
        self.nav_state = msg.data
        if prev == 'IDLE' and msg.data == 'GATES' and self.t_start is None:
            self.t_start = self.now()
        if msg.data == 'DONE':
            self.mark('Finish')

    def on_event(self, msg: String) -> None:
        try:
            ev = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self.events.append(ev)
        mission = ev.get('mission')
        if mission == 'surface_imaging':
            self.mark('Mission Surface Imaging', os.path.basename(ev.get('file', '')))
        elif mission == 'underwater_imaging':
            self.mark('Mission Underwater', os.path.basename(ev.get('file', '')))

    def on_pose(self, msg: PoseStamped) -> None:
        c = self.course
        t = self.now()
        x, y = msg.pose.position.x, msg.pose.position.y
        q = msg.pose.orientation
        self.pose = (x, y, yaw_from_quat(q.x, q.y, q.z, q.w))
        self.mark('Preparation', 'pose robot valid')

        # SOG / COG
        self.history.append((t, x, y))
        while self.history and t - self.history[0][0] > self.sog_window:
            self.history.pop(0)
        if len(self.history) >= 2:
            t0, x0, y0 = self.history[0]
            dt = t - t0
            if dt > 1e-3:
                dx, dy = x - x0, y - y0
                self.sog = math.hypot(dx, dy) / dt
                if math.hypot(dx, dy) > 0.01:
                    self.cog = (math.degrees(math.atan2(dx, dy)) + 360.0) % 360.0

        # Start: robot meninggalkan posisi start (sisi kanan objek no.13)
        sx, sy = c.start_pose[0], c.start_pose[1]
        if self.nav_state not in (None, 'IDLE', 'DONE') and math.hypot(x - sx, y - sy) > 0.5:
            self.left_start = True
            self.mark('Start', 'meninggalkan posisi start')

        # gerbang: segmen langkah robot memotong segmen merah-hijau, arah benar
        if self.prev_xy is not None:
            for g in c.gates:
                idx = g['index']
                if idx in self.gates_passed:
                    continue
                if seg_intersect(self.prev_xy, (x, y), g['red'], g['green']):
                    step = np.array([x - self.prev_xy[0], y - self.prev_xy[1]])
                    if float(np.dot(step, g['normal'])) > 0.0:
                        self.gates_passed[idx] = t
                        self.get_logger().info(f'Gerbang {idx}/10 dilewati')
                        self.log_pub.publish(String(data=f'Floating ball set {idx} passed'))
                        if len(self.gates_passed) == len(c.gates):
                            self.mark('Floating ball set 1-10', 'semua 10 gerbang')
        self.prev_xy = (x, y)

        # Docking: robot sedang menuju/berada di depan objek biru bulat (no.13)
        fx, fy = self.finish_obj if self.finish_obj else (c.finish_center[0], c.finish_center[1])
        if (self.left_start and self.nav_state in ('FINISH', 'DONE')
                and math.hypot(x - fx, y - fy) < c.finish_standoff + 0.25):
            self.mark('Docking', 'di depan objek no.13')

    def publish_status(self) -> None:
        elapsed = 0.0 if self.t_start is None else self.now() - self.t_start
        if self.flags['Finish'] and 'Finish' in self.flags_time and self.t_start is not None:
            elapsed = self.flags_time['Finish'] - self.t_start
        stage_idx = 0
        for i, name in enumerate(STAGES, start=1):
            if self.flags[name]:
                stage_idx = i
        completed = sum(1 for v in self.flags.values() if v)
        payload = {
            'stage_index': stage_idx,
            'stage_name': STAGES[stage_idx - 1] if stage_idx else 'Waiting',
            'checklist': {name: self.flags[name] for name in STAGES},
            'gates_passed': len(self.gates_passed),
            'gates_total': len(self.course.gates),
            'navigator': self.nav_state,
            'elapsed_s': round(elapsed, 1),
            'sog_mps': round(self.sog, 3),
            'cog_deg': round(self.cog, 1),
            'pose': None if self.pose is None else {
                'x': round(self.pose[0], 3), 'y': round(self.pose[1], 3),
                'yaw_deg': round(math.degrees(self.pose[2]), 1)},
            'completed_items': completed,
            'captures': [e.get('file') for e in self.events],
        }
        self.status_pub.publish(String(data=json.dumps(payload)))
        self.sog_pub.publish(Float32(data=float(self.sog)))
        self.cog_pub.publish(Float32(data=float(self.cog)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionManager()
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
