#!/usr/bin/env python3
"""Navigator otonom cerdas dengan Dynamic Nearest Gate + Replanning A*.

  Tahap 1  GATES   : Navigasi bebas memilih gerbang terdekat berikutnya (Greedy Nearest Gate).
                     Mampu mendeteksi pergeseran bola/gerbang secara live dan merencanakan ulang (A*).
                     Melewati tepat di tengah bola merah & hijau tanpa bertabrakan.
  Tahap 2  OBJ_11  : objek BIRU (no.11): robot lewat di sisi LUAR loop dan berhenti berdampingan.
  Tahap 3  OBJ_12  : objek HIJAU (no.12): robot lewat di sisi DALAM loop dan berhenti berdampingan.
  Tahap 4  FINISH  : berhenti TEPAT DI DEPAN 3 bola biru (no.13), menghadap bola tengah.

Menampilkan visual jalur rencana ke /navigator/planned_path (nav_msgs/Path) agar terlihat di RViz.
"""

import json
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from course_lib import (Course, GridPlanner, PathFollower, chaikin, clamp, compute_gate_geometry,  # noqa: E402
                        resample, seg_intersect, wrap, yaw_from_quat)

CODES = {'blue': 'OBJ_11', 'green': 'OBJ_12', 'finish': 'FINISH'}
ORDER = ['blue', 'green', 'finish']
EVENT_TARGET = {'underwater_imaging': 'blue', 'surface_imaging': 'green'}


class GateNavigator(Node):
    def __init__(self) -> None:
        super().__init__('gate_navigator')
        self.declare_parameter('course_file', '')
        self.declare_parameter('pose_topic', '/robot/pose_aruco')
        self.declare_parameter('auto_start', True)
        self.declare_parameter('start_delay_s', 4.0)
        self.declare_parameter('v_max', 0.30)
        self.declare_parameter('v_leg', 0.25)
        self.declare_parameter('w_max', 1.8)
        self.declare_parameter('lookahead_m', 0.35)
        self.declare_parameter('pose_timeout_s', 0.6)
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('dwell_timeout_s', 5.0)
        self.declare_parameter('replan_move_m', 0.05)
        self.declare_parameter('use_gt_fallback', True)
        self.declare_parameter('allow_blind_start_pose', True)
        # Parameter PID Navigasi (Heading + Cross-Track Error + Align)
        self.declare_parameter('pid_kp', 2.2)
        self.declare_parameter('pid_ki', 0.25)
        self.declare_parameter('pid_kd', 0.20)
        self.declare_parameter('cte_kp', 1.4)
        self.declare_parameter('cte_ki', 0.20)
        self.declare_parameter('align_kp', 2.2)
        self.declare_parameter('align_ki', 0.35)
        self.declare_parameter('align_kd', 0.18)
        self.declare_parameter('only_detected_gates', False)
        self.declare_parameter('sequential_gates', False)
        self.declare_parameter('lock_gates_on_start', False)
        self.declare_parameter('stop_at_gate_center', False)
        self.declare_parameter('gate_center_tol_m', 0.055)
        self.declare_parameter('gate_dwell_s', 0.8)
        self.declare_parameter('stop_after_gates', False)
        self.declare_parameter('curved_gate_paths', False)
        self.declare_parameter('curve_arc_m', 0.15)
        self.declare_parameter('l_shape_gate_paths', False)
        self.declare_parameter('l_path_min_dist_m', 0.28)
        self.declare_parameter('min_gate_gap_m', 0.24)
        self.declare_parameter('stop_go_turns', False)
        self.declare_parameter('turn_enter_deg', 28.0)
        self.declare_parameter('turn_exit_deg', 12.0)
        self.declare_parameter('turn_pause_s', 0.35)
        self.declare_parameter('turn_step_s', 0.22)
        self.declare_parameter('turn_step_pause_s', 0.18)
        self.declare_parameter('min_turn_w', 1.25)
        self.declare_parameter('drive_step_s', 0.0)
        self.declare_parameter('drive_pause_s', 0.0)
        self.declare_parameter('obstacle_clearance_m', 0.0)
        self.declare_parameter('target_ball_clearance_m', 0.0)
        self.declare_parameter('safety_stop_dist_m', 0.0)
        self.declare_parameter('safety_steer_gain', 1.8)
        self.declare_parameter('arena_bounds_m', [0.0])

        course_file = str(self.get_parameter('course_file').value) or None
        self.c = Course(course_file)
        # Grid planner tanpa membakar gerbang statis (agar celah gerbang dinamis bisa dilewati)
        self.planner = GridPlanner(self.c, include_static_gates=False)

        def g(name):
            return self.get_parameter(name).value

        self.auto_start = bool(g('auto_start'))
        self.start_delay = float(g('start_delay_s'))
        self.v_max, self.v_leg = float(g('v_max')), float(g('v_leg'))
        self.w_max = float(g('w_max'))
        self.lookahead = float(g('lookahead_m'))
        self.pose_timeout = float(g('pose_timeout_s'))
        self.dwell_timeout = float(g('dwell_timeout_s'))
        self.replan_move = float(g('replan_move_m'))
        self.use_gt_fallback = bool(g('use_gt_fallback'))
        self.allow_blind_start = bool(g('allow_blind_start_pose'))
        self.pid_kp = float(g('pid_kp'))
        self.pid_ki = float(g('pid_ki'))
        self.pid_kd = float(g('pid_kd'))
        self.cte_kp = float(g('cte_kp'))
        self.cte_ki = float(g('cte_ki'))
        self.align_kp = float(g('align_kp'))
        self.align_ki = float(g('align_ki'))
        self.align_kd = float(g('align_kd'))
        self.only_detected_gates = bool(g('only_detected_gates'))
        self.sequential_gates = bool(g('sequential_gates'))
        self.lock_gates_on_start = bool(g('lock_gates_on_start'))
        self.stop_at_gate_center = bool(g('stop_at_gate_center'))
        self.gate_center_tol = float(g('gate_center_tol_m'))
        self.gate_dwell_s = float(g('gate_dwell_s'))
        self.stop_after_gates = bool(g('stop_after_gates'))
        self.curved_gate_paths = bool(g('curved_gate_paths'))
        self.curve_arc_m = float(g('curve_arc_m'))
        self.l_shape_gate_paths = bool(g('l_shape_gate_paths'))
        self.l_path_min_dist = float(g('l_path_min_dist_m'))
        self.gates_locked = False
        self.min_gate_gap = float(g('min_gate_gap_m'))
        self.stop_go_turns = bool(g('stop_go_turns'))
        self.turn_enter_deg = float(g('turn_enter_deg'))
        self.turn_exit_deg = float(g('turn_exit_deg'))
        self.turn_pause_s = float(g('turn_pause_s'))
        self.turn_step_s = float(g('turn_step_s'))
        self.turn_step_pause_s = float(g('turn_step_pause_s'))
        self.min_turn_w = float(g('min_turn_w'))
        self.drive_step_s = float(g('drive_step_s'))
        self.drive_pause_s = float(g('drive_pause_s'))
        self.obstacle_clearance = float(g('obstacle_clearance_m'))
        self.target_ball_clearance = float(g('target_ball_clearance_m'))
        self.safety_stop_dist = float(g('safety_stop_dist_m'))
        self.safety_steer_gain = float(g('safety_steer_gain'))
        ab = [float(x) for x in g('arena_bounds_m')]
        self.arena_bounds = ab if len(ab) == 4 else []
        if self.arena_bounds:
            wm = 0.085
            self.planner.set_arena_bounds([
                self.arena_bounds[0] + wm, self.arena_bounds[1] - wm,
                self.arena_bounds[2] + wm, self.arena_bounds[3] - wm,
            ])
        self.last_safety_warn = 0.0
        self.avoid_until = 0.0
        self.avoid_cmd = (0.0, 0.0)
        self.avoid_step = 0
        self.avoid_replan_needed = False
        self.last_nav_pose = None
        self.gate_entry_crossed = False
        self.gate_plan_time = 0.0
        self.gate_dwell_until = 0.0

        self.align_int = 0.0
        self.align_prev_err = None
        self.last_loop_time = None

        self.pose = None
        self.prev_pose = None
        self.pose_time = None
        self.first_pose_time = None
        self.run_start_xy = None
        self.lost_pose_start = None
        self.lost_pose_xy = None
        self.obj = {}                 # nama -> (x, y, yaw, waktu)
        self.captured = set()
        self.phase = 'IDLE'           # IDLE | GATES | TRAVEL | ALIGN | DWELL | DONE | LOST_POSE
        self.target = None
        self.follower = None
        self.final_yaw = 0.0
        self.plan_objs = {}
        self.last_plan = -1e9
        self.dwell_start = 0.0
        self.prev_phase = 'IDLE'

        # Gerbang Dinamis (Diinisialisasi dari course.yaml kecuali mode only_detected_gates)
        self.active_gates = {}
        if not self.only_detected_gates:
            for gate_item in self.c.gates:
                idx = int(gate_item['index'])
                geom = compute_gate_geometry(gate_item['red'], gate_item['green'], approach_dist=self.c.gate_approach)
                self.active_gates[idx] = {
                    'id': idx,
                    'red': [float(gate_item['red'][0]), float(gate_item['red'][1])],
                    'green': [float(gate_item['green'][0]), float(gate_item['green'][1])],
                    'center': [float(geom['center'][0]), float(geom['center'][1])],
                    'normal': [float(geom['normal'][0]), float(geom['normal'][1])],
                    'heading': float(geom['heading']),
                    'gap': float(geom['gap']),
                    'approach': [float(geom['approach'][0]), float(geom['approach'][1])],
                    'exit': [float(geom['exit'][0]), float(geom['exit'][1])]
                }
        self.visited_gates = set()    # himpunan ID gerbang yang sudah dilewati
        self.current_gate_id = None
        self.planned_gate_center = None
        self.planned_gate_heading = None

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/navigator/state', 10)
        self.path_pub = self.create_publisher(Path, '/navigator/planned_path', 10)
        self.led_pub = self.create_publisher(String, '/robot/led_status', 10)
        self.last_led_state = None

        # Subscribers
        self.create_subscription(PoseStamped, str(g('pose_topic')), self.on_pose, 10)
        # Fallback subscription ke ground-truth pose agar simulasi tidak pernah macet
        if self.use_gt_fallback:
            self.create_subscription(PoseStamped, '/robot/pose_gt', self.on_gt_pose, 10)
        for name in ORDER:
            self.create_subscription(PoseStamped, f'/objects/{name}',
                                     lambda m, n=name: self.on_object(n, m), 10)
        self.create_subscription(String, '/objects/gates', self.on_dynamic_gates, 10)
        self.create_subscription(String, '/mission/command', self.on_command, 10)
        self.create_subscription(String, '/mission/event', self.on_event, 10)

        self.create_timer(1.0 / float(g('control_rate_hz')), self.loop)
        self.create_timer(0.5, self.publish_state)
        self.get_logger().info(f'Navigator siap | pose={g("pose_topic")} | auto_start={self.auto_start} | Dynamic Gates Aktif')

        # Listener keyboard background jika auto_start=False
        if not self.auto_start:
            import threading
            t = threading.Thread(target=self._wait_for_enter, daemon=True)
            t.start()

    def _wait_for_enter(self) -> None:
        import time
        time.sleep(2.5)
        print("\n" + "=" * 75, flush=True)
        print("[gate_navigator] SIMULASI & VISION SIAP! (Status: MENUNGGU START)", flush=True)
        print("[gate_navigator] Seluruh tampilan (Gazebo, RViz, Kamera) sudah muncul di layar.", flush=True)
        print("[gate_navigator] Silakan atur posisi bola jika ingin memindahkannya.", flush=True)
        print("[gate_navigator]", flush=True)
        print("[gate_navigator] >>> TEKAN [ENTER] DI TERMINAL INI UNTUK MENJALANKAN ROBOT <<<", flush=True)
        print("[gate_navigator]     (tekan [ENTER] lagi saat jalan untuk RESET ulang dari Gate 1,", flush=True)
        print("[gate_navigator]      atau ketik 'r' + [ENTER] untuk langsung RESTART dari Gate 1)", flush=True)
        print("=" * 75 + "\n", flush=True)
        try:
            for source in ('/dev/tty', None):
                try:
                    f = open(source, 'r') if source else sys.stdin
                    while rclpy.ok():
                        line = f.readline()
                        if not line:
                            break
                        txt = line.strip().lower()
                        if txt == 'r':
                            self.get_logger().info('Ketik "r" -> RESET & MULAI ULANG DARI GATE 1!')
                            self.reset_mission()
                            self.start_run()
                        elif self.phase in ('IDLE', 'DONE'):
                            self.get_logger().info('Tombol ENTER ditekan -> MEMULAI MISI DARI GATE 1!')
                            self.start_run()
                        else:
                            self.get_logger().info('Tombol ENTER ditekan -> RESET ke IDLE (taruh robot di awal lalu tekan [ENTER] untuk mulai dari Gate 1).')
                            self.reset_mission()
                except Exception:
                    continue
        except Exception:
            pass

    # ---------------- util ----------------
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        if self.pose is not None:
            self.prev_pose = self.pose
        self.pose = (msg.pose.position.x, msg.pose.position.y, yaw_from_quat(q.x, q.y, q.z, q.w))
        if self.prev_pose is None:
            self.prev_pose = self.pose
        self.pose_time = self.now()
        if self.first_pose_time is None:
            self.first_pose_time = self.pose_time
            self.get_logger().info('Pose robot pertama diterima.')

    def on_gt_pose(self, msg: PoseStamped) -> None:
        now = self.now()
        # Fallback aktif jika pose utama belum ada atau sudah basi (>0.4s)
        if self.pose is None or (self.pose_time is not None and (now - self.pose_time) > 0.4):
            q = msg.pose.orientation
            if self.pose is not None:
                self.prev_pose = self.pose
            self.pose = (msg.pose.position.x, msg.pose.position.y, yaw_from_quat(q.x, q.y, q.z, q.w))
            if self.prev_pose is None:
                self.prev_pose = self.pose
            self.pose_time = now
            if self.first_pose_time is None:
                self.first_pose_time = now
                self.get_logger().info('Pose robot pertama diterima (Ground-Truth fallback).')

    def on_object(self, name, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        self.obj[name] = (msg.pose.position.x, msg.pose.position.y,
                          yaw_from_quat(q.x, q.y, q.z, q.w), self.now())

    def on_dynamic_gates(self, msg: String) -> None:
        try:
            if self.lock_gates_on_start and self.gates_locked:
                return
            data = json.loads(msg.data)
            if self.only_detected_gates:
                self.active_gates = {int(g['id']): g for g in data}
            else:
                for g in data:
                    self.active_gates[int(g['id'])] = g
        except Exception:
            pass

    def on_event(self, msg: String) -> None:
        try:
            ev = json.loads(msg.data)
        except ValueError:
            return
        tgt = EVENT_TARGET.get(ev.get('mission'))
        if tgt:
            self.captured.add(tgt)

    def reset_mission(self) -> None:
        self.phase = 'IDLE'
        self.gates_locked = False
        self.follower = None
        self.avoid_until = 0.0
        self.avoid_step = 0
        self.avoid_replan_needed = False
        self.gate_entry_crossed = False
        self.gate_dwell_until = 0.0
        self.last_nav_pose = None
        self.captured.clear()
        self.visited_gates.clear()
        self.current_gate_id = None
        self.planned_gate_center = None
        self.planned_gate_heading = None
        self.first_pose_time = self.now() if self.pose is not None else None
        self.publish_state()
        self.send_stop()

    def on_command(self, msg: String) -> None:
        cmd = msg.data.strip().lower()
        if cmd == 'start' and self.phase in ('IDLE', 'DONE'):
            self.start_run()
        elif cmd == 'restart':
            self.reset_mission()
            self.start_run()
        elif cmd == 'stop':
            self.reset_mission()
        elif cmd == 'reset':
            self.reset_mission()

    def get_obj(self, name):
        """(x, y, yaw, terdeteksi). Pakai deteksi kamera bila segar, kalau tidak nilai awal course.yaml."""
        o = self.obj.get(name)
        if o is not None and self.now() - o[3] < 3.0:
            return o[0], o[1], o[2], True
        if name == 'finish':
            return float(self.c.finish_center[0]), float(self.c.finish_center[1]), self.c.finish_yaw, False
        b = self.c.box_by_color[name]
        return float(b['center'][0]), float(b['center'][1]), b['yaw'], False

    def state_text(self) -> str:
        if self.phase in ('IDLE', 'DONE', 'GATES'):
            return self.phase
        if self.phase == 'LOST_POSE':
            return 'LOST_POSE'
        code = CODES.get(self.target, 'MISSION')
        return code + '_AT' if self.phase == 'DWELL' else code

    def publish_state(self) -> None:
        st = self.state_text()
        self.state_pub.publish(String(data=st))

        # Kontrol 3 Lampu LED:
        # - Biru  : Hidup saat ambil foto balok biru (OBJ_11_AT), mati saat selesai
        # - Hijau : Hidup saat ambil foto balok hijau (OBJ_12_AT), mati saat selesai
        # - Merah : Hidup terus saat robot telah SELESAI seluruh misi (DONE)
        led_blue = (st == 'OBJ_11_AT')
        led_green = (st == 'OBJ_12_AT')
        led_red = (st == 'DONE')

        cur_led = (led_red, led_green, led_blue)
        if cur_led != self.last_led_state:
            prev = self.last_led_state
            self.last_led_state = cur_led

            # Notifikasi log saat status lampu berubah
            if led_blue:
                self.get_logger().info('💡 [LED BIRU HIDUP] >>> Robot sedang MENGAMBIL FOTO Balok Biru (Objek 11)...')
            elif prev and prev[2] and not led_blue:
                self.get_logger().info('💡 [LED BIRU MATI] >>> Pengambilan foto Balok Biru SELESAI.')

            if led_green:
                self.get_logger().info('💡 [LED HIJAU HIDUP] >>> Robot sedang MENGAMBIL FOTO Balok Hijau (Objek 12)...')
            elif prev and prev[1] and not led_green:
                self.get_logger().info('💡 [LED HIJAU MATI] >>> Pengambilan foto Balok Hijau SELESAI.')

            if led_red:
                self.get_logger().info('💡 [LED MERAH HIDUP TERUS] >>> Robot telah SELESAI menjalankan misi (FINISH)!')

        led_info = {
            'red': led_red,
            'green': led_green,
            'blue': led_blue,
            'state': st
        }
        self.led_pub.publish(String(data=json.dumps(led_info)))

    def send_stop(self) -> None:
        self.cmd_pub.publish(Twist())

    def publish_path(self, path_points) -> None:
        """Publish visual garis lintasan ke RViz."""
        if path_points is None or len(path_points) == 0:
            return
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for pt in path_points:
            p = PoseStamped()
            p.header = msg.header
            p.pose.position.x = float(pt[0])
            p.pose.position.y = float(pt[1])
            p.pose.position.z = 0.04
            p.pose.orientation.w = 1.0
            msg.poses.append(p)
        self.path_pub.publish(msg)

    # ---------------- obstacles untuk A* ----------------
    def obstacles(self, exclude_gate_id=None, tight: bool = False):
        """Dapatkan rintangan lingkaran (bola-bola) dan persegi (kotak 11 & 12)."""
        c = self.c
        if self.obstacle_clearance > 0.0:
            ball_clear = self.obstacle_clearance * (0.85 if tight else 1.0)
            infl_robot = max(0.05, ball_clear - c.ball_radius)
        else:
            infl_robot = (0.075 if tight else 0.095) if c.size <= 2.5 else (c.robot_half_width + 0.08)
            ball_clear = c.ball_radius + infl_robot
        circles, rects = [], []

        # 1. Kotak Biru & Hijau
        for name in ('blue', 'green'):
            x, y, yaw, _ = self.get_obj(name)
            b = c.box_by_color[name]
            rects.append((x, y, yaw, b['size'][0] / 2 + infl_robot, b['size'][1] / 2 + infl_robot))

        # 2. Finish 3 Bola Biru
        fx, fy, fyaw, _ = self.get_obj('finish')
        for p in c.finish_balls(fx, fy, fyaw):
            circles.append((float(p[0]), float(p[1]), c.finish_radius + infl_robot))

        # 3. Bola-bola dari gerbang yang BUKAN gerbang target saat ini
        for gid, g in self.active_gates.items():
            if exclude_gate_id is not None and gid == exclude_gate_id:
                # Untuk gerbang target, tambahkan bola merah & hijau dengan radius aman
                gap_g = float(g.get('gap', 0.60))
                if self.target_ball_clearance > 0.0:
                    scale_c = 0.96 if (tight and self.stop_at_gate_center) else (0.94 if tight else 1.0)
                    cap_c = gap_g * 0.43
                    r_target = min(self.target_ball_clearance * scale_c, cap_c)
                else:
                    scale_t = 0.28 if (tight or c.size <= 2.5) else 0.40
                    base_r = (0.068 if tight else 0.082) if c.size <= 2.5 else (c.robot_half_width + 0.01)
                    r_target = min(c.ball_radius + base_r, gap_g * scale_t)
                circles.append((float(g['red'][0]), float(g['red'][1]), r_target))
                circles.append((float(g['green'][0]), float(g['green'][1]), r_target))
            else:
                # Gerbang lain dianggap rintangan penuh; jaga tepi roda robot 15x15 cm (> 9.3 cm) agar roda tidak nyenggol bola
                gap_g = float(g.get('gap', 0.60))
                if self.obstacle_clearance > 0.0:
                    if gid in self.visited_gates and self.stop_at_gate_center:
                        floor_r = 0.064 if gap_g < 0.20 else 0.094
                        r_other = min(ball_clear, max(floor_r, gap_g * 0.40))
                    elif tight and self.stop_at_gate_center:
                        floor_r = 0.062 if gap_g < 0.20 else 0.102
                        r_other = min(ball_clear, max(floor_r, gap_g * 0.41))
                    else:
                        r_other = ball_clear
                else:
                    other_infl = (0.070 if tight else 0.088) if c.size <= 2.5 else (c.robot_half_width + 0.08)
                    r_other = c.ball_radius + other_infl
                circles.append((float(g['red'][0]), float(g['red'][1]), r_other))
                circles.append((float(g['green'][0]), float(g['green'][1]), r_other))

        # 4. Tutup penuh strip sempit antara bola terluar & dinding arena (sambung antar-bola tepi)
        #    sehingga path betul-betul selalu di dalam lintasan dan tidak pernah memutar lewat sisi luar bola
        if self.stop_at_gate_center and len(self.arena_bounds) == 4 and self.active_gates:
            bx0, bx1, by0, by1 = self.arena_bounds
            rx_p, ry_p = (self.pose[0], self.pose[1]) if self.pose is not None else (-1e9, -1e9)
            wall_cands = []
            left_b, right_b, bot_b, top_b = [], [], [], []
            for g in self.active_gates.values():
                pts_g = ((float(g['red'][0]), float(g['red'][1])),
                         (float(g['green'][0]), float(g['green'][1])))
                lx, ly = min(pts_g, key=lambda p: p[0])
                if 0.0 < (lx - bx0) < 0.28:
                    left_b.append((ly, lx))
                    wall_cands.append((0.5 * (bx0 + lx - 0.025), ly, 0.0, max(0.02, 0.5 * (lx - 0.025 - bx0)), 0.09))
                rx_b, ry_b = max(pts_g, key=lambda p: p[0])
                if 0.0 < (bx1 - rx_b) < 0.28:
                    right_b.append((ry_b, rx_b))
                    wall_cands.append((0.5 * (bx1 + rx_b + 0.025), ry_b, 0.0, max(0.02, 0.5 * (bx1 - rx_b - 0.025)), 0.09))
                bx_b, by_b = min(pts_g, key=lambda p: p[1])
                if 0.0 < (by_b - by0) < 0.26:
                    bot_b.append((bx_b, by_b))
                    wall_cands.append((bx_b, 0.5 * (by0 + by_b - 0.025), 0.0, 0.09, max(0.02, 0.5 * (by_b - 0.025 - by0))))
                tx_b, ty_b = max(pts_g, key=lambda p: p[1])
                if 0.0 < (by1 - ty_b) < 0.26:
                    top_b.append((tx_b, ty_b))
                    wall_cands.append((tx_b, 0.5 * (by1 + ty_b + 0.025), 0.0, 0.09, max(0.02, 0.5 * (by1 - ty_b - 0.025))))

            # Sambungkan strip dinding antar-bola berurutan di tiap sisi agar tidak ada celah lolos ke luar
            left_b.sort()
            for (y1, x1), (y2, x2) in zip(left_b, left_b[1:]):
                if (y2 - y1) < 0.55:
                    xe = min(x1, x2) - 0.022
                    if xe > bx0 + 0.02:
                        wall_cands.append((0.5 * (bx0 + xe), 0.5 * (y1 + y2), 0.0, 0.5 * (xe - bx0), 0.5 * (y2 - y1)))
            right_b.sort()
            for (y1, x1), (y2, x2) in zip(right_b, right_b[1:]):
                if (y2 - y1) < 0.55:
                    xs = max(x1, x2) + 0.022
                    if bx1 - xs > 0.02:
                        wall_cands.append((0.5 * (xs + bx1), 0.5 * (y1 + y2), 0.0, 0.5 * (bx1 - xs), 0.5 * (y2 - y1)))
            bot_b.sort()
            for (x1, y1), (x2, y2) in zip(bot_b, bot_b[1:]):
                if (x2 - x1) < 0.55:
                    ye = min(y1, y2) - 0.022
                    if ye > by0 + 0.02:
                        wall_cands.append((0.5 * (x1 + x2), 0.5 * (by0 + ye), 0.0, 0.5 * (x2 - x1), 0.5 * (ye - by0)))
            top_b.sort()
            for (x1, y1), (x2, y2) in zip(top_b, top_b[1:]):
                if (x2 - x1) < 0.55:
                    ys = max(y1, y2) + 0.022
                    if by1 - ys > 0.02:
                        wall_cands.append((0.5 * (x1 + x2), 0.5 * (ys + by1), 0.0, 0.5 * (x2 - x1), 0.5 * (by1 - ys)))

            for cx_r, cy_r, yaw_r, hx_r, hy_r in wall_cands:
                if abs(rx_p - cx_r) <= hx_r + 0.02 and abs(ry_p - cy_r) <= hy_r + 0.02:
                    continue
                rects.append((cx_r, cy_r, yaw_r, hx_r, hy_r))

        return circles, rects

    # ---------------- Misi Gerbang Dinamis (Greedy Nearest) ----------------
    def start_run(self) -> None:
        if self.pose is None:
            if not self.allow_blind_start:
                self.get_logger().warn(
                    'Pose ArUco robot fisik belum terbaca kamera overhead! Pastikan marker ID 1 terlihat dulu.')
                return
            self.pose = tuple(self.c.start_pose)
            self.prev_pose = self.pose
            self.pose_time = self.now()
            self.first_pose_time = self.pose_time
            self.get_logger().info(f'Pose awal diinisialisasi dari start_pose: {self.pose}')

        if self.only_detected_gates and not self.active_gates:
            self.get_logger().warn(
                'Belum ada gerbang terdeteksi kamera! Pastikan pasangan bola merah-hijau terlihat dulu.')
            return

        self.phase = 'GATES'
        self.target = None
        self.captured.clear()
        self.visited_gates.clear()
        self.current_gate_id = None
        self.avoid_until = 0.0
        self.avoid_step = 0
        self.avoid_replan_needed = False
        self.gate_dwell_until = 0.0
        self.last_nav_pose = self.pose
        self.run_start_xy = (float(self.pose[0]), float(self.pose[1]))
        if self.lock_gates_on_start:
            self.gates_locked = True
            locked_str = ', '.join(f'G{gid:02d}' for gid in sorted(self.active_gates.keys()))
            self.get_logger().info(f'MULAI MISI OTONOM: Urutan gerbang dikunci -> [{locked_str}]')
        else:
            self.get_logger().info('MULAI MISI OTONOM: Menavigasi 10 Gerbang Dinamis (Greedy Nearest)...')
        self.publish_state()
        self.plan_next_gate()

    def plan_next_gate(self) -> bool:
        if self.pose is None:
            return False

        # Cari gerbang yang belum dikunjungi
        unvisited = [g for gid, g in self.active_gates.items() if gid not in self.visited_gates]
        if not unvisited:
            min_gates = 1 if self.only_detected_gates else len(self.c.gates)
            if len(self.active_gates) >= min_gates:
                if self.stop_after_gates:
                    self.phase = 'DONE'
                    self.follower = None
                    self.send_stop()
                    self.publish_state()
                    self.get_logger().info('Seluruh checkpoint gerbang selesai! Robot berhenti di titik tengah checkpoint terakhir.')
                    return True
                self.get_logger().info('Semua gerbang selesai dilewati! Melanjutkan ke Objek 11 (Biru)...')
                self.begin_leg('blue')
                return True
            else:
                return False

        if self.sequential_gates:
            best_gate = min(unvisited, key=lambda item: int(item['id']))
            return self.plan_to_gate(best_gate)

        x, y, yaw = self.pose
        # Pilih gerbang terdekat dari posisi saat ini
        best_gate = None
        best_cost = 1e9

        for g in unvisited:
            tgt_pt = g['center'] if self.stop_at_gate_center else (
                g.get('approach') or [g['center'][0] - g['normal'][0] * 0.25, g['center'][1] - g['normal'][1] * 0.25]
            )
            d = math.hypot(tgt_pt[0] - x, tgt_pt[1] - y)
            ang = math.atan2(tgt_pt[1] - y, tgt_pt[0] - x)
            d_yaw = abs(wrap(ang - yaw))
            # Cost = jarak + bobot orientasi hadap robot
            cost = d + 0.35 * d_yaw
            if cost < best_cost:
                best_cost = cost
                best_gate = g

        if best_gate is None:
            return False

        return self.plan_to_gate(best_gate)

    def _make_follower(self, path, v_max: float, goal_tol: float) -> PathFollower:
        return PathFollower(
            path, [], v_max=v_max, w_max=self.w_max,
            lookahead=self.lookahead, k_w=self.pid_kp, ki_w=self.pid_ki,
            kd_w=self.pid_kd, k_cte=self.cte_kp, ki_cte=self.cte_ki,
            goal_tol=goal_tol,
            stop_go_turns=self.stop_go_turns,
            turn_enter_deg=self.turn_enter_deg,
            turn_exit_deg=self.turn_exit_deg,
            turn_pause_s=self.turn_pause_s,
            turn_step_s=self.turn_step_s,
            turn_step_pause_s=self.turn_step_pause_s,
            min_turn_w=self.min_turn_w,
            drive_step_s=self.drive_step_s,
            drive_pause_s=self.drive_pause_s)

    def _segment_free(self, a: np.ndarray, b: np.ndarray, circles, rects, step: float = 0.025) -> bool:
        """True bila seluruh titik segmen lurus a->b bebas bola & dinding."""
        dist = float(math.hypot(b[0] - a[0], b[1] - a[1]))
        n = max(2, int(math.ceil(dist / step)) + 1)
        for t in np.linspace(0.0, 1.0, n)[1:]:
            pt = (1.0 - t) * a + t * b
            if not self.planner.free(pt, circles, rects):
                return False
        return True

    def _plan_l_shape_gate_path(self, x: float, y: float, yaw: float, gate: dict,
                                circles, rects, replan: bool = False):
        """Hasilkan jalur siku L (patah-patah 2 segmen lurus) untuk jarak jauh agar masuk lurus ke tengah gerbang."""
        if replan:
            return None
        p0 = np.array([x, y], dtype=float)
        p3 = np.array(gate['center'], dtype=float)
        vec = p3 - p0
        dist = float(math.hypot(vec[0], vec[1]))
        if dist < self.l_path_min_dist or not self.planner.free(p3, circles, rects):
            return None

        u_dir = vec / dist
        perp = np.array([-u_dir[1], u_dir[0]], dtype=float)
        nx, ny = float(gate['normal'][0]), float(gate['normal'][1])
        n_norm = math.hypot(nx, ny)
        n_vec = np.array([nx / n_norm, ny / n_norm], dtype=float) if n_norm > 1e-6 else u_dir
        h_vec = np.array([math.cos(yaw), math.sin(yaw)], dtype=float)

        dot_u = float(np.dot(n_vec, u_dir))
        if abs(dot_u) >= 0.20:
            t_in = n_vec if dot_u >= 0.0 else -n_vec
        else:
            t_in = n_vec if float(np.dot(n_vec, h_vec)) >= 0.0 else -n_vec

        # Kalau posisi sudah sejajar persis di lorong tengah gerbang target & searah hadap, biarkan lurus aman
        if abs(float(np.dot(n_vec, u_dir))) >= 0.90 and abs(wrap(math.atan2(vec[1], vec[0]) - yaw)) < math.radians(22.0):
            return None

        if len(self.arena_bounds) == 4:
            acx = 0.5 * (self.arena_bounds[0] + self.arena_bounds[1])
            acy = 0.5 * (self.arena_bounds[2] + self.arena_bounds[3])
        else:
            acx = acy = 0.5 * self.c.size
        mid_xy = 0.5 * (p0 + p3)
        pref_sign = 1.0 if float(np.dot(np.array([acx, acy]) - mid_xy, perp)) >= 0.0 else -1.0

        cands = []
        # 1) Siku L sejajar lorong merah-hijau (belok tegak lurus lalu masuk lurus tepat ke tengah gerbang)
        proj = float(np.dot(vec, t_in))
        if 0.14 <= proj <= dist - 0.10:
            cands.append(p3 - t_in * proj)
        # 2) Titik ancang lurus 20 cm di depan gerbang agar belok dulu lalu masuk lurus
        cands.append(p3 - t_in * 0.20)
        # 3) Siku L horizontal/vertikal (X lalu Y, atau Y lalu X)
        c_xy = np.array([p3[0], p0[1]], dtype=float)
        c_yx = np.array([p0[0], p3[1]], dtype=float)
        if abs(t_in[0]) >= abs(t_in[1]):
            cands.extend([c_yx, c_xy])
        else:
            cands.extend([c_xy, c_yx])
        # 4) Dogleg lembut ke sisi terbuka bila jalur awal satu garis lurus panjang
        if dist >= self.l_path_min_dist + 0.06:
            cands.append(mid_xy + pref_sign * perp * 0.16)
            cands.append(mid_xy - pref_sign * perp * 0.16)

        for elbow in cands:
            d1 = float(math.hypot(elbow[0] - p0[0], elbow[1] - p0[1]))
            d2 = float(math.hypot(p3[0] - elbow[0], p3[1] - elbow[1]))
            if d1 < 0.10 or d2 < 0.12:
                continue
            v1 = (elbow - p0) / d1
            v2 = (p3 - elbow) / d2
            # Pastikan belokan L wajar (tidak berbalik tajam > 115 deg)
            if float(np.dot(v1, v2)) < -0.42:
                continue
            if not self.planner.free(elbow, circles, rects):
                continue
            if self._segment_free(p0, elbow, circles, rects) and self._segment_free(elbow, p3, circles, rects):
                return np.array([p0, elbow, p3], dtype=float)
        return None

    def _smooth_free_path(self, pts: np.ndarray, circles, rects) -> np.ndarray:
        """Haluskan jalur A* bertahap tanpa memotong ke dalam bola/dinding."""
        pts = np.asarray(pts, dtype=float)
        if len(pts) < 3:
            return pts
        for iters in (3, 2, 1):
            sm = chaikin(pts, iters)
            if len(sm) <= 2 or all(self.planner.free(pt, circles, rects) for pt in sm[1:-1]):
                return sm
        return pts

    def _plan_curved_gate_path(self, x: float, y: float, yaw: float, gate: dict,
                               circles, rects, replan: bool = False, allow_bow: bool = True):
        """Hasilkan jalur melengkung Bezier yang bebas rintangan & aman di celah rapat."""
        p0 = np.array([x, y], dtype=float)
        p3 = np.array(gate['center'], dtype=float)
        vec = p3 - p0
        dist = float(math.hypot(vec[0], vec[1]))
        if dist < 0.08 or not self.planner.free(p3, circles, rects):
            return None

        u_dir = vec / dist
        perp = np.array([-u_dir[1], u_dir[0]], dtype=float)
        nx, ny = float(gate['normal'][0]), float(gate['normal'][1])
        n_norm = math.hypot(nx, ny)
        n_vec = np.array([nx / n_norm, ny / n_norm], dtype=float) if n_norm > 1e-6 else u_dir
        h_vec = np.array([math.cos(yaw), math.sin(yaw)], dtype=float)

        # Pilih arah masuk sejajar celah merah-hijau yang searah gerak/hadapan robot
        dot_u = float(np.dot(n_vec, u_dir))
        if abs(dot_u) >= 0.20:
            t_in = n_vec if dot_u >= 0.0 else -n_vec
        else:
            t_in = n_vec if float(np.dot(n_vec, h_vec)) >= 0.0 else -n_vec

        # Bias lengkungan ke arah tengah arena agar tidak mepet dinding luar
        if len(self.arena_bounds) == 4:
            acx = 0.5 * (self.arena_bounds[0] + self.arena_bounds[1])
            acy = 0.5 * (self.arena_bounds[2] + self.arena_bounds[3])
        else:
            acx = acy = 0.5 * self.c.size
        mid_xy = 0.5 * (p0 + p3)
        pref_sign = 1.0 if float(np.dot(np.array([acx, acy]) - mid_xy, perp)) >= 0.0 else -1.0

        d_yaw = abs(wrap(math.atan2(u_dir[1], u_dir[0]) - yaw))
        cross_h = float(h_vec[0] * u_dir[1] - h_vec[1] * u_dir[0])
        cross_in = float(t_in[0] * u_dir[1] - t_in[1] * u_dir[0])
        nearly_collinear = (abs(cross_h) < 0.22 and abs(cross_in) < 0.22)

        cands = []
        if dist > 0.24:
            # Gate terpisah jauh -> utamakan gerakan melengkung lembut dulu (jangan lurus kaku)
            if d_yaw <= math.radians(105.0):
                l1 = clamp(0.36 * dist, 0.09, 0.32)
                l2 = clamp(0.34 * dist, 0.08, 0.28)
                if nearly_collinear and allow_bow and not replan and self.curve_arc_m > 0.01:
                    bow_mag = clamp(self.curve_arc_m * clamp(dist / 0.55, 0.55, 1.35), 0.07, 0.24)
                    for sgn in (pref_sign, -pref_sign):
                        bow = sgn * perp * bow_mag
                        cands.append((p0 + u_dir * (0.30 * dist) + bow,
                                      p3 - t_in * (0.28 * dist) + 0.65 * bow))
                cands.append((p0 + h_vec * l1, p3 - t_in * l2))
            if allow_bow and not replan:
                arc_mag = clamp(0.28 * dist, 0.09, max(0.14, self.curve_arc_m * 1.25))
                l_in = clamp(0.26 * dist, 0.06, 0.22)
                for sgn in (pref_sign, -pref_sign):
                    c_arc = mid_xy + sgn * perp * arc_mag
                    cands.append((0.5 * p0 + 0.5 * c_arc, p3 - t_in * l_in))
        else:
            # Gate rapat -> cukup lengkungan masuk halus sejajar lorong merah-hijau tanpa melebar ke bola
            if d_yaw <= math.radians(75.0) and not nearly_collinear:
                l1 = clamp(0.35 * dist, 0.03, 0.10)
                l2 = clamp(0.35 * dist, 0.03, 0.10)
                cands.append((p0 + h_vec * l1, p3 - t_in * l2))

        n_pts = max(18, int(math.ceil(dist / 0.025)) + 1)
        ts = np.linspace(0.0, 1.0, n_pts)[:, None]
        omt = 1.0 - ts
        max_overshoot = 0.020 if dist > 0.24 else 0.012
        for p1, p2 in cands:
            curve = (omt ** 3) * p0 + 3.0 * (omt ** 2) * ts * p1 + 3.0 * omt * (ts ** 2) * p2 + (ts ** 3) * p3
            # Jangan sampai kurva melampaui titik tengah checkpoint ke sisi belakang
            proj_overshoot = np.max((curve - p3) @ u_dir)
            if proj_overshoot > max_overshoot:
                continue
            if all(self.planner.free(pt, circles, rects) for pt in curve[1:-1]):
                return curve
        return None

    def plan_to_gate(self, gate, replan=False) -> bool:
        x, y, yaw = self.pose
        gid = int(gate['id'])
        self.current_gate_id = gid
        self.planned_gate_center = list(gate['center'])
        self.planned_gate_heading = float(gate['heading'])
        if not replan:
            self.gate_entry_crossed = False
            self.gate_plan_time = self.now()

        # Cek keselamatan celah
        if gate['gap'] < self.min_gate_gap:
            self.get_logger().warn(f'Gerbang {gid} terlalu sempit ({gate["gap"]:.2f} m < {self.min_gate_gap:.2f} m)! Robot berhenti.')
            self.send_stop()
            return False

        # Rintangan A*
        circles, rects = self.obstacles(exclude_gate_id=gid, tight=False)

        app = gate.get('approach') or [gate['center'][0] - gate['normal'][0] * 0.25, gate['center'][1] - gate['normal'][1] * 0.25]
        centre = gate['center']
        exit_pt = gate.get('exit') or [gate['center'][0] + gate['normal'][0] * 0.25, gate['center'][1] + gate['normal'][1] * 0.25]

        step_m = 0.025 if self.c.size <= 2.5 else 0.04
        if self.stop_at_gate_center:
            used_c, used_r = circles, rects
            p_smooth = None
            direct_dist = math.hypot(centre[0] - x, centre[1] - y)

            def _plen(arr) -> float:
                return float(np.sum(np.linalg.norm(np.diff(arr, axis=0), axis=1))) if len(arr) >= 2 else 0.0

            if self.l_shape_gate_paths:
                p_smooth = self._plan_l_shape_gate_path(x, y, yaw, gate, circles, rects, replan=replan)
            elif self.curved_gate_paths:
                p_smooth = self._plan_curved_gate_path(x, y, yaw, gate, circles, rects,
                                                       replan=replan, allow_bow=True)
            if p_smooth is None:
                p_goal = self.planner.plan((x, y), centre, circles, rects)
                # Bila rute normal memutar jauh ke luar gerbang, cek apakah jalur dalam (tight) lebih pendek & langsung
                detour_too_long = (
                    p_goal is not None
                    and _plen(p_goal) > max(0.40, 1.55 * direct_dist)
                )
                if (p_goal is None or detour_too_long) and self.c.size <= 2.5:
                    t_c, t_r = self.obstacles(exclude_gate_id=gid, tight=True)
                    p_cand = None
                    if self.l_shape_gate_paths:
                        p_cand = self._plan_l_shape_gate_path(x, y, yaw, gate, t_c, t_r, replan=replan)
                    elif self.curved_gate_paths:
                        p_cand = self._plan_curved_gate_path(x, y, yaw, gate, t_c, t_r,
                                                             replan=replan, allow_bow=False)
                    if p_cand is not None:
                        p_smooth = p_cand
                        used_c, used_r = t_c, t_r
                    else:
                        p_tight = self.planner.plan((x, y), centre, t_c, t_r)
                        if p_tight is not None and (p_goal is None or _plen(p_tight) < 0.80 * _plen(p_goal)):
                            p_goal = p_tight
                            used_c, used_r = t_c, t_r

                if p_smooth is None:
                    if p_goal is None:
                        if self.safety_stop_dist > 0.0:
                            self.follower = None
                            self.send_stop()
                            self.get_logger().warn(
                                f'Jalur ke Gerbang {gid} terhalang batas/rintangan! Pastikan ada celah aman dari bola/dinding.')
                            return False
                        p_goal = np.array([[x, y], centre])
                    # Saat replan di tengah lintasan, jangan ganti ke jalur memutar keluar bila follower lama masih dekat & mengarah dalam
                    off_old_path = (
                        self.follower is not None
                        and float(np.min(np.hypot(self.follower.path[:, 0] - x, self.follower.path[:, 1] - y))) > 0.12
                    )
                    if (replan and self.follower is not None and not off_old_path
                            and _plen(p_goal) > max(0.45, 1.65 * direct_dist)):
                        old_rem = max(0.0, float(self.follower.length - self.follower.s[self.follower.idx]))
                        if _plen(p_goal) > old_rem + 0.18:
                            self.last_plan = self.now()
                            return True
                    p_smooth = p_goal if self.l_shape_gate_paths else self._smooth_free_path(p_goal, used_c, used_r)

            if (math.hypot(p_smooth[-1][0] - centre[0], p_smooth[-1][1] - centre[1]) > 0.005
                    and self.planner.free(centre, used_c, used_r)):
                p_smooth = np.vstack([p_smooth, [centre]])
            full_path = resample(p_smooth, step_m)
            goal_tol = max(0.025, min(0.055, self.gate_center_tol * 0.75))
        else:
            # Rencanakan A* dari posisi saat ini ke titik masuk (approach) gerbang
            p_approach = self.planner.plan((x, y), app, circles, rects)
            if p_approach is None and self.c.size <= 2.5:
                c_tight, r_tight = self.obstacles(exclude_gate_id=gid, tight=True)
                p_approach = self.planner.plan((x, y), app, c_tight, r_tight)
                if p_approach is None:
                    p_approach = self.planner.plan((x, y), centre, c_tight, r_tight)
            if p_approach is None:
                if self.safety_stop_dist > 0.0:
                    self.follower = None
                    self.send_stop()
                    self.get_logger().warn(
                        f'Jalur ke Gerbang {gid} terhalang batas/rintangan! Pastikan ada celah aman dari bola/dinding.')
                    return False
                # Jika mode simulasi tanpa safety guard, fallback garis langsung
                p_approach = np.array([[x, y], app])

            # Haluskan p_approach dulu, lalu sambungkan koridor tegak lurus: approach -> center -> exit
            p_app_smooth = chaikin(p_approach, 2)
            corridor = np.array([app, centre, exit_pt])
            full_path = np.vstack([p_app_smooth, corridor[1:]])
            full_path = resample(chaikin(full_path, 1 if self.c.size <= 2.5 else 2), step_m)
            goal_tol = 0.05 if self.c.size <= 2.5 else 0.08

        self.follower = self._make_follower(full_path, self.v_max, goal_tol)
        self.publish_path(full_path)
        self.last_plan = self.now()
        self.get_logger().info(f"{'REPLAN ' if replan else ''}Menuju Gerbang {gid} | Titik tengah: ({centre[0]:.2f}, {centre[1]:.2f}) | Celah: {gate['gap']:.2f}m")
        return True

    def current_gate_moved(self) -> bool:
        if self.current_gate_id is None or self.current_gate_id not in self.active_gates:
            return False
        cur = self.active_gates[self.current_gate_id]
        if self.planned_gate_center is None:
            return False
        d = math.hypot(cur['center'][0] - self.planned_gate_center[0],
                       cur['center'][1] - self.planned_gate_center[1])
        d_ang = abs(wrap(cur['heading'] - self.planned_gate_heading))
        return d > self.replan_move or d_ang > math.radians(12)

    def path_obstructed(self) -> bool:
        """Cek apakah jalur yang sedang diikuti robot terhalang oleh bola gerbang yang digeser."""
        if self.follower is None or len(self.follower.path) == 0:
            return False
        # Ambil jendela segmen jalur ke depan (hingga ~1.4 m)
        rem_path = self.follower.path[self.follower.idx:self.follower.idx + 35]
        if len(rem_path) == 0:
            return False
        c = self.c
        margin = 0.005 if c.size <= 2.5 else 0.04
        danger_dist = c.ball_radius + c.robot_half_width + margin
        for gid, g in self.active_gates.items():
            if gid == self.current_gate_id:
                continue
            for col in ('red', 'green'):
                bx, by = g[col]
                d2 = (rem_path[:, 0] - bx) ** 2 + (rem_path[:, 1] - by) ** 2
                if np.min(d2) < danger_dist ** 2:
                    return True
        return False

    # ---------------- Misi Objek 11, 12, 13 (A*) ----------------
    def box_sides(self, name):
        c = self.c
        centre = np.array([c.size / 2.0, c.size / 2.0])
        x, y, yaw, _ = self.get_obj(name)
        b = c.box_by_color[name]
        pos = np.array([x, y])
        u = np.array([math.cos(yaw), math.sin(yaw)])
        v = np.array([-math.sin(yaw), math.cos(yaw)])
        out = pos - centre
        out = out / (np.linalg.norm(out) + 1e-9)
        sign = 1.0 if b['side'] == 'outer' else -1.0
        res = []
        for n, d, is_long in ((u, b['standoff_end'], False), (-u, b['standoff_end'], False),
                              (v, b['standoff'], True), (-v, b['standoff'], True)):
            p = pos + n * d
            r = p - centre
            tang = np.array([-r[1], r[0]])
            tang = tang / (np.linalg.norm(tang) + 1e-9)
            axes = [u, -u, v, -v]
            head = axes[int(np.argmax([float(np.dot(a, tang)) for a in axes]))]
            score = sign * float(np.dot(n, out))
            rank = (1 if (is_long and score >= 0.3) else 0, score)
            res.append((rank, score, float(p[0]), float(p[1]), math.atan2(head[1], head[0])))
        res.sort(key=lambda t: t[0], reverse=True)
        return [(sc, x_, y_, h_) for _, sc, x_, y_, h_ in res]

    def via_after_blue(self, pos, yaw):
        heading = np.array([math.cos(yaw), math.sin(yaw)])
        for score, sx, sy, _ in self.box_sides('blue')[1:3]:
            if score > 0.3 and float(np.dot(np.array([sx, sy]) - np.asarray(pos), heading)) > 0.10:
                return (sx, sy)
        return None

    def candidates(self, target):
        c = self.c
        if target in ('blue', 'green'):
            return [(sx, sy, hy) for _, sx, sy, hy in self.box_sides(target)]
        fx, fy, fyaw, _ = self.get_obj('finish')
        axis = np.array([math.cos(fyaw), math.sin(fyaw)])
        cands = []
        for sgn in (1.0, -1.0):
            n = sgn * np.array([-axis[1], axis[0]])
            p = np.array([fx, fy]) + n * c.finish_standoff
            cands.append((float(p[0]), float(p[1]), wrap(math.atan2(-n[1], -n[0]))))
        return cands

    def begin_leg(self, target, replan=False) -> bool:
        x, y, yaw = self.pose
        circles, rects = self.obstacles()
        lead = None
        if not replan:
            for d in (0.35, 0.30, 0.25, 0.20, 0.15):
                p0 = (x + d * math.cos(yaw), y + d * math.sin(yaw))
                if self.planner.free(p0, circles, rects):
                    lead = p0
                    break
        plan_start = lead if lead is not None else (x, y)
        cands = self.candidates(target)
        best = None
        for sx, sy, fyaw in cands:
            if not (0.2 < sx < self.c.size - 0.2 and 0.2 < sy < self.c.size - 0.2):
                continue
            path = self.plan_with_via(target, replan, plan_start, (sx, sy), circles, rects, (x, y, yaw))
            if path is None:
                continue
            if lead is not None:
                path = resample(chaikin(np.vstack([[x, y], path]), 2), 0.04)
            else:
                path = resample(chaikin(path, 2), 0.04)
            length = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
            if target == 'finish':
                if best is None or length < best[0]:
                    best = (length, path, fyaw)
            else:
                best = (length, path, fyaw)
                break

        self.last_plan = self.now()
        self.target = target
        self.phase = 'TRAVEL'
        if best is None:
            self.follower = None
            self.get_logger().warn(f'Tidak ada rute ke {CODES[target]}; mencoba lagi.')
            return False

        self.follower = self._make_follower(best[1], self.v_leg, 0.06)
        self.final_yaw = best[2]
        self.plan_objs = {n: self.get_obj(n)[:3] for n in ORDER}
        self.publish_path(best[1])

        tx, ty, _, det = self.get_obj(target)
        self.get_logger().info(
            ('REPLAN' if replan else 'Menuju') + f' {CODES[target]} di ({tx:.2f}, {ty:.2f}) '
            f'[{"terdeteksi kamera" if det else "posisi awal"}] rute {best[0]:.2f} m')
        return True

    def plan_with_via(self, target, replan, start, goal, circles, rects, pose):
        via = None
        if target == 'green':
            fresh_start = not replan
            if replan:
                bx, by, _, _ = self.get_obj('blue')
                gx, gy, _, _ = self.get_obj('green')
                fresh_start = math.hypot(start[0] - bx, start[1] - by) < math.hypot(start[0] - gx, start[1] - gy)
            if fresh_start:
                via = self.via_after_blue((pose[0], pose[1]), pose[2])
        if via is None:
            return self.planner.plan(start, goal, circles, rects)
        p1 = self.planner.plan(start, via, circles, rects)
        p2 = self.planner.plan(via, goal, circles, rects)
        if p1 is None or p2 is None:
            return self.planner.plan(start, goal, circles, rects)
        return np.vstack([p1, p2[1:]])

    def object_moved(self) -> bool:
        for n in ORDER:
            cur = self.get_obj(n)
            old = self.plan_objs.get(n)
            if old is None:
                continue
            if math.hypot(cur[0] - old[0], cur[1] - old[1]) > self.replan_move:
                return True
            if n != 'finish' and abs(wrap(2 * (cur[2] - old[2]))) / 2 > math.radians(25):
                return True
        return False

    def _apply_safety_guard(self, x: float, y: float, yaw: float, v: float, w: float, now: float):
        """Rem, mundur & putar menghindar real-time agar robot tidak menyentuh bola, kotak, atau dinding."""
        if self.safety_stop_dist <= 0.0:
            return v, w

        hazards = []
        cur_gate = self.active_gates.get(self.current_gate_id) if self.phase == 'GATES' else None
        in_target_funnel = False
        if cur_gate is not None:
            cgx, cgy = cur_gate['center']
            cnx, cny = cur_gate['normal']
            cgap = float(cur_gate.get('gap', 0.24))
            long_g = (x - cgx) * cnx + (y - cgy) * cny
            lat_g = abs((x - cgx) * (-cny) + (y - cgy) * cnx)
            in_target_funnel = (
                -0.26 <= long_g <= 0.16
                and lat_g < max(0.055, cgap * 0.36)
            )

        for gid, g in self.active_gates.items():
            is_cur = (self.phase == 'GATES' and gid == self.current_gate_id)
            if is_cur:
                cgap = float(g.get('gap', 0.24))
                if in_target_funnel:
                    # Robot 15x15 cm di corong masuk: tepi roda 7.5 cm + bola 1.8 cm = 9.3 cm -> jaga >= 9.4 cm
                    thr = min(0.094, cgap * 0.42)
                    sec_deg = 78.0
                else:
                    thr = min(0.112, max(0.096, cgap * 0.45))
                    sec_deg = 98.0
            else:
                if gid in self.visited_gates and self.stop_at_gate_center:
                    thr = min(self.safety_stop_dist, 0.098)
                else:
                    thr = self.safety_stop_dist
                sec_deg = 95.0 if gid in self.visited_gates else 112.0
            for col in ('red', 'green'):
                hazards.append((float(g[col][0]), float(g[col][1]), thr, sec_deg, is_cur, f'bola G{gid:02d}'))

        for name in ('blue', 'green'):
            if self.phase == 'TRAVEL' and self.target == name:
                continue
            bx, by, _, _ = self.get_obj(name)
            hazards.append((bx, by, self.safety_stop_dist + 0.025, 110.0, False, f'kotak {name}'))

        if not (self.phase == 'TRAVEL' and self.target == 'finish'):
            fx, fy, fyaw, _ = self.get_obj('finish')
            for p in self.c.finish_balls(fx, fy, fyaw):
                hazards.append((float(p[0]), float(p[1]), self.safety_stop_dist, 110.0, False, 'finish'))

        corner_ctx = None
        if len(self.arena_bounds) == 4:
            bx0, bx1, by0, by1 = self.arena_bounds
            wm = 0.112
            wm_l = 0.060 if (cur_gate is not None and (cur_gate['center'][0] - bx0) < 0.12) else wm
            wm_r = 0.060 if (cur_gate is not None and (bx1 - cur_gate['center'][0]) < 0.12) else wm
            wm_b = 0.060 if (cur_gate is not None and (cur_gate['center'][1] - by0) < 0.12) else wm
            wm_t = 0.060 if (cur_gate is not None and (by1 - cur_gate['center'][1]) < 0.12) else wm
            wall_pts = [
                (bx0, y, wm_l, 110.0, False, 'dinding kiri'),
                (bx1, y, wm_r, 110.0, False, 'dinding kanan'),
                (x, by0, wm_b, 110.0, False, 'dinding bawah'),
                (x, by1, wm_t, 110.0, False, 'dinding atas'),
            ]
            hazards.extend(wall_pts)

            cx_ar, cy_ar = 0.5 * (bx0 + bx1), 0.5 * (by0 + by1)
            ang_in = math.atan2(cy_ar - y, cx_ar - x)
            err_in = wrap(ang_in - yaw)
            turn_in_dir = 1.0 if err_in >= 0.0 else -1.0
            in_corner = (min(x - bx0, bx1 - x) < 0.22) and (min(y - by0, by1 - y) < 0.22)
            wall_ahead = any(
                math.hypot(wx - x, wy - y) < 0.160
                and abs(wrap(math.atan2(wy - y, wx - x) - yaw)) < math.radians(80.0)
                for wx, wy, _, _, _, _ in wall_pts
            )
            corner_ctx = (in_corner, wall_ahead, abs(err_in), turn_in_dir)

        worst_stop = None
        worst_warn = None
        warn_band = 0.065
        for hx, hy, thr, sec_deg, is_cur, label in hazards:
            d = math.hypot(hx - x, hy - y)
            if d >= thr + warn_band:
                continue
            rel = wrap(math.atan2(hy - y, hx - x) - yaw)
            if abs(rel) > math.radians(sec_deg):
                continue
            margin = d - thr
            if margin < 0.0:
                if worst_stop is None or margin < worst_stop[0]:
                    worst_stop = (margin, d, rel, is_cur, label, thr)
            elif (not is_cur and abs(rel) <= math.radians(95.0)) or (is_cur and margin < 0.018 and abs(rel) <= math.radians(78.0)):
                if worst_warn is None or margin < worst_warn[0]:
                    worst_warn = (margin, d, rel, label)

        def _corner_reverse_pulse(turn_dir: float, mag_w: float, warn_msg: str):
            """Mundurkan kedua roda & arahkan hidung ke tengah arena secara bertahap."""
            phase = self.avoid_step % 2
            self.avoid_step += 1
            if phase == 0:
                av_v = -0.085
                av_w = clamp(turn_dir * mag_w, -self.w_max, self.w_max)
                latch_s = 0.36
            else:
                av_v, av_w = 0.0, 0.0
                latch_s = 0.14
            self.avoid_until = now + latch_s
            self.avoid_cmd = (av_v, av_w)
            self.avoid_replan_needed = True
            if (now - self.last_safety_warn) > 1.2:
                self.last_safety_warn = now
                self.get_logger().warn(warn_msg)
            return av_v, av_w

        if worst_stop is not None:
            _, d, rel, is_cur, label, thr = worst_stop
            if now < self.avoid_until:
                return self.avoid_cmd
            is_wall_or_corner = (
                label.startswith('dinding')
                or (corner_ctx is not None and corner_ctx[0] and corner_ctx[2] > math.radians(75.0))
            )
            if is_wall_or_corner:
                tdir = corner_ctx[3] if corner_ctx is not None else (-1.0 if rel >= 0.0 else 1.0)
                return _corner_reverse_pulse(
                    tdir, 0.35, f'Batas {label} ({d * 100.0:.1f} cm) -> mundur keluar & belok ke tengah arena!'
                )

            turn_dir = -1.0 if rel >= 0.0 else 1.0
            phase = self.avoid_step % 4
            self.avoid_step += 1
            if phase == 0:
                # Langkah 1: mundur belok tipis menjauh dari bola yang hampir tersenggol roda
                av_v = -0.055
                av_w = clamp(turn_dir * 0.55, -self.w_max, self.w_max)
                latch_s = 0.18
            elif phase == 2:
                # Langkah 2: maju belok 1 roda menjauh bergantian (dengan jeda di phase 1 & 3)
                av_v = 0.0
                av_w = clamp(turn_dir * max(self.min_turn_w, 0.68), -self.w_max, self.w_max)
                latch_s = 0.16
            else:
                av_v, av_w = 0.0, 0.0
                latch_s = 0.10
            self.avoid_until = now + latch_s
            self.avoid_cmd = (av_v, av_w)
            self.avoid_replan_needed = (not is_cur)
            if (now - self.last_safety_warn) > 1.2:
                self.last_safety_warn = now
                self.get_logger().warn(
                    f'Batas aman aktif ({d * 100.0:.1f} cm ke {label}) -> mundur-belok gantian sikit-sikit!'
                )
            return av_v, av_w

        if now < self.avoid_until:
            return self.avoid_cmd

        # Jika robot terpojok atau terlalu dekat dinding depan & masih menghadap dinding, mundur dulu daripada memaksa maju
        if (corner_ctx is not None and not in_target_funnel
                and (corner_ctx[0] or corner_ctx[1])
                and corner_ctx[2] > math.radians(85.0)
                and (abs(w) > 0.20 or v > 0.01)):
            return _corner_reverse_pulse(
                corner_ctx[3], 0.38,
                f'Posisi pojok/dinding (hadap melenceng {math.degrees(corner_ctx[2]):.0f}°) -> mundur berputar keluar!'
            )

        self.avoid_step = 0

        if worst_warn is not None:
            margin, _, rel, _ = worst_warn
            ratio = 1.0 - (margin / warn_band)
            turn_dir = -1.0 if rel >= 0.0 else 1.0
            v = min(v, min(0.068, self.v_max * 0.85))
            w = clamp(w + turn_dir * self.safety_steer_gain * ratio, -min(self.w_max, 0.62), min(self.w_max, 0.62))

        return v, w

    # ---------------- Loop Kendali Utama ----------------
    def loop(self) -> None:
        now = self.now()
        dt = 0.05 if self.last_loop_time is None else clamp(now - self.last_loop_time, 0.01, 0.25)
        self.last_loop_time = now
        if (self.phase == 'IDLE' and self.auto_start and self.first_pose_time is not None
                and now - self.first_pose_time >= self.start_delay):
            self.start_run()
        if self.phase in ('IDLE', 'DONE'):
            return

        stale = self.pose is None or (now - self.pose_time) > self.pose_timeout
        if stale:
            if self.phase != 'LOST_POSE':
                self.get_logger().warn('Pose hilang -> robot berhenti sementara.')
                self.prev_phase = self.phase
                self.phase = 'LOST_POSE'
                self.lost_pose_start = now
                self.lost_pose_xy = (self.pose[0], self.pose[1]) if self.pose is not None else None
            self.send_stop()
            return
        if self.phase == 'LOST_POSE':
            self.phase = self.prev_phase
            if (self.lost_pose_start is not None and (now - self.lost_pose_start) >= 1.5
                    and self.run_start_xy is not None and self.lost_pose_xy is not None
                    and len(self.visited_gates) >= 1
                    and math.hypot(self.pose[0] - self.run_start_xy[0], self.pose[1] - self.run_start_xy[1]) <= 0.25
                    and math.hypot(self.pose[0] - self.lost_pose_xy[0], self.pose[1] - self.lost_pose_xy[1]) >= 0.45):
                self.get_logger().info('Robot diambil kembali ke posisi awal -> mengulang misi dari Gate 1!')
                self.lost_pose_start = None
                self.reset_mission()
                self.start_run()
                return
            self.lost_pose_start = None
            self.get_logger().info('Pose kembali, lanjut.')

        x, y, yaw = self.pose
        cmd = Twist()

        # FASE 1: GERBANG DINAMIS
        if self.phase == 'GATES':
            if self.stop_at_gate_center and self.gate_dwell_until > 0.0:
                self.send_stop()
                if now < self.gate_dwell_until:
                    return
                self.gate_dwell_until = 0.0
                done_gid = self.current_gate_id
                if done_gid is not None:
                    self.visited_gates.add(done_gid)
                    total_g = max(1, len(self.active_gates))
                    self.get_logger().info(
                        f"Checkpoint Gerbang {done_gid} BERHASIL berhenti di tengah! ({len(self.visited_gates)}/{total_g} selesai)"
                    )
                self.follower = None
                self.last_nav_pose = (x, y, yaw)
                self.plan_next_gate()
                return

            if self.follower is None:
                self.plan_next_gate()
                self.send_stop()
                return

            dist_to_path = float(np.min(np.hypot(self.follower.path[:, 0] - x, self.follower.path[:, 1] - y)))
            off_track = dist_to_path > 0.10
            # Cek jika robot melenceng dari jalur, jalur terhalang, baru selesai menghindar, atau gerbang bergeser (bila tidak dikunci)
            need_replan = (
                (self.avoid_replan_needed and now >= self.avoid_until)
                or (now - self.last_plan > 0.35 and off_track)
                or (now - self.last_plan > 0.50 and self.path_obstructed())
                or (not (self.lock_gates_on_start and self.gates_locked)
                    and now - self.last_plan > 0.20 and self.current_gate_moved())
            )
            if need_replan:
                self.avoid_replan_needed = False
                cur_gate = self.active_gates[self.current_gate_id]
                self.plan_to_gate(cur_gate, replan=True)
                if self.follower is None:
                    self.send_stop()
                    return

            v, w, done = self.follower.step(x, y, yaw, dt=dt)

            # Dynamic proximity safety + pelindung batas rintangan/dinding real-time
            min_obs_dist = 1e9
            for gid, g in self.active_gates.items():
                for col in ('red', 'green'):
                    d = math.hypot(x - g[col][0], y - g[col][1]) - self.c.ball_radius
                    if d < min_obs_dist:
                        min_obs_dist = d
            slow_thr = self.c.robot_half_width + (0.015 if self.c.size <= 2.5 else 0.04)
            if min_obs_dist < slow_thr:
                v = min(v, 0.14 if self.c.size <= 2.5 else 0.08)

            v, w = self._apply_safety_guard(x, y, yaw, v, w, now)
            cmd.linear.x, cmd.angular.z = float(v), float(w)

            # Cek apakah robot sudah mencapai checkpoint gerbang
            gate = self.active_gates.get(self.current_gate_id)
            gate_passed = False
            if gate:
                cx, cy = gate['center']
                nx, ny = gate['normal']
                gap = float(gate.get('gap', 0.24))
                if self.stop_at_gate_center:
                    dist_center = math.hypot(x - cx, y - cy)
                    if dist_center <= self.gate_center_tol or (
                            done and dist_center <= max(0.085, self.gate_center_tol + 0.035)
                            and (now - self.gate_plan_time) > 0.40):
                        self.send_stop()
                        self.follower = None
                        if self.gate_dwell_s > 0.0:
                            self.gate_dwell_until = now + self.gate_dwell_s
                            self.get_logger().info(
                                f"Checkpoint Gerbang {self.current_gate_id} TERCAPAI tepat di tengah "
                                f"(jarak {dist_center * 100.0:.1f} cm) -> berhenti {self.gate_dwell_s:.1f}s."
                            )
                            return
                        gate_passed = True
                else:
                    exit_pt = gate.get('exit') or [cx + nx * 0.25, cy + ny * 0.25]
                    exit_tol = min(0.15, 0.75 * self.c.gate_approach)
                    prev_xy = self.last_nav_pose[:2] if self.last_nav_pose is not None else (
                        self.prev_pose[:2] if self.prev_pose is not None else (x, y))
                    long_now = (x - cx) * nx + (y - cy) * ny
                    long_prev = (prev_xy[0] - cx) * nx + (prev_xy[1] - cy) * ny
                    lat_now = abs((x - cx) * (-ny) + (y - cy) * nx)
                    if (seg_intersect(prev_xy, (x, y), gate['red'], gate['green'])
                            and (long_now - long_prev) > -0.02):
                        self.gate_entry_crossed = True
                    elif long_prev <= 0.025 and long_now > 0.025 and lat_now <= max(0.08, gap * 0.65):
                        self.gate_entry_crossed = True

                    in_corridor = lat_now <= max(0.10, gap * 0.68)
                    if self.gate_entry_crossed and in_corridor and (
                            long_now >= 0.03 or math.hypot(x - exit_pt[0], y - exit_pt[1]) < exit_tol):
                        gate_passed = True
                    elif done and in_corridor and 0.015 <= long_now <= exit_tol + 0.16 and (now - self.gate_plan_time) > 0.40:
                        gate_passed = True

            if gate_passed:
                self.visited_gates.add(self.current_gate_id)
                total_g = max(1, len(self.active_gates))
                self.get_logger().info(f"Gerbang {self.current_gate_id} BERHASIL DILEWATI! ({len(self.visited_gates)}/{total_g} selesai)")
                self.follower = None
                self.last_nav_pose = (x, y, yaw)
                self.plan_next_gate()
                return
            if done and gate is not None and (now - self.last_plan) > 0.50:
                self.plan_to_gate(gate, replan=True)

        # FASE 2: MENUJU OBJEK (TRAVEL)
        elif self.phase == 'TRAVEL':
            if self.follower is None:
                if now - self.last_plan > 1.0:
                    self.begin_leg(self.target)
                self.send_stop()
                return
            if self.avoid_replan_needed and now >= self.avoid_until:
                self.avoid_replan_needed = False
                self.begin_leg(self.target, replan=True)
                if self.follower is None:
                    self.send_stop()
                    return
            if now - self.last_plan > 1.0 and self.object_moved():
                self.begin_leg(self.target, replan=True)
                if self.follower is None:
                    self.send_stop()
                    return
            v, w, done = self.follower.step(x, y, yaw, dt=dt)
            v, w = self._apply_safety_guard(x, y, yaw, v, w, now)
            cmd.linear.x, cmd.angular.z = float(v), float(w)
            if done:
                self.phase = 'ALIGN'
                self.align_int = 0.0
                self.align_prev_err = None

        # FASE 3: MENYESUAIKAN ORIENTASI HADAP (ALIGN - PID)
        elif self.phase == 'ALIGN':
            err = wrap(self.final_yaw - yaw)
            if abs(err) < math.radians(4.0):
                self.send_stop()
                self.align_int = 0.0
                self.align_prev_err = None
                if self.target == 'finish':
                    self.phase = 'DONE'
                    self.get_logger().info('SELESAI: robot berhenti tepat di depan 3 bola biru (no.13).')
                else:
                    self.phase = 'DWELL'
                    self.dwell_start = now
                    self.get_logger().info(f'Berdampingan dengan {CODES[self.target]}; mengambil gambar...')
            else:
                d_err = 0.0 if self.align_prev_err is None else clamp(wrap(err - self.align_prev_err) / dt, -4.0, 4.0)
                self.align_prev_err = err
                if abs(err) < math.radians(35.0):
                    self.align_int = clamp(self.align_int + err * dt, -0.45, 0.45)
                w_align = self.align_kp * err + self.align_ki * self.align_int + self.align_kd * d_err
                cmd.angular.z = clamp(w_align, -self.w_max, self.w_max)
                if abs(cmd.angular.z) < 0.2:
                    cmd.angular.z = math.copysign(0.2, err)

        # FASE 4: DIAM SEJENAK AMBIL GAMBAR (DWELL)
        elif self.phase == 'DWELL':
            self.send_stop()
            if self.target in self.captured or (now - self.dwell_start) >= self.dwell_timeout:
                if self.target == 'blue':
                    self.begin_leg('green')
                elif self.target == 'green':
                    self.begin_leg('finish')

        self.last_nav_pose = (x, y, yaw)
        self.cmd_pub.publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GateNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if rclpy.ok():
                node.send_stop()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
