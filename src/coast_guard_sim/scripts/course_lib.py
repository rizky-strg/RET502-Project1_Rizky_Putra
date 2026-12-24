#!/usr/bin/env python3
"""Library bersama (tanpa dependensi ROS) untuk paket coast_guard_sim.

Isi:
  * Course      : memuat course.yaml -> semua geometri dalam meter (frame `map`)
  * build_path  : waypoint -> jalur halus (Chaikin) yang diresample
  * PathFollower: pure-pursuit untuk robot diferensial
  * kamera      : proyeksi piksel <-> map untuk kamera overhead
  * helper Image ROS <-> numpy tanpa cv_bridge
"""

import math
import os

import numpy as np
import yaml


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def latest_image_qos():
    """QoS depth=1 (BEST_EFFORT) agar frame kamera selalu paling baru tanpa antrean delay."""
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )


def latest_reliable_image_qos():
    """QoS depth=1 (RELIABLE) untuk output debug/annotated agar kompatibel dengan RViz tanpa antrean."""
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quat_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def default_course_path() -> str:
    """Cari course.yaml: share dir (terinstal) atau folder config di sebelah scripts."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('coast_guard_sim'),
                            'config', 'course.yaml')
    except Exception:  # noqa: BLE001
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.normpath(os.path.join(here, '..', 'config', 'course.yaml'))


def seg_intersect(p1, p2, q1, q2) -> bool:
    """True jika segmen p1-p2 memotong segmen q1-q2."""
    def ccw(a, b, c):
        return (c[1] - a[1]) * (b[0] - a[0]) - (b[1] - a[1]) * (c[0] - a[0])
    d1 = ccw(p1, p2, q1)
    d2 = ccw(p1, p2, q2)
    d3 = ccw(q1, q2, p1)
    d4 = ccw(q1, q2, p2)
    return (d1 * d2 < 0.0) and (d3 * d4 < 0.0)


def compute_gate_geometry(red_pos, green_pos, approach_dist=0.25):
    """Kalkulasi geometri gerbang:
    Red di sisi kiri, Green di sisi kanan arah gerak robot (aturan maritim).
    Return dict: {
        'center': (cx, cy),
        'gap': dist,
        'axis': (ux, uy),
        'normal': (nx, ny),
        'approach': (app_x, app_y),
        'exit': (exit_x, exit_y),
        'heading': yaw_rad
    }
    """
    xr, yr = float(red_pos[0]), float(red_pos[1])
    xg, yg = float(green_pos[0]), float(green_pos[1])
    dx, dy = xg - xr, yg - yr
    gap = math.hypot(dx, dy)
    if gap < 1e-6:
        gap = 1e-6
    ux, uy = dx / gap, dy / gap
    # normal: rotasi +90 deg dari sumbu red->green, sehingga red di kiri dan green di kanan
    nx, ny = -uy, ux
    cx, cy = 0.5 * (xr + xg), 0.5 * (yr + yg)
    heading = math.atan2(ny, nx)
    app_x, app_y = cx - nx * approach_dist, cy - ny * approach_dist
    exit_x, exit_y = cx + nx * approach_dist, cy + ny * approach_dist
    return {
        'center': (cx, cy),
        'gap': gap,
        'axis': (ux, uy),
        'normal': (nx, ny),
        'approach': (app_x, app_y),
        'exit': (exit_x, exit_y),
        'heading': heading
    }


# ----------------------------------------------------------------------
#  Course
# ----------------------------------------------------------------------
class Course:
    def __init__(self, path: str = None):
        self.path_file = path or default_course_path()
        with open(self.path_file, 'r', encoding='utf-8') as stream:
            cfg = yaml.safe_load(stream)
        self.cfg = cfg

        f = cfg['field']
        self.size = float(f['size_m'])
        self.scale = self.size / float(f['design_size'])
        self.wall_h = float(f['wall_height_m'])
        self.wall_t = float(f['wall_thickness_m'])
        self.grid_cells = int(f['grid_cells'])
        self.floor_rgba = list(f['floor_rgba'])
        self.grid_rgba = list(f['grid_rgba'])

        # Tema visual lapangan (dinding, list atas, tiang sudut, lantai luar)
        th = cfg.get('theme', {})
        self.theme_name = str(th.get('name', 'coastal_beach_sand'))
        self.wall_rgba = list(th.get('wall_rgba', [0.15, 0.22, 0.30, 1.0]))
        self.wall_cap_rgba = list(th.get('wall_cap_rgba', [0.90, 0.84, 0.72, 1.0]))
        self.corner_rgba = list(th.get('corner_rgba', [0.98, 0.45, 0.10, 1.0]))
        self.outside_rgba = list(th.get('outside_rgba', [0.94, 0.94, 0.96, 1.0]))

        r = cfg['robot']
        self.robot_width = float(r['width_m'])
        self.robot_half_width = float(r['half_width_m'])
        self.robot_front = float(r['front_m'])
        self.robot_marker_id = int(r['marker_id'])
        self.robot_marker_size = float(r['marker_size_m'])
        self.robot_marker_z = float(r['marker_world_z_m'])
        self.robot_marker_fwd = float(r['marker_forward_offset_m'])
        self.robot_marker_yaw_offset = math.radians(float(r['marker_yaw_offset_deg']))

        a = cfg['aruco']
        self.aruco_dict_name = str(a['dictionary'])

        c = cfg['camera']
        self.cam_w = int(c['width_px'])
        self.cam_h = int(c['height_px'])
        self.cam_fov = float(c['hfov_rad'])
        self.cam_rate = float(c['update_rate_hz'])
        self.cam_coverage = float(c['coverage_m'])
        self.cam_height = self.cam_coverage / (2.0 * math.tan(self.cam_fov / 2.0))
        self.cam_f = (self.cam_w / 2.0) / math.tan(self.cam_fov / 2.0)
        self.cam_cx = (self.cam_w - 1) / 2.0
        self.cam_cy = (self.cam_h - 1) / 2.0

        g = cfg['gate']
        self.gate_gap = float(g['gap_m'])
        self.ball_radius = float(g['ball_radius_m'])
        self.gate_approach = float(g['approach_m'])

        fin = cfg['finish']
        self.finish_number = int(fin['number'])
        self.finish_center = self.du(fin['center_du'])          # bola TENGAH
        self.finish_yaw = math.radians(float(fin['column_yaw_deg']))
        self.finish_radius = float(fin['ball_radius_m'])
        self.finish_spacing = float(fin['ball_spacing_m'])
        self.finish_height = float(fin['height_m'])
        self.finish_gap = float(fin['gap_m'])
        self.finish_tol = float(fin['tolerance_m'])
        self.finish_standoff = self.finish_radius + self.robot_front + self.finish_gap
        off = np.array(fin['start_offset_m'], dtype=float)
        self.start_heading = math.radians(float(fin['start_heading_deg']))
        sp = self.finish_center + off
        self.start_pose = (float(sp[0]), float(sp[1]), self.start_heading)

        m = cfg['mission']
        self.side_gap = float(m['side_gap_m'])
        self.side_radius = float(m['side_radius_m'])

        self.boxes = {}
        for name, b in cfg['mission_boxes'].items():
            size = np.array(b['size_m'], dtype=float)
            self.boxes[name] = {
                'name': name,
                'number': int(b['number']),
                'color': str(b['color']),
                'side': str(b['side']),
                'center': self.du(b['center_du']),
                'size': size,
                'height': float(b['height_m']),
                'yaw': math.radians(float(b['yaw_deg'])),
                # pusat robot -> pusat objek saat berdampingan: di sisi panjang / di ujung pendek
                'standoff': float(size.min()) / 2.0 + self.robot_half_width + self.side_gap,
                'standoff_end': float(size.max()) / 2.0 + self.robot_half_width + self.side_gap,
            }
        self.box_by_color = {b['color']: b for b in self.boxes.values()}

        self.gates = []
        for i, gd in enumerate(cfg['gates'], start=1):
            red0 = self.du(gd['red_du'])
            green0 = self.du(gd['green_du'])
            center = 0.5 * (red0 + green0)
            axis = green0 - red0          # dari merah ke hijau = sisi KANAN arah jalan
            axis = axis / np.linalg.norm(axis)
            normal = np.array([-axis[1], axis[0]])   # arah jalan = rotasi +90 deg dari "kanan"
            half = 0.5 * self.gate_gap
            self.gates.append({
                'index': i,
                'center': center,
                'axis': axis,
                'normal': normal,
                'red': center - axis * half,
                'green': center + axis * half,
            })

        self.waypoints = self._expand_waypoints(cfg['waypoints_du'])

    # ---- konversi satuan / frame ----
    def du(self, xy) -> np.ndarray:
        return np.array([float(xy[0]), float(xy[1])]) * self.scale

    def map_to_world(self, x: float, y: float):
        return x - self.size / 2.0, y - self.size / 2.0

    def world_to_map(self, x: float, y: float):
        return x + self.size / 2.0, y + self.size / 2.0

    # ---- waypoint -> jalur ----
    def _expand_waypoints(self, items):
        pts = []
        for item in items:
            if isinstance(item, str) and item == 'start':
                pts.append(np.array(self.start_pose[:2], dtype=float))
            elif isinstance(item, dict) and 'gate' in item:
                gate = self.gates[int(item['gate']) - 1]
                pts.append(gate['center'] - gate['normal'] * self.gate_approach)
                pts.append(gate['center'].copy())
                pts.append(gate['center'] + gate['normal'] * self.gate_approach)
            else:
                pts.append(self.du(item))
        return np.array(pts, dtype=float)

    def finish_balls(self, cx: float, cy: float, yaw: float):
        """Posisi 3 bola biru untuk pusat (bola tengah) & arah jajaran `yaw`."""
        a = np.array([math.cos(yaw), math.sin(yaw)])
        c = np.array([cx, cy])
        return [c - a * self.finish_spacing, c, c + a * self.finish_spacing]

    def path(self, ds: float = 0.04, iterations: int = 2) -> np.ndarray:
        return build_path(self.waypoints, ds=ds, iterations=iterations)

    # ---- kamera overhead ----
    def px_to_map(self, u: float, v: float, z: float = 0.0):
        depth = self.cam_height - z
        x = self.size / 2.0 + (u - self.cam_cx) / self.cam_f * depth
        y = self.size / 2.0 - (v - self.cam_cy) / self.cam_f * depth
        return x, y

    def map_to_px(self, x: float, y: float, z: float = 0.0):
        depth = self.cam_height - z
        u = self.cam_cx + (x - self.size / 2.0) / depth * self.cam_f
        v = self.cam_cy - (y - self.size / 2.0) / depth * self.cam_f
        return u, v

    def meters_to_px(self, meters: float, z: float = 0.0) -> float:
        return meters * self.cam_f / (self.cam_height - z)


def chaikin(points: np.ndarray, iterations: int) -> np.ndarray:
    pts = np.asarray(points, dtype=float)
    for _ in range(iterations):
        new = [pts[0]]
        for a, b in zip(pts[:-1], pts[1:]):
            new.append(0.75 * a + 0.25 * b)
            new.append(0.25 * a + 0.75 * b)
        new.append(pts[-1])
        pts = np.array(new)
    return pts


def resample(points: np.ndarray, ds: float) -> np.ndarray:
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    keep = np.concatenate([[True], seg > 1e-9])
    points = points[keep]
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    n = max(2, int(math.ceil(s[-1] / ds)) + 1)
    grid = np.linspace(0.0, s[-1], n)
    x = np.interp(grid, s, points[:, 0])
    y = np.interp(grid, s, points[:, 1])
    return np.stack([x, y], axis=1)


def build_path(waypoints: np.ndarray, ds: float = 0.04, iterations: int = 2) -> np.ndarray:
    return resample(chaikin(waypoints, iterations), ds)


# ----------------------------------------------------------------------
#  Pure pursuit + PID (Heading & Cross-Track Error) untuk robot diferensial
# ----------------------------------------------------------------------
class PathFollower:
    def __init__(self, path: np.ndarray, gate_centers=None, v_max=0.30, v_gate=0.20,
                 w_max=1.8, lookahead=0.35, k_w=2.2, ki_w=0.25, kd_w=0.20,
                 k_cte=1.4, ki_cte=0.20, gate_slow_radius=0.45,
                 goal_tol=0.06, rotate_threshold=1.5,
                 stop_go_turns: bool = False, turn_enter_deg: float = 28.0,
                 turn_exit_deg: float = 12.0, turn_pause_s: float = 0.35,
                 turn_step_s: float = 0.22, turn_step_pause_s: float = 0.18,
                 min_turn_w: float = 1.25,
                 drive_step_s: float = 0.0, drive_pause_s: float = 0.0):
        self.path = np.asarray(path, dtype=float)
        seg = np.linalg.norm(np.diff(self.path, axis=0), axis=1)
        self.s = np.concatenate([[0.0], np.cumsum(seg)])
        self.length = float(self.s[-1])
        self.gate_centers = [np.asarray(c, dtype=float) for c in (gate_centers or [])]
        self.v_max = v_max
        self.v_gate = v_gate
        self.w_max = w_max
        self.lookahead = lookahead
        self.k_w = k_w
        self.ki_w = ki_w
        self.kd_w = kd_w
        self.k_cte = k_cte
        self.ki_cte = ki_cte
        self.gate_slow_radius = gate_slow_radius
        self.goal_tol = goal_tol
        self.rotate_threshold = rotate_threshold
        self.stop_go_turns = bool(stop_go_turns)
        self.turn_enter_rad = math.radians(float(turn_enter_deg))
        self.turn_exit_rad = math.radians(float(turn_exit_deg))
        self.turn_pause_s = float(turn_pause_s)
        self.turn_step_s = float(turn_step_s)
        self.turn_step_pause_s = float(turn_step_pause_s)
        self.min_turn_w = float(min_turn_w)
        self.drive_step_s = float(drive_step_s)
        self.drive_pause_s = float(drive_pause_s)
        self.idx = 0

        # State PID & stop-go turn state machine
        self.e_int = 0.0
        self.cte_int = 0.0
        self.prev_e = None
        self.d_filt = 0.0
        self.last_cte = 0.0
        self.pivot_sign = 0.0
        self.sg_state = 'DRIVE'
        self.sg_timer = 0.0
        self.sg_step_t = 0.0
        self.sg_step_pause = False
        self.drv_step_t = 0.0
        self.drv_in_pause = False

    def reset(self) -> None:
        self.idx = 0
        self.e_int = 0.0
        self.cte_int = 0.0
        self.prev_e = None
        self.d_filt = 0.0
        self.last_cte = 0.0
        self.pivot_sign = 0.0
        self.sg_state = 'DRIVE'
        self.sg_timer = 0.0
        self.sg_step_t = 0.0
        self.sg_step_pause = False
        self.drv_step_t = 0.0
        self.drv_in_pause = False

    def progress(self) -> float:
        return float(self.s[self.idx] / self.length) if self.length > 0 else 1.0

    def cross_track_error(self, x: float, y: float) -> float:
        """Jarak tegak lurus ber-tanda dari garis tengah jalur di sekitar self.idx.
        Positif = robot berada di sebelah KIRI jalur, Negatif = sebelah KANAN jalur.
        """
        if len(self.path) < 2:
            return 0.0
        i0 = min(self.idx, len(self.path) - 2)
        i1 = i0 + 1
        p0 = self.path[i0]
        p1 = self.path[i1]
        tx, ty = float(p1[0] - p0[0]), float(p1[1] - p0[1])
        seg_len = math.hypot(tx, ty)
        if seg_len < 1e-6:
            return 0.0
        tx /= seg_len
        ty /= seg_len
        return tx * (y - float(p0[1])) - ty * (x - float(p0[0]))

    def step(self, x: float, y: float, yaw: float, dt: float = 0.05):
        """Return (v, w, done). Gerakan halus melengkung dengan PID Heading + Cross-Track Error."""
        dt = clamp(float(dt), 0.01, 0.25)

        # Titik terdekat, hanya maju (jendela ~2.4 m)
        hi = min(len(self.path), self.idx + 60)
        window = self.path[self.idx:hi]
        d2 = (window[:, 0] - x) ** 2 + (window[:, 1] - y) ** 2
        self.idx += int(np.argmin(d2))

        goal = self.path[-1]
        dist_goal = math.hypot(goal[0] - x, goal[1] - y)
        remaining = self.length - float(self.s[self.idx])
        if (remaining < 0.15 and dist_goal < self.goal_tol) or dist_goal < 0.05:
            return 0.0, 0.0, True

        target_s = min(self.s[self.idx] + self.lookahead, self.length)
        ti = int(np.searchsorted(self.s, target_s))
        ti = min(ti, len(self.path) - 1)
        tx, ty = self.path[ti]
        alpha_raw = wrap(math.atan2(ty - y, tx - x) - yaw)
        if abs(alpha_raw) > math.radians(135):
            if self.pivot_sign == 0.0:
                self.pivot_sign = 1.0 if alpha_raw >= 0.0 else -1.0
            alpha = self.pivot_sign * abs(alpha_raw)
        else:
            if abs(alpha_raw) < math.radians(95):
                self.pivot_sign = 0.0
            alpha = alpha_raw

        # Mode Stop-Go saat belok (jalan lurus kontinu, berhenti + delay sebelum & sesudah belok)
        if self.stop_go_turns:
            if self.sg_state == 'DRIVE':
                if abs(alpha) > self.turn_enter_rad:
                    self.sg_state = 'PRE_TURN_PAUSE'
                    self.sg_timer = 0.0
                    self.drv_step_t = 0.0
                    self.drv_in_pause = False
                    return 0.0, 0.0, False
                if self.drive_step_s > 0.0 and self.drive_pause_s > 0.0:
                    self.drv_step_t += dt
                    if not self.drv_in_pause:
                        if self.drv_step_t >= self.drive_step_s:
                            self.drv_in_pause = True
                            self.drv_step_t = 0.0
                            return 0.0, 0.0, False
                    else:
                        if self.drv_step_t >= self.drive_pause_s:
                            self.drv_in_pause = False
                            self.drv_step_t = 0.0
                        return 0.0, 0.0, False
            elif self.sg_state == 'PRE_TURN_PAUSE':
                self.sg_timer += dt
                if self.sg_timer < self.turn_pause_s:
                    return 0.0, 0.0, False
                if abs(alpha) <= self.turn_exit_rad:
                    self.sg_state = 'DRIVE'
                else:
                    self.sg_state = 'TURN'
                    self.sg_step_t = 0.0
                    self.sg_step_pause = False
                    return 0.0, 0.0, False
            elif self.sg_state == 'TURN':
                if abs(alpha) <= self.turn_exit_rad:
                    self.sg_state = 'POST_TURN_PAUSE'
                    self.sg_timer = 0.0
                    return 0.0, 0.0, False
                if self.turn_step_s > 0.0:
                    self.sg_step_t += dt
                    a_deg = math.degrees(abs(alpha))
                    if a_deg < 32.0:
                        step_dur = max(0.10, self.turn_step_s * 0.72)
                        w_scale = 0.88
                    elif a_deg < 65.0:
                        step_dur = max(0.11, self.turn_step_s * 0.88)
                        w_scale = 0.94
                    else:
                        step_dur = self.turn_step_s
                        w_scale = 1.0
                    pause_dur = self.turn_step_pause_s
                    if not self.sg_step_pause:
                        if self.sg_step_t >= step_dur:
                            self.sg_step_pause = True
                            self.sg_step_t = 0.0
                            return 0.0, 0.0, False
                        sgn = 1.0 if alpha >= 0.0 else -1.0
                        w_floor_t = self.min_turn_w * w_scale
                        w_prop = abs(self.k_w * alpha) * (0.70 if a_deg < 50.0 else 1.0)
                        w_turn = sgn * clamp(max(w_floor_t, w_prop), 0.0, self.w_max)
                        return 0.0, w_turn, False
                    else:
                        if self.sg_step_t >= pause_dur:
                            self.sg_step_pause = False
                            self.sg_step_t = 0.0
                        return 0.0, 0.0, False
                sgn = 1.0 if alpha >= 0.0 else -1.0
                w_turn = sgn * clamp(max(self.min_turn_w, abs(self.k_w * alpha)), 0.0, self.w_max)
                return 0.0, w_turn, False
            elif self.sg_state == 'POST_TURN_PAUSE':
                self.sg_timer += dt
                if self.sg_timer < self.turn_pause_s:
                    return 0.0, 0.0, False
                if abs(alpha) <= self.turn_enter_rad:
                    self.e_int = 0.0
                    self.cte_int = 0.0
                    self.prev_e = None
                    self.d_filt = 0.0
                    self.sg_state = 'DRIVE'
                else:
                    self.sg_state = 'TURN'
                    self.sg_step_t = 0.0
                    self.sg_step_pause = False
                    return 0.0, 0.0, False

        # Cross-Track Error (CTE): menarik robot agar selalu tepat di garis tengah jalur/gerbang
        cte = self.cross_track_error(x, y)
        self.last_cte = cte
        if abs(alpha) < math.radians(55):
            self.cte_int = clamp(self.cte_int + cte * dt, -0.40, 0.40)
            cte_angle = -clamp(self.k_cte * cte + self.ki_cte * self.cte_int, -0.50, 0.50)
        else:
            # Saat berbelok tajam, reset integral CTE agar tidak melawan manuver balik arah
            self.cte_int *= 0.8
            cte_angle = 0.0

        err = wrap(alpha + cte_angle)

        # PID komponen D (dengan low-pass filter agar bebas lonjakan noise kamera)
        if self.prev_e is None:
            raw_d = 0.0
        else:
            raw_d = clamp(wrap(err - self.prev_e) / dt, -4.0, 4.0)
        self.prev_e = err
        self.d_filt = 0.60 * self.d_filt + 0.40 * raw_d

        # PID komponen I (anti-windup aktif hanya saat sudah cukup lurus)
        if abs(err) < math.radians(35):
            self.e_int = clamp(self.e_int + err * dt, -0.35, 0.35)
        else:
            self.e_int *= 0.85

        v_cmd = self.v_max
        for c in self.gate_centers:
            if math.hypot(c[0] - x, c[1] - y) < self.gate_slow_radius:
                v_cmd = min(v_cmd, self.v_gate)
                break
        # Melambat secara halus mendekati akhir jalur (saat stop-go jaga v agar tetap cukup kuat bergerak)
        v_floor = min(self.v_max, 0.075) if self.stop_go_turns else 0.06
        v_cmd = min(v_cmd, max(v_floor, 0.85 * remaining))

        # Kecepatan linear kontinu berbasis kurvatur (menghasilkan lengkungan mulus)
        cos_half = math.cos(clamp(alpha, -math.pi, math.pi) * 0.5)
        heading_factor = cos_half * cos_half
        v = v_cmd * max(0.12, heading_factor)
        if abs(alpha) > math.radians(115):
            v = min(v, 0.04)

        w_raw = self.k_w * err + self.ki_w * self.e_int + self.kd_w * self.d_filt
        w_lim = min(self.w_max, 0.58) if (self.stop_go_turns and self.drive_step_s > 0.0) else self.w_max
        w = clamp(w_raw, -w_lim, w_lim)
        # Anti-windup tambahan bila aktuator jenuh
        if abs(w_raw) >= w_lim and (err * w_raw) > 0.0:
            self.e_int *= 0.90
        return v, w, False


# ----------------------------------------------------------------------
#  Image helper tanpa cv_bridge
# ----------------------------------------------------------------------
def imgmsg_to_bgr(msg) -> np.ndarray:
    """sensor_msgs/Image (rgb8/bgr8/mono8/rgba8) -> ndarray BGR uint8."""
    import cv2
    h, w = int(msg.height), int(msg.width)
    enc = msg.encoding.lower()
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ('rgb8', 'bgr8'):
        img = buf.reshape(h, int(msg.step), )[:, :w * 3].reshape(h, w, 3)
        return img[:, :, ::-1].copy() if enc == 'rgb8' else img.copy()
    if enc in ('rgba8', 'bgra8'):
        img = buf.reshape(h, int(msg.step))[:, :w * 4].reshape(h, w, 4)
        code = cv2.COLOR_RGBA2BGR if enc == 'rgba8' else cv2.COLOR_BGRA2BGR
        return cv2.cvtColor(img, code)
    if enc in ('mono8', '8uc1'):
        img = buf.reshape(h, int(msg.step))[:, :w]
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    raise ValueError(f'encoding gambar tidak didukung: {msg.encoding}')


def bgr_to_imgmsg(img: np.ndarray, header=None):
    from sensor_msgs.msg import Image
    msg = Image()
    if header is not None:
        msg.header = header
    msg.height, msg.width = int(img.shape[0]), int(img.shape[1])
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = np.ascontiguousarray(img).tobytes()
    return msg


def bgr_to_compressed(img: np.ndarray, header=None, quality: int = 90):
    import cv2
    from sensor_msgs.msg import CompressedImage
    msg = CompressedImage()
    if header is not None:
        msg.header = header
    msg.format = 'jpeg'
    _, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    msg.data = buf.tobytes()
    return msg


def msg_to_bgr(msg) -> np.ndarray:
    """Konversi Image maupun CompressedImage ke ndarray BGR uint8."""
    if hasattr(msg, 'format') and not hasattr(msg, 'encoding'):
        import cv2
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if img is None:
            raise ValueError('gagal decode CompressedImage')
        return img
    return imgmsg_to_bgr(msg)


def subscribe_overhead_image(node, topic: str, callback, use_compressed: bool, qos):
    """Langganan gambar overhead (otomatis pilih CompressedImage JPEG saat use_compressed=True)."""
    if use_compressed:
        from sensor_msgs.msg import CompressedImage
        return node.create_subscription(CompressedImage, f'{topic}/compressed', callback, qos)
    from sensor_msgs.msg import Image
    return node.create_subscription(Image, topic, callback, qos)


# ----------------------------------------------------------------------
#  ArUco kompatibel OpenCV 4.6 (Ubuntu 24.04 / Jazzy) dan >= 4.7
# ----------------------------------------------------------------------
class ArucoCompat:
    def __init__(self, dict_name: str, relaxed: bool = False):
        import cv2
        self.cv2 = cv2
        aruco = cv2.aruco
        dict_id = getattr(aruco, dict_name)
        if hasattr(aruco, 'getPredefinedDictionary'):
            self.dictionary = aruco.getPredefinedDictionary(dict_id)
        else:
            self.dictionary = aruco.Dictionary_get(dict_id)
        if hasattr(aruco, 'DetectorParameters_create'):
            self.params = aruco.DetectorParameters_create()
        else:
            self.params = aruco.DetectorParameters()
        self.params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        if relaxed:
            for attr, val in (
                ('minMarkerPerimeterRate', 0.005),
                ('polygonalApproxAccuracyRate', 0.08),
                ('perspectiveRemoveIgnoredMarginPerCell', 0.25),
                ('errorCorrectionRate', 1.0),
            ):
                if hasattr(self.params, attr):
                    setattr(self.params, attr, val)
        self.detector = None
        if hasattr(aruco, 'ArucoDetector'):
            self.detector = aruco.ArucoDetector(self.dictionary, self.params)

    def detect(self, gray: np.ndarray):
        try:
            gray = np.ascontiguousarray(gray)
            aruco = self.cv2.aruco
            if self.detector is not None:
                corners, ids, _ = self.detector.detectMarkers(gray)
            else:
                corners, ids, _ = aruco.detectMarkers(gray, self.dictionary,
                                                      parameters=self.params)
            return corners, ids
        except Exception:
            return (), None

    def draw(self, img, corners, ids):
        self.cv2.aruco.drawDetectedMarkers(img, corners, ids)


# ----------------------------------------------------------------------
#  Perencana A* pada grid (untuk rute dinamis ke objek)
# ----------------------------------------------------------------------
class GridPlanner:
    """Occupancy grid 5 cm: dinding, rintangan bola dan objek ditambahkan per perencanaan."""

    def __init__(self, course: Course, res: float = None, wall_margin: float = None,
                 include_static_gates: bool = False):
        self.c = course
        if res is None:
            res = 0.025 if course.size <= 2.5 else 0.05
        if wall_margin is None:
            wall_margin = 0.13 if course.size <= 2.5 else 0.20
        self.res = res
        self.n = int(round(course.size / res)) + 1
        xs = np.arange(self.n) * res
        self.X, self.Y = np.meshgrid(xs, xs)          # X[j, i] = x kolom i, Y[j, i] = y baris j
        self.include_static_gates = include_static_gates
        self.default_wall_margin = wall_margin
        self.base = self._build_base(wall_margin, None)

    def _build_base(self, wall_margin: float, arena_bounds):
        c = self.c
        if arena_bounds is not None and len(arena_bounds) == 4:
            min_x, max_x, min_y, max_y = [float(v) for v in arena_bounds]
            base = (self.X < min_x) | (self.X > max_x) | (self.Y < min_y) | (self.Y > max_y)
        else:
            base = (self.X < wall_margin) | (self.X > c.size - wall_margin) | \
                   (self.Y < wall_margin) | (self.Y > c.size - wall_margin)
        if self.include_static_gates:
            infl = c.ball_radius + c.robot_half_width + 0.05
            for g in c.gates:
                for key in ('red', 'green'):
                    bx, by = g[key]
                    base |= (self.X - bx) ** 2 + (self.Y - by) ** 2 <= infl ** 2
        return base

    def set_arena_bounds(self, arena_bounds) -> None:
        self.base = self._build_base(self.default_wall_margin, arena_bounds)

    def rect_mask(self, cx, cy, yaw, hx, hy):
        dx, dy = self.X - cx, self.Y - cy
        co, si = math.cos(yaw), math.sin(yaw)
        lx = dx * co + dy * si
        ly = -dx * si + dy * co
        return (np.abs(lx) <= hx) & (np.abs(ly) <= hy)

    def circle_mask(self, cx, cy, r):
        return (self.X - cx) ** 2 + (self.Y - cy) ** 2 <= r ** 2

    def free(self, p, circles=(), rects=()) -> bool:
        """True bila titik p bebas rintangan (dinding, bola gerbang, objek yang sudah diinflasi)."""
        if not (0.0 <= p[0] <= self.c.size and 0.0 <= p[1] <= self.c.size):
            return False
        if self.base[self.cell(p)]:
            return False
        for cx, cy, r in circles:
            if (p[0] - cx) ** 2 + (p[1] - cy) ** 2 <= r * r:
                return False
        for cx, cy, yaw, hx, hy in rects:
            dx, dy = p[0] - cx, p[1] - cy
            co, si = math.cos(yaw), math.sin(yaw)
            if abs(dx * co + dy * si) <= hx and abs(-dx * si + dy * co) <= hy:
                return False
        return True

    def cell(self, p):
        i = int(round(p[0] / self.res))
        j = int(round(p[1] / self.res))
        return (min(max(j, 0), self.n - 1), min(max(i, 0), self.n - 1))

    def point(self, c):
        return np.array([c[1] * self.res, c[0] * self.res])

    @staticmethod
    def _los(occ, a, b) -> bool:
        (j0, i0), (j1, i1) = a, b
        steps = max(abs(j1 - j0), abs(i1 - i0), 1)
        for k in range(steps + 1):
            t = k / steps
            j = int(round(j0 + (j1 - j0) * t))
            i = int(round(i0 + (i1 - i0) * t))
            if occ[j, i]:
                return False
        return True

    def _nearest_free(self, occ, c, max_r):
        if not occ[c]:
            return c
        for r in range(1, max_r + 1):
            best = None
            for dj in range(-r, r + 1):
                for di in range(-r, r + 1):
                    if max(abs(dj), abs(di)) != r:
                        continue
                    j, i = c[0] + dj, c[1] + di
                    if 0 <= j < self.n and 0 <= i < self.n and not occ[j, i]:
                        d = dj * dj + di * di
                        if best is None or d < best[0]:
                            best = (d, (j, i))
            if best:
                return best[1]
        return None

    def plan(self, start, goal, circles=(), rects=()):
        """circles: [(cx,cy,r)], rects: [(cx,cy,yaw,hx,hy)] sudah termasuk inflasi robot.
        Return ndarray (N,2) halus, atau None bila tak ada rute."""
        import heapq
        occ = self.base.copy()
        for cx, cy, r in circles:
            occ |= self.circle_mask(cx, cy, r)
        for cx, cy, yaw, hx, hy in rects:
            occ |= self.rect_mask(cx, cy, yaw, hx, hy)
        s = self._nearest_free(occ, self.cell(start), 8)
        g = self.cell(goal)
        if occ[g]:
            g = self._nearest_free(occ, g, 3 if self.c.size <= 2.5 else 1)
        if s is None or g is None:
            return None
        n = self.n
        dist = np.full((n, n), np.inf)
        prev = {}
        dist[s] = 0.0
        heap = [(0.0, s)]
        nbrs = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
        found = False
        while heap:
            f, u = heapq.heappop(heap)
            if u == g:
                found = True
                break
            gu = dist[u]
            if f - math.hypot(u[0] - g[0], u[1] - g[1]) > gu + 1e-9:
                continue
            for dj, di, w in nbrs:
                j, i = u[0] + dj, u[1] + di
                if j < 0 or i < 0 or j >= n or i >= n or occ[j, i]:
                    continue
                if dj and di and (occ[u[0] + dj, u[1]] or occ[u[0], u[1] + di]):
                    continue
                nd = gu + w
                if nd < dist[j, i]:
                    dist[j, i] = nd
                    prev[(j, i)] = u
                    heapq.heappush(heap, (nd + math.hypot(j - g[0], i - g[1]), (j, i)))
        if not found:
            return None
        cells = [g]
        while cells[-1] != s:
            cells.append(prev[cells[-1]])
        cells.reverse()
        # string-pulling dengan line-of-sight
        keep = [cells[0]]
        i = 0
        while i < len(cells) - 1:
            j = len(cells) - 1
            while j > i + 1 and not self._los(occ, cells[i], cells[j]):
                j -= 1
            keep.append(cells[j])
            i = j
        pts = np.array([self.point(c) for c in keep])
        pts[0] = np.asarray(start, dtype=float)
        pts[-1] = np.asarray(goal, dtype=float)
        if len(pts) < 2:
            pts = np.vstack([pts, pts])
        smooth = resample(chaikin(pts, 2), 0.04)
        ok = all(not occ[self.cell(p)] for p in smooth[1:-1])
        return smooth if ok else resample(pts, 0.04)
