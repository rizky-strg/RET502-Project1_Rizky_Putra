#!/usr/bin/env python3
"""Generator world Gazebo (SDF 1.8) dari config/course.yaml.

Dipanggil otomatis oleh launch file, atau manual:
    python3 generate_world.py [course.yaml] [out.sdf]

Isi world: lantai + dinding + grid A-E/1-5, 10 pasang bola merah-hijau (collision),
objek 11 biru & 12 hijau (persegi panjang), objek 13 biru bulat (start/finish), kamera overhead.
Objek 11-13 bisa digeser saat simulasi. TIDAK ada garis lintasan dan tidak ada ArUco di lapangan.
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
from course_lib import Course  # noqa: E402

COLORS = {
    'red': (0.90, 0.05, 0.05),
    'green': (0.05, 0.70, 0.10),
    'box_green': (0.10, 0.80, 0.20),
    'box_blue': (0.05, 0.20, 0.95),
}


def _mat(rgb, emissive=0.0):
    r, g, b = rgb
    return (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            f'<specular>0.05 0.05 0.05 1</specular>'
            f'<emissive>{r * emissive} {g * emissive} {b * emissive} 1</emissive></material>')


def _static_visual_model(name, x, y, z, yaw, size, rgb, collision=False):
    sx, sy, sz = size
    col = (f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
           if collision else '')
    return f'''
    <model name="{name}"><static>true</static><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose>
      <link name="link">{col}
        <visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>{_mat(rgb)}</visual>
      </link></model>'''


def _movable_model(name, x, y, z, yaw, geometry, rgb):
    """Objek yang boleh digeser dengan tool Translate di Gazebo: non-static, tanpa gravitasi, berhenti saat dilepas."""
    return f'''
    <model name="{name}"><static>false</static><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose>
      <link name="link"><gravity>false</gravity>
        <velocity_decay><linear>100.0</linear><angular>100.0</angular></velocity_decay>
        <inertial><mass>20.0</mass><inertia><ixx>0.5</ixx><iyy>0.5</iyy><izz>0.5</izz></inertia></inertial>
        <visual name="v"><geometry>{geometry}</geometry>{_mat(rgb)}</visual>
      </link></model>'''


def generate(course_yaml: str = None, out_path: str = None, pkg_share: str = None) -> str:
    c = Course(course_yaml)
    pkg_share = pkg_share or os.path.normpath(os.path.join(HERE, '..'))
    out_path = out_path or '/tmp/coast_guard_sim/coast_guard_field.sdf'

    size = c.size
    half = size / 2.0
    parts = []

    # ---- lantai (visual saja; collision memakai ground plane) ----
    fr = c.floor_rgba
    parts.append(_static_visual_model('field_floor', 0, 0, 0.0015, 0, (size, size, 0.003), fr[:3]))

    # ---- dinding (Sesuai Tema Lapangan: Coastal Navy + Golden Sand Cap & Safety Corners) ----
    t, h = c.wall_t, c.wall_h
    wall_rgb = c.wall_rgba[:3]
    wall_cap_rgb = c.wall_cap_rgba[:3]
    corner_rgb = c.corner_rgba[:3]
    off = half + t / 2.0
    # Dinding utama dengan collision
    parts.append(_static_visual_model('wall_n', 0, off, h / 2, 0, (size + 2 * t, t, h), wall_rgb, True))
    parts.append(_static_visual_model('wall_s', 0, -off, h / 2, 0, (size + 2 * t, t, h), wall_rgb, True))
    parts.append(_static_visual_model('wall_e', off, 0, h / 2, 0, (t, size, h), wall_rgb, True))
    parts.append(_static_visual_model('wall_w', -off, 0, h / 2, 0, (t, size, h), wall_rgb, True))
    # List atas dinding navy
    parts.append(_static_visual_model('cap_n', 0, off, h + 0.005, 0, (size + 2 * t, t + 0.01, 0.01), wall_cap_rgb, False))
    parts.append(_static_visual_model('cap_s', 0, -off, h + 0.005, 0, (size + 2 * t, t + 0.01, 0.01), wall_cap_rgb, False))
    parts.append(_static_visual_model('cap_e', off, 0, h + 0.005, 0, (t + 0.01, size, 0.01), wall_cap_rgb, False))
    parts.append(_static_visual_model('cap_w', -off, 0, h + 0.005, 0, (t + 0.01, size, 0.01), wall_cap_rgb, False))
    # 4 Tiang sudut keselamatan
    for sx, sy in ((-off, -off), (-off, off), (off, -off), (off, off)):
        parts.append(_static_visual_model(f'corner_{int(sx*10)}_{int(sy*10)}', sx, sy, (h + 0.04) / 2, 0,
                                          (t * 1.6, t * 1.6, h + 0.04), corner_rgb, False))

    # ---- grid (A..E x 1..5) ----
    gr = c.grid_rgba[:3]
    for i in range(1, c.grid_cells):
        pos = -half + i * size / c.grid_cells
        parts.append(_static_visual_model(f'grid_x{i}', pos, 0, 0.0036, 0, (0.012, size, 0.001), gr))
        parts.append(_static_visual_model(f'grid_y{i}', 0, pos, 0.0036, 0, (size, 0.012, 0.001), gr))

    # ---- objek 11 (biru) & 12 (hijau): persegi panjang, bisa digeser ----
    for name, b in c.boxes.items():
        bx, by = c.map_to_world(*b['center'])
        rgb = COLORS['box_green'] if b['color'] == 'green' else COLORS['box_blue']
        sx, sy = float(b['size'][0]), float(b['size'][1])
        h = b['height']
        geom = f'<box><size>{sx} {sy} {h}</size></box>'
        parts.append(_movable_model(f'objek{b["number"]}_{b["color"]}', bx, by, h / 2, b['yaw'], geom, rgb))

    # ---- objek 13: 3 BOLA BIRU berjajar = start & finish (satu model, digeser/diputar sebagai satu kesatuan) ----
    fx, fy = c.map_to_world(*c.finish_center)
    r, hgt, sp = c.finish_radius, c.finish_height, c.finish_spacing
    vis = ''.join(
        f'<visual name="bola{k}"><pose>0 {off} 0 0 0 0</pose><geometry><cylinder><radius>{r}</radius>'
        f'<length>{hgt}</length></cylinder></geometry>{_mat(COLORS["box_blue"])}</visual>'
        for k, off in enumerate((-sp, 0.0, sp), start=1))
    parts.append(f'''
    <model name="objek{c.finish_number}_finish_3_bola_biru"><static>false</static>
      <pose>{fx:.4f} {fy:.4f} {hgt / 2:.4f} 0 0 {c.finish_yaw - math.pi / 2:.5f}</pose>
      <link name="link"><gravity>false</gravity>
        <velocity_decay><linear>100.0</linear><angular>100.0</angular></velocity_decay>
        <inertial><mass>20.0</mass><inertia><ixx>0.5</ixx><iyy>0.5</iyy><izz>0.5</izz></inertia></inertial>
        {vis}
      </link></model>''')

    # ---- 10 pasang bola (movable dengan tool Translate/Rotate di Gazebo) ----
    r = c.ball_radius
    for g in c.gates:
        for color, key in (('red', 'red'), ('green', 'green')):
            px, py = c.map_to_world(*g[key])
            rgb = COLORS[color]
            parts.append(f'''
    <model name="gate{g["index"]:02d}_{color}"><static>false</static><pose>{px:.4f} {py:.4f} {r} 0 0 0</pose>
      <link name="link"><gravity>false</gravity>
        <velocity_decay><linear>100.0</linear><angular>100.0</angular></velocity_decay>
        <inertial><mass>20.0</mass><inertia><ixx>0.5</ixx><iyy>0.5</iyy><izz>0.5</izz></inertia></inertial>
        <collision name="c"><geometry><sphere><radius>{r}</radius></sphere></geometry>
          <surface><friction><ode><mu>100.0</mu><mu2>100.0</mu2><slip1>0.0</slip1><slip2>0.0</slip2></ode></friction></surface>
        </collision>
        <visual name="v"><geometry><sphere><radius>{r}</radius></sphere></geometry>{_mat(rgb, 0.25)}</visual>
      </link></model>''')

    # ---- kamera overhead ----
    cam = f'''
    <model name="overhead_camera"><static>true</static>
      <pose>0 0 {c.cam_height:.4f} 0 1.5708 1.5708</pose>
      <link name="link">
        <sensor name="camera_sensor" type="camera">
          <camera>
            <horizontal_fov>{c.cam_fov}</horizontal_fov>
            <image><width>{c.cam_w}</width><height>{c.cam_h}</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>{c.cam_height * 2:.1f}</far></clip>
          </camera>
          <always_on>true</always_on>
          <update_rate>{c.cam_rate}</update_rate>
          <topic>overhead_camera/image_raw</topic>
        </sensor>
      </link></model>'''

    out_rgb = f"{c.outside_rgba[0]:.2f} {c.outside_rgba[1]:.2f} {c.outside_rgba[2]:.2f}"

    sdf = f'''<?xml version="1.0" ?>
<!-- DIHASILKAN OTOMATIS oleh tools/generate_world.py dari config/course.yaml. Jangan edit manual. -->
<sdf version="1.8">
  <world name="coast_guard_world">
    <physics name="default_physics" type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <scene>
      <ambient>0.72 0.74 0.78 1</ambient>
      <background>0.88 0.90 0.94 1</background>
      <shadows>false</shadows>
    </scene>

    <light type="directional" name="sun">
      <pose>0 0 12 0 0 0</pose>
      <direction>-0.1 0.15 -1</direction>
      <diffuse>0.92 0.92 0.92 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <cast_shadows>false</cast_shadows>
    </light>

    <model name="ground_plane"><static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>{out_rgb} 1</ambient><diffuse>{out_rgb} 1</diffuse><specular>0.08 0.08 0.08 1</specular></material></visual>
      </link></model>
{''.join(parts)}
{cam}
  </world>
</sdf>
'''
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, 'w', encoding='utf-8') as stream:
        stream.write(sdf)
    return out_path


if __name__ == '__main__':
    yaml_arg = sys.argv[1] if len(sys.argv) > 1 else None
    out_arg = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, '..', 'worlds', 'coast_guard_field.sdf')
    print('world ditulis ke', generate(yaml_arg, out_arg))
