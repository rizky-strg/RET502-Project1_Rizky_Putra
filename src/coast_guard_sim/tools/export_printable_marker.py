#!/usr/bin/env python3
"""Membuat file marker ArUco siap cetak untuk ditempel di atas robot DT-14 fisik.

Menghasilkan:
  src/coast_guard_sim/textures/aruco_robot_printable.png
yang dilengkapi tanda panah arah DEPAN (+X) agar orientasi yaw tepat (offset 0 deg).
"""

import os
import cv2
import numpy as np
import yaml

here = os.path.dirname(os.path.abspath(__file__))
pkg = os.path.normpath(os.path.join(here, '..'))
cfg = yaml.safe_load(open(os.path.join(pkg, 'config', 'course.yaml'), encoding='utf-8'))

dict_id = getattr(cv2.aruco, cfg['aruco']['dictionary'])
if hasattr(cv2.aruco, 'getPredefinedDictionary'):
    dictionary = cv2.aruco.getPredefinedDictionary(dict_id)
else:
    dictionary = cv2.aruco.Dictionary_get(dict_id)

marker_id = int(cfg['robot']['marker_id'])
size_px = 600
if hasattr(cv2.aruco, 'generateImageMarker'):
    marker = cv2.aruco.generateImageMarker(dictionary, marker_id, size_px)
else:
    marker = cv2.aruco.drawMarker(dictionary, marker_id, size_px)

border = 110
canvas = np.full((size_px + 2 * border, size_px + 2 * border, 3), 255, dtype=np.uint8)
marker_bgr = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
canvas[border:border + size_px, border:border + size_px] = marker_bgr

# Border tipis untuk panduan gunting (ukuran kotak ~9x9 cm + quiet zone)
cv2.rectangle(canvas, (10, 10), (canvas.shape[1] - 11, canvas.shape[0] - 11), (180, 180, 180), 2)

# Panah & label DEPAN (+X) di sisi atas
mid_x = canvas.shape[1] // 2
cv2.arrowedLine(canvas, (mid_x, border - 20), (mid_x, 30), (0, 0, 220), 6, tipLength=0.35)
cv2.putText(canvas, f'DEPAN ROBOT (+X) | ID {marker_id}', (mid_x - 210, 72),
            cv2.FONT_HERSHEY_DUPLEX, 0.8, (0, 0, 220), 2, cv2.LINE_AA)
cv2.putText(canvas, f'Cetak ukuran total ~10x10 cm (kotak hitam ~{cfg["robot"]["marker_size_m"]*100:.0f}x{cfg["robot"]["marker_size_m"]*100:.0f} cm)',
            (45, canvas.shape[0] - 35), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (40, 40, 40), 2, cv2.LINE_AA)

out_path = os.path.join(pkg, 'textures', 'aruco_robot_printable.png')
cv2.imwrite(out_path, canvas)
print('Marker siap cetak ditulis ke:', out_path)
