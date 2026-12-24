#!/usr/bin/env python3
"""Buat tekstur ArUco (PNG) untuk marker di atas robot. Jalankan ulang jika ID/dictionary diubah."""
import os

import cv2
import numpy as np
import yaml

here = os.path.dirname(os.path.abspath(__file__))
pkg = os.path.normpath(os.path.join(here, '..'))
cfg = yaml.safe_load(open(os.path.join(pkg, 'config', 'course.yaml'), encoding='utf-8'))

dict_id = getattr(cv2.aruco, cfg['aruco']['dictionary'])
dictionary = cv2.aruco.getPredefinedDictionary(dict_id)
CELL = 60          # piksel per sel
CELLS = 6          # 4x4 bit + 1 sel border hitam tiap sisi


def make(marker_id: int, border_px: int, out_name: str) -> None:
    if hasattr(cv2.aruco, 'drawMarker'):
        marker = cv2.aruco.drawMarker(dictionary, marker_id, CELL * CELLS)
    else:
        marker = cv2.aruco.generateImageMarker(dictionary, marker_id, CELL * CELLS)
    canvas = np.full((marker.shape[0] + 2 * border_px,) * 2, 255, np.uint8)
    canvas[border_px:border_px + marker.shape[0], border_px:border_px + marker.shape[1]] = marker
    path = os.path.join(pkg, 'textures', out_name)
    cv2.imwrite(path, canvas)
    print('tulis', path, canvas.shape)


make(int(cfg['robot']['marker_id']), CELL // 2, 'aruco_robot.png')      # quiet zone 0.5 sel (badan robot putih)
