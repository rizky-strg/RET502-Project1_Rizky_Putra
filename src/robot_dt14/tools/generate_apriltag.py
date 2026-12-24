#!/usr/bin/env python3
"""Generate printable AprilTag tag36h11 PNGs and simple textured Collada planes."""

from pathlib import Path
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
TEXTURES = ROOT / 'textures'
MESHES = ROOT / 'meshes' / 'markers'
TEXTURES.mkdir(parents=True, exist_ok=True)
MESHES.mkdir(parents=True, exist_ok=True)

DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
IDS = [0, 1, 2, 3, 10]

DAE_TEMPLATE = '''<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>
    <unit name="meter" meter="1"/>
    <up_axis>Z_UP</up_axis>
  </asset>
  <library_images>
    <image id="marker-image"><init_from>../../textures/apriltag_{marker_id}.png</init_from></image>
  </library_images>
  <library_effects>
    <effect id="marker-effect">
      <profile_COMMON>
        <newparam sid="marker-surface"><surface type="2D"><init_from>marker-image</init_from></surface></newparam>
        <newparam sid="marker-sampler"><sampler2D><source>marker-surface</source></sampler2D></newparam>
        <technique sid="common">
          <lambert>
            <emission><texture texture="marker-sampler" texcoord="UVMap"/></emission>
            <diffuse><texture texture="marker-sampler" texcoord="UVMap"/></diffuse>
          </lambert>
        </technique>
      </profile_COMMON>
    </effect>
  </library_effects>
  <library_materials>
    <material id="marker-material" name="marker-material"><instance_effect url="#marker-effect"/></material>
  </library_materials>
  <library_geometries>
    <geometry id="marker-geometry" name="marker-plane">
      <mesh>
        <source id="positions">
          <float_array id="positions-array" count="12">-0.5 -0.5 0  0.5 -0.5 0  0.5 0.5 0  -0.5 0.5 0</float_array>
          <technique_common><accessor source="#positions-array" count="4" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common>
        </source>
        <source id="normals">
          <float_array id="normals-array" count="3">0 0 1</float_array>
          <technique_common><accessor source="#normals-array" count="1" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common>
        </source>
        <source id="uvs">
          <float_array id="uvs-array" count="8">0 0  1 0  1 1  0 1</float_array>
          <technique_common><accessor source="#uvs-array" count="4" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common>
        </source>
        <vertices id="vertices"><input semantic="POSITION" source="#positions"/></vertices>
        <triangles count="2" material="marker-material-symbol">
          <input semantic="VERTEX" source="#vertices" offset="0"/>
          <input semantic="NORMAL" source="#normals" offset="1"/>
          <input semantic="TEXCOORD" source="#uvs" offset="2" set="0"/>
          <p>0 0 0  1 0 1  2 0 2  0 0 0  2 0 2  3 0 3</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="Scene" name="Scene">
      <node id="marker-node" name="marker-node">
        <instance_geometry url="#marker-geometry">
          <bind_material><technique_common><instance_material symbol="marker-material-symbol" target="#marker-material"><bind_vertex_input semantic="UVMap" input_semantic="TEXCOORD" input_set="0"/></instance_material></technique_common></bind_material>
        </instance_geometry>
      </node>
    </visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#Scene"/></scene>
</COLLADA>
'''

for marker_id in IDS:
    marker = cv2.aruco.generateImageMarker(DICTIONARY, marker_id, 800)
    printable = np.full((1000, 1000), 255, dtype=np.uint8)
    printable[100:900, 100:900] = marker
    cv2.imwrite(str(TEXTURES / f'apriltag_{marker_id}.png'), printable)
    (MESHES / f'apriltag_{marker_id}.dae').write_text(
        DAE_TEMPLATE.format(marker_id=marker_id),
        encoding='utf-8',
    )

print(f'Generated markers in {TEXTURES} and {MESHES}')
