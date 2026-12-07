#!/usr/bin/env python3
"""SLAM 지도(.pgm + .yaml) → Gazebo 월드(.sdf)   (12-07, 디지털 트윈 1단계)

실물에서 그린 지도의 벽을 Gazebo 상자로 세워서, 같은 방을 시뮬에서 다시 돌리기 위한 도구.
나중에 "탐색 끝 → 지도 저장 → 이 스크립트" 로 자동화할 예정.

    python3 tools/sim/map2world.py logs/maps/room_20261108_2258.yaml            → sim/worlds/room_20261108_2258.sdf
    python3 tools/sim/map2world.py <지도.yaml> -o <출력.sdf> --unknown free --height 0.5
    python3 tools/sim/map2world.py <지도.yaml> --room <room.json>   → 가구·발닦개도 세움 (12-07, json = tools/sim/room_from_logs.py)

가구는 "LiDAR 에 보이는 것 / 안 보이는 것" 을 실물과 같게 만드는 게 목적 (Gazebo LiDAR 높이 ~0.17 m):
  침대 = 다리 기둥 6 개 (보임) + 바닥에서 뜬 프레임 상자 (frame_low~top, 안 보임 = 실물의 위험 그대로)
  의자 = 가운데 기둥 (보임) + 바닥에 낮게 깔린 별모양 다리 5 개 (안 보임, 11-11 실물이 뚫고 간 것) + 좌판
  바닥형 (발닦개 …) = 1 cm 납작 판 (안 보임, 카메라만 봄)

좌표: 월드 좌표 = 지도(map) 좌표. 지도 원점 (0, 0) = SLAM 을 시작한 로봇 자리 = 빈칸 → 로봇은 (0, 0) 에 놓으면 됨.
칸 해석 (map_server trinary 와 같음): 어두움(≥ occupied_thresh) = 벽, 밝음(≤ free_thresh) = 빈칸, 그 사이(회색) = 모름.
모름: 기본 'wall' = 막힌 것으로 봄 (지도 밖·벽 뒤는 대부분 실제로 막혀 있음. 벽 줄의 작은 틈으로 로봇이 빠져나가지 않게).
       'free' 면 모름은 비워 둠. 어느 쪽이든 지도 바깥 둘레에는 울타리를 침.
"""
import argparse
import json
import math
import os
import re

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
SEAM = 0.004   # m. 12-07 첫 판: 1칸 높이 띠 상자가 맞닿은 이음매로 Gazebo LiDAR 가 새서, 꽉 찬 '모름' 덩어리 안이 체크무늬로 그려짐
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))


def read_map(yaml_path):
    txt = open(yaml_path, encoding="utf-8").read()
    get = lambda k: re.search(rf"^{k}:\s*(.+)$", txt, re.M).group(1).strip()
    image = get("image")
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(yaml_path), image)
    res = float(get("resolution"))
    origin = [float(v) for v in re.findall(r"-?[\d.]+", get("origin"))][:2]
    occ_t, free_t = float(get("occupied_thresh")), float(get("free_thresh"))
    negate = int(get("negate"))
    px = np.asarray(Image.open(image).convert("L"), dtype=np.float32)
    p = px / 255.0 if negate else (255.0 - px) / 255.0         # p = 막혀 있을 확률 (어두울수록 큼)
    grid = np.full(p.shape, -1, np.int8)                       # -1 모름
    grid[p >= occ_t] = 100                                      # 벽
    grid[p <= free_t] = 0                                       # 빈칸
    return np.flipud(grid), res, origin                         # 그림은 위가 row 0 → 지도는 아래가 row 0


def drop_specks(solid, min_cells):
    """붙어 있는 막힌 칸이 min_cells 개 미만인 덩어리 = 잡음 → 지움 (8방향)"""
    if min_cells <= 1:
        return solid
    h, w = solid.shape
    seen = np.zeros_like(solid)
    out = solid.copy()
    for r0, c0 in zip(*np.nonzero(solid)):
        if seen[r0, c0]:
            continue
        cells, q = [], [(r0, c0)]
        seen[r0, c0] = True
        while q:
            r, c = q.pop()
            cells.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    r2, c2 = r + dr, c + dc
                    if 0 <= r2 < h and 0 <= c2 < w and solid[r2, c2] and not seen[r2, c2]:
                        seen[r2, c2] = True
                        q.append((r2, c2))
        if len(cells) < min_cells:
            for r, c in cells:
                out[r, c] = False
    return out


def to_boxes(solid):
    """막힌 칸들 → 직사각형 몇 개로 합치기: 가로로 이어진 줄 → 바로 위 줄과 같은 폭이면 세로로 늘림"""
    h, w = solid.shape
    boxes, open_runs = [], {}                                   # (c0, c1) → [r0, r1] (아직 자라는 상자)
    for r in range(h + 1):
        runs = set()
        if r < h:
            c = 0
            while c < w:
                if solid[r, c]:
                    c1 = c
                    while c1 + 1 < w and solid[r, c1 + 1]:
                        c1 += 1
                    runs.add((c, c1))
                    c = c1 + 1
                else:
                    c += 1
        for k in list(open_runs):
            if k in runs:
                open_runs[k][1] = r                              # 같은 폭이 이어짐 → 위로 한 줄 늘림
                runs.discard(k)
            else:
                boxes.append((open_runs.pop(k)[0], r - 1, k[0], k[1]))   # 끝난 상자 (r0, r1, c0, c1)
        for k in runs:
            open_runs[k] = [r, r]
    return boxes


WORLD_HEAD = """<?xml version="1.0"?>
<!-- tools/sim/map2world.py 로 만든 월드 ({src}). 직접 고치지 말고 지도에서 다시 만들 것 -->
<sdf version="1.8">
  <world name="{name}">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.3 0.2 -0.9</direction></light>
    <model name="ground_plane"><static>true</static><link name="link">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
        <material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material></visual>
    </link></model>
    <model name="walls"><static>true</static><link name="link">
"""
WALLS_END = """    </link></model>
"""
WORLD_TAIL = """  </world>
</sdf>
"""


def _box(name, x, y, z, sx, sy, sz, yaw, rgb, collide=True):
    pose = f"<pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>"
    geo = f"<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>"
    mat = f"<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>"
    col = f'<collision name="{name}_c">{pose}{geo}</collision>' if collide else ""
    return f'      {col}<visual name="{name}_v">{pose}{geo}{mat}</visual>\n'


def _cyl(name, x, y, z, r, h, rgb):
    pose = f"<pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>"
    geo = f"<geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>"
    mat = f"<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>"
    return f'      <collision name="{name}_c">{pose}{geo}</collision><visual name="{name}_v">{pose}{geo}{mat}</visual>\n'


def rect_of(corners):
    """꼭짓점 4 개 (대충 직사각형) → 중심, 방향(긴 변), 길이, 폭"""
    c = np.asarray(corners, float)
    e = [c[(i + 1) % 4] - c[i] for i in range(4)]
    a, b = (np.linalg.norm(e[0]) + np.linalg.norm(e[2])) / 2, (np.linalg.norm(e[1]) + np.linalg.norm(e[3])) / 2
    long_e = (e[0] - e[2]) if a >= b else (e[1] - e[3])
    return c.mean(0), math.atan2(long_e[1], long_e[0]), max(a, b), min(a, b)


def room_models(room):
    """room.json (neri.room/1) → 정적 모델 SDF 문자열들 + 요약"""
    out, info = [], []
    for f in room.get("furniture", []):
        hg = f.get("height_guess", {})
        parts = []
        if f.get("shape") == "legged":                    # 침대
            (cx, cy), yaw, L, W = rect_of(f["corners"])
            low, top, d = hg.get("frame_low", 0.20), hg.get("top", 0.45), hg.get("leg_d", 0.06)
            cs, sn = math.cos(yaw), math.sin(yaw)
            for i, (u, v) in enumerate([(s1 * (L / 2 - 0.05), s2 * (W / 2 - 0.05)) for s1 in (-1, 0, 1) for s2 in (-1, 1)]):
                parts.append(_cyl(f"leg{i}", cx + u * cs - v * sn, cy + u * sn + v * cs, low / 2, d / 2, low, "0.45 0.30 0.20"))
            parts.append(_box("frame", cx, cy, (low + top) / 2, L, W, top - low, yaw, "0.75 0.55 0.45"))
            info.append(f"{f['id']}: {L:.2f}×{W:.2f} m, 다리 6, 프레임 {low:.2f}~{top:.2f} m")
        elif f.get("shape") == "round":                   # 의자
            cx, cy = f["center"]
            seat, d = hg.get("seat", 0.45), hg.get("col_d", 0.06)
            star = min(0.34, f.get("radius", 0.39) - 0.05)       # 별모양 다리 반지름 (줄자: 지름 68 cm)
            for k in range(5):
                t = 2 * math.pi * k / 5
                parts.append(_box(f"star{k}", cx + star / 2 * math.cos(t), cy + star / 2 * math.sin(t), 0.05, star, 0.04, 0.03, t, "0.15 0.15 0.15"))
            parts.append(_cyl("column", cx, cy, (0.065 + seat) / 2, d / 2, seat - 0.065, "0.25 0.25 0.25"))
            parts.append(_cyl("seat", cx, cy, seat + 0.025, 0.22, 0.05, "0.20 0.35 0.60"))
            info.append(f"{f['id']}: 별다리 반지름 {star:.2f} m (높이 ~5 cm), 기둥 {d * 100:.0f} cm, 좌판 {seat:.2f} m")
        if parts:
            out.append(f'    <model name="{f["id"]}"><static>true</static><link name="link">\n' + "".join(parts) + "    </link></model>\n")
    for hz in room.get("floor_hazards", []):              # 발닦개 등: 1 cm 판
        c = np.asarray(hz["corners_guess"], float)
        (cx, cy), yaw, L, W = rect_of(c)
        h = hz.get("height_guess", 0.01)
        out.append(f'    <model name="{hz["id"]}"><static>true</static><link name="link">\n'
                   + _box("mat", cx, cy, h / 2, L, W, h, yaw, "0.55 0.25 0.25") + "    </link></model>\n")
        info.append(f"{hz['id']}: {L:.2f}×{W:.2f} m 판, 두께 {h * 100:.0f} cm")
    return out, info


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("yaml", help="지도 .yaml (map_saver 형식)")
    ap.add_argument("-o", "--out", help="출력 .sdf (기본: sim/worlds/<지도 이름>.sdf)")
    ap.add_argument("--unknown", choices=("wall", "free"), default="wall", help="모르는 칸을 벽으로 볼지 (기본 wall)")
    ap.add_argument("--height", type=float, default=0.5, help="벽 높이 m (LiDAR 높이보다만 높으면 됨)")
    ap.add_argument("--min-speck", type=int, default=3, help="이보다 작은 벽 덩어리(칸 수)는 잡음으로 지움")
    ap.add_argument("--room", help="가구·발닦개 json (neri.room/1, tools/sim/room_from_logs.py) — 같은 지도 좌표여야 함")
    a = ap.parse_args()

    grid, res, (ox, oy) = read_map(a.yaml)
    h, w = grid.shape
    solid = grid == 100
    if a.unknown == "wall":
        solid |= grid == -1
    before = int(solid.sum())
    solid = drop_specks(solid, a.min_speck)
    after = int(solid.sum())
    # 지도 바깥 한 칸 둘레에 울타리 (빈칸이 지도 가장자리까지 닿아 있으면 로봇이 지도 밖으로 나가 버림 — 12-07 방 지도 위쪽)
    solid = np.pad(solid, 1, constant_values=True)
    ox, oy = ox - res, oy - res
    h, w = solid.shape
    r0, c0 = int((0 - oy) / res), int((0 - ox) / res)            # 지도 원점 (0, 0) = 로봇 시작 자리
    if 0 <= r0 < h and 0 <= c0 < w and solid[r0, c0]:
        print(f"경고: 지도 (0, 0) 칸이 막혀 있음 → 로봇을 다른 자리에 놓아야 함")
    boxes = to_boxes(solid)

    name = os.path.splitext(os.path.basename(a.yaml))[0]
    out = a.out or os.path.join(REPO, "sim", "worlds", name + ".sdf")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    z = a.height / 2
    parts = [WORLD_HEAD.format(src=os.path.basename(a.yaml), name=name)]
    for i, (ra, rb, ca, cb) in enumerate(boxes):
        sx, sy = (cb - ca + 1) * res + SEAM, (rb - ra + 1) * res + SEAM   # 12-07: 이웃 상자와 살짝 겹치게 (이음매로 LiDAR 가 새던 것)
        cx, cy = ox + (ca + cb + 1) / 2 * res, oy + (ra + rb + 1) / 2 * res
        geo = f"<geometry><box><size>{sx:.3f} {sy:.3f} {a.height:.3f}</size></box></geometry>"
        parts.append(f'      <collision name="c{i}"><pose>{cx:.3f} {cy:.3f} {z:.3f} 0 0 0</pose>{geo}</collision>\n'
                     f'      <visual name="v{i}"><pose>{cx:.3f} {cy:.3f} {z:.3f} 0 0 0</pose>{geo}'
                     f'<material><ambient>0.35 0.35 0.35 1</ambient><diffuse>0.35 0.35 0.35 1</diffuse></material></visual>\n')
    parts.append(WALLS_END)
    room_info = []
    if a.room:
        room = json.load(open(a.room, encoding="utf-8"))
        my = os.path.basename(a.yaml); theirs = os.path.basename(room.get("map", {}).get("yaml", ""))
        if theirs and theirs != my:
            print(f"경고: json 은 {theirs} 기준인데 지도는 {my} → 좌표가 안 맞을 수 있음")
        models, room_info = room_models(room)
        parts += models
    parts.append(WORLD_TAIL)
    open(out, "w", encoding="utf-8").write("".join(parts))
    print(f"{name}: {w}×{h}칸 ({w * res:.1f} × {h * res:.1f} m), 막힌 칸 {before} → 잡음 뺀 뒤 {after}, "
          f"상자 {len(boxes)}개 → {os.path.relpath(out, REPO)}")
    for line in room_info:
        print("  + " + line)
    print(f"로봇 놓을 자리: x=0.0 y=0.0 (지도 원점 = SLAM 시작 자리)")


if __name__ == "__main__":
    main()
