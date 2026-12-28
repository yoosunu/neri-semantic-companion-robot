#!/usr/bin/env python3
"""tof_overlap 시험 (ROS 없음): 벽 1 m 앞. python3 tests/tof_overlap_sim.py"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "nodes", "perception"))
import tof_overlap as ov  # noqa: E402

N, INC = 720, 2 * math.pi / 720


def scan(leg=False):
    """몸 앞 1 m 에 벽, leg = 앞 0.5 m 에 가는 다리 (빔 3 개)"""
    ang = -math.pi + INC * np.arange(N)
    body = np.arctan2(np.sin(ang + math.pi), np.cos(ang + math.pi))
    r = np.where(np.abs(body) < 1.2, 1.0 / np.maximum(np.cos(body), 1e-3), np.inf)
    if leg:
        r[np.abs(body) < INC * 1.6] = 0.5
    return ov.scan_polar(r, -math.pi, INC)


CASES = [("벽 그대로", 1.00, 0.0, False, True), ("벽 뒤로 번짐", 1.08, 0.0, False, True), ("벽 앞으로 조금 번짐", 0.97, 0.1, False, True),
         ("벽 너머", 1.40, 0.0, False, True), ("벽에서 8 cm 나온 낮은 것", 0.92, 0.0, False, False), ("낮은 물건", 0.50, 0.1, False, False),
         ("다리 자체", 0.52, 0.0, True, True), ("다리 뒤 낮은 물건", 0.75, 0.0, True, False), ("다리 뒤 벽", 1.02, 0.0, True, True)]
bad = 0
for name, x, y, leg, want in CASES:
    got = ov.is_known_wall(x, y, *scan(leg))
    bad += got != want
    print(f"{'통과' if got == want else '틀림'}  {name}: {'버림' if got else '남김'}")
print("라이다 없는 방향:", "통과" if not ov.is_known_wall(-1.0, 0.0, *scan()) else "틀림")

# 낭떠러지: 섞인 칸 가르기
STEP = math.radians(45) / 8
ROWS = np.array([(3.5 - i) * STEP for i in range(8)])
COLS = np.array([(3.5 - j) * STEP for j in range(8)])


def mixed(points):
    """points = 라이다가 본 것 (라이다 중심 기준 x 앞, y 왼쪽)"""
    p = np.array(points, float).reshape(-1, 2)
    return ov.mixed_cells(ROWS, COLS, 0.081, 0.028, np.arctan2(p[:, 1], p[:, 0]), np.hypot(p[:, 0], p[:, 1]))


leg = mixed([(0.028 + 0.60, -0.17), (0.028 + 0.60, -0.19)])                       # 오른쪽 앞 60 cm 침대 다리
rack = mixed([(0.028 + 0.70, y) for y in np.arange(-0.5, 0.5, 0.01)])             # 턱 너머 70 cm 에 신발장 (앞 전체)
checks = [("침대 다리: 오른쪽 먼 칸과 옆 칸만 모름", leg[5].sum() in (2, 3, 4) and leg[5, 5:].any() and not leg[6:].any()),
          ("빈 현관: 전부 그대로 봄", not mixed([(3.0, 0.0)]).any()),
          ("신발장 70 cm: 먼 줄은 모름", bool(rack[5].all())),
          ("신발장 70 cm: 가까운 두 줄은 그대로 봄", not rack[6:].any())]
for name, ok in checks:
    bad += not ok
    print(f"{'통과' if ok else '틀림'}  {name}")
print("줄별 바닥 구간 cm:", [tuple(round(100 * v) for v in ov.floor_stretch(ROWS[r], 0.081)) for r in (7, 6, 5)])
print("전체 통과" if not bad else f"틀림 {bad}")
sys.exit(bool(bad))
