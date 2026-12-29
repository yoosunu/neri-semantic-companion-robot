#!/usr/bin/env python3
"""height_map_core 시험 (ROS 없음). python3 tests/height_map_sim.py"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "nodes", "perception"))
import height_map_core as core  # noqa: E402

BASE = np.full((8, 8), np.nan)
BASE[5], BASE[6], BASE[7] = 0.42, 0.32, 0.24
Z = 0.081


def frame(kind):
    """장면 한 장: floor 빈 바닥 / bed 20 cm 높이 판 / box 앞 35 cm 에 8 cm 상자 / wall 앞 2 m 벽 (위가 뚫림)"""
    g = BASE.copy()
    tan = np.tan((3.5 - np.arange(8)) * math.radians(45) / 8)
    for r in range(5):
        if kind == "bed" and tan[r] > 0:
            d = (0.20 - Z) / tan[r]
            g[r] = d if d < 1.2 else np.nan
        elif kind == "wall":
            g[r] = 2.0
    if kind == "box":
        g[3:6] = 0.35
    return g


def run(*parts):
    m = core.HeightMap(0.106, Z, BASE)
    for kind, n in parts:
        for i in range(n):
            m.add(frame(kind), (0.0, 0.0, 0.02 * (i % 10)))
    low, hang, height, floor, _ = m.build()
    return int(low.sum()), int(hang.sum()), height[hang], int(floor.sum()), m


bad = 0


def check(name, ok, note=""):
    global bad
    bad += not ok
    print(f"{'통과' if ok else '틀림'}  {name} {note}")


low, hang, h, floor, _ = run(("floor", 30))
check("빈 바닥: 아무것도 없음", low == 0 and hang == 0 and floor > 30, f"바닥 {floor} 칸")
low, hang, h, floor, _ = run(("bed", 30))
check("침대: 뜬 판, 높이 ~20 cm", hang > 50 and abs(np.nanmedian(h) - 0.20) < 0.04, f"{hang} 칸 {np.nanmedian(h):.2f} m")
low, hang2, h, floor, _ = run(("bed", 30), ("floor", 60))
check("침대 본 뒤 바닥만 보임: 안 지워짐", hang2 >= 0.9 * hang, f"{hang} → {hang2}")
low, hang3, h, floor, _ = run(("bed", 10), ("wall", 60))
check("그 높이를 빛이 지나감: 지워짐", hang3 < 0.3 * hang, f"{hang} → {hang3}")
low, _, _, _, _ = run(("box", 20))
check("낮은 상자: 있음", low > 0, f"{low} 칸")
low2, _, _, _, _ = run(("box", 20), ("floor", 150))
check("상자를 치우고 바닥을 봄: 지워짐", low2 == 0, f"{low} → {low2}")
low, hang, _, _, _ = run(("box", 1))
check("한 장만 스침: 안 적음", low == 0 and hang == 0)
print("전체 통과" if not bad else f"틀림 {bad}")
sys.exit(bool(bad))
