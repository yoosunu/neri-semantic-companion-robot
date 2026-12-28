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
print("전체 통과" if not bad else f"틀림 {bad}")
sys.exit(bool(bad))
