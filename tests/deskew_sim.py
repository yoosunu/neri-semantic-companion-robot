#!/usr/bin/env python3
"""펴기(deskew) 가짜 방 시험 (12-20 저녁). 직사각형 방에서 도는 라이다를 sllidar 순서 그대로 흉내 →
   펴기 전/후 점이 벽에서 얼마나 떨어지나. 실물 전 부호 확인용.
   [Mac/VM] python3 tests/deskew_sim.py
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "nodes", "navigation"))
from deskew import beam_times, deskew  # noqa: E402

W, H = 4.0, 3.0                      # 방 (0..W, 0..H)
N, T = 720, 0.1                      # C1: 720 칸, 한 바퀴 0.1 s
INC = 2 * math.pi / (N - 1)
AMIN = -math.pi
DT = T / (N - 1)


def ray(px, py, a):
    c, s = math.cos(a), math.sin(a)
    best = math.inf
    for t in ([(-px) / c, (W - px) / c] if abs(c) > 1e-9 else []) + ([(-py) / s, (H - py) / s] if abs(s) > 1e-9 else []):
        if t > 1e-6:
            x, y = px + t * c, py + t * s
            if -1e-6 <= x <= W + 1e-6 and -1e-6 <= y <= H + 1e-6:
                best = min(best, t)
    return best


def wall_err(ranges, px, py, yaw0):
    d = []
    for k, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        a = yaw0 + AMIN + k * INC
        x, y = px + r * math.cos(a), py + r * math.sin(a)
        d.append(min(abs(x), abs(W - x), abs(y), abs(H - y)))
    return 100 * float(np.mean(d)), 100 * float(np.max(d)), len(d)


def case(w, px=1.2, py=0.9, yaw0=0.4):
    tau = beam_times(N, DT)
    scan = [ray(px, py, yaw0 + w * tau[k] + AMIN + k * INC) for k in range(N)]   # 칸 k 는 그 시각 센서 방향으로 찍힘
    raw = wall_err(scan, px, py, yaw0)
    fixed, sh = deskew(scan, AMIN, INC, DT, w)
    fix = wall_err(fixed, px, py, yaw0)
    wrong, _ = deskew(scan, AMIN, INC, DT, -w)                                   # 부호 반대면 더 나빠야 함
    bad = wall_err(wrong, px, py, yaw0)
    return raw, fix, bad, sh


ok = True
for w in (0.0, 0.35, -0.35, 0.6):
    raw, fix, bad, sh = case(w)
    p = fix[0] <= raw[0] + 1e-9 and (w == 0.0 or (fix[0] < 0.5 * raw[0] and bad[0] > raw[0]))
    ok &= p
    print(f"w {w:+.2f} rad/s: 펴기 전 평균 {raw[0]:.2f} cm (최대 {raw[1]:.2f}) → 후 {fix[0]:.2f} cm (최대 {fix[1]:.2f}), "
          f"점 {raw[2]}→{fix[2]} · 부호 반대 {bad[0]:.2f} cm · 옮김 최대 {sh} 칸  {'통과' if p else '실패'}")
print("전체", "통과" if ok else "실패")
sys.exit(0 if ok else 1)
