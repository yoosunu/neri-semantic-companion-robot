#!/usr/bin/env python3
"""lidar_odom 시험 (ROS 없음): 가짜 방 + 틀리는 바퀴·자이로 → 라이다 odom 이 진짜를 따라가나.

  가짜 방: 3.3 × 3.0 m 벽 + 상자 가구 셋. 스캔 = 720 빔 (0.5°), 빔마다 잡음 1 cm, 스캔 한 장 (중앙값 아님).
  바퀴·자이로 (12-20 실측 흉내): 곡선 중 자이로 +0.8 °/s, 그 밖 움직임 +0.2 °/s, 바퀴 거리 +3.5 %.
  길: 곡선·제자리 회전·직진 섞어 ~60 s (탐색 한 판 흉내).
  통과: 끝에서 라이다 odom 방향 오차 < 2°, 위치 < 10 cm (바퀴 odom 은 수십 °).

  python3 tests/lidar_odom_sim.py
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "nodes", "navigation"))
import icp  # noqa: E402
import lidar_odom_core as L  # noqa: E402

RES = 0.02
LX, LY = 0.078, math.pi


def room():
    W, H = int(3.3 / RES), int(3.0 / RES)
    g = np.zeros((H, W), bool)
    g[:2, :] = g[-2:, :] = True
    g[:, :2] = g[:, -2:] = True
    for x0, y0, x1, y1 in ((0.2, 2.2, 1.2, 2.8), (2.5, 0.3, 3.0, 1.0), (1.6, 1.4, 1.8, 1.6)):   # 침대·책상·의자 기둥
        g[int(y0 / RES):int(y1 / RES), int(x0 / RES):int(x1 / RES)] = True
    return g


def scan(g, p, rng):
    R = np.arange(0.15, 8, 0.004)
    lx, ly = p[0] + math.cos(p[2]) * LX, p[1] + math.sin(p[2]) * LX
    a = p[2] + LY - math.pi + np.arange(720) * math.radians(0.5)
    X, Y = lx + np.cos(a)[:, None] * R, ly + np.sin(a)[:, None] * R
    c, r = (X / RES).astype(int), (Y / RES).astype(int)
    ins = (r >= 0) & (r < g.shape[0]) & (c >= 0) & (c < g.shape[1])
    hit = np.zeros_like(ins)
    hit[ins] = g[r[ins], c[ins]]
    hit |= ~ins
    k = hit.argmax(1)
    d = R[k] + rng.normal(0, 0.01, 720)
    d[~hit.any(1)] = np.nan
    return icp.to_body(d, -math.pi, math.radians(0.5), LX, LY)


def main():
    g, rng = room(), np.random.default_rng(3)
    segs = [(0.07, 0.23, 6.8), (0.07, 0.23, 6.8), (0, 0.5, 3), (0.07, -0.23, 6.8), (0.07, -0.23, 6.8), (0, -0.5, 3),
            (0.07, 0, 4), (0, 0.5, 6.3), (0.07, 0, 4), (0.07, 0.23, 13.6)]
    true, wheel, dt, tick = [1.4, 1.2, 0.0], [0.0, 0.0, 0.0], 0.05, 0
    start = tuple(true)
    lo = L.LidarOdom()
    for v, w, secs in segs:
        for _ in range(int(secs / dt)):
            true[2] += w * dt
            true[0] += v * dt * math.cos(true[2])
            true[1] += v * dt * math.sin(true[2])
            bias = math.radians(0.8) if (v and w) else math.radians(0.2)
            wheel[2] += (w + bias) * dt
            wheel[0] += v * 1.035 * dt * math.cos(wheel[2])
            wheel[1] += v * 1.035 * dt * math.sin(wheel[2])
            tick += 1
            if tick % 2 == 0:                                        # 10 Hz 스캔
                lo.on_scan(scan(g, true, rng), tuple(wheel))
    tr = L.rel(start, tuple(true))
    p = lo.now(tuple(wheel))
    ew = (math.hypot(wheel[0] - tr[0], wheel[1] - tr[1]), abs(math.degrees(L.wrap(wheel[2] - tr[2]))))
    el = (math.hypot(p[0] - tr[0], p[1] - tr[1]), abs(math.degrees(L.wrap(p[2] - tr[2]))))
    print(f"바퀴 odom : 위치 {ew[0] * 100:.1f} cm · 방향 {ew[1]:.2f}°")
    print(f"라이다 odom: 위치 {el[0] * 100:.1f} cm · 방향 {el[1]:.2f}°  (스캔 {lo.n}, 믿음 {lo.n_ok}, 통로 {lo.n_weak}, 기준 갈음 {lo.n_key})")
    ok = el[1] < 2.0 and el[0] < 0.10
    print("통과" if ok else "실패")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
