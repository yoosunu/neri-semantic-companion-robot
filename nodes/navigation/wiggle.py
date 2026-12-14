#!/usr/bin/env python3
"""wiggle — 몸을 꼼지락 비틀어 좁은 곳 지나가기. "이 자리에 이 방향으로 몸을 끼우면 닿나? 여유 몇 cm?" (ROS 없음, numpy 만). (12-12)
이름 (12-12 Jasper): squeeze(쥐어짜기) → wiggle. twist 는 ROS 속도 명령(Twist) 과 헷갈려서 안 씀

Nav2 costmap 과 다른 점 (12-12 Jasper: "비용이 높지만 비껴 들어가면 문제없다"에 대답하려고)
  - 사실만 씀: 벽 칸만. 부풀리기(취향) 없음
  - 몸을 네모로, 방향까지 봄 (costmap 은 중심 한 점 + 동그라미)

조각:
  ① 몸 검사      body_clear()
  ② 들어갈 각도  line_clear(), entries()   직선 따라 몸 분신을 줄줄이 → 전부 안 닿는 각도·직선 + 각도 맞출 자리
  ③ 갈까 말까    (다음) 여유 + 분신의 보고
  ④ 들어가기     mover straight
  ⑤ 박으면 빼기  (나중)

정밀도 (12-12): 지도 칸 5 cm → 벽 칸은 "타일 전체"를 벽으로 침 → 틈은 늘 실제보다 좁게 보임 (들어간다면 진짜 들어감, 반대는 아닐 수 있음).
  라이다 점도 ±30 mm (C1 사양). 그래서 여유 0~3 cm 는 "애매 = 천천히 시도" 로 둠 (판정 숫자는 시험대·실물 보고 정할 것)
지도 칸 값·info 는 nbv.py 와 같음: −1 회색 / 0 빈칸 / 100 벽, info = {"res", "ox", "oy"}
"""
import math
from dataclasses import dataclass

import numpy as np

UNKNOWN, FREE, OCC = -1, 0, 100


@dataclass
class Body:
    """몸 네모 (몸 중심 = base_footprint 기준, m). 값 = Nav2 footprint (실물 252 × 230 mm + 약간)"""
    front: float = 0.13
    back: float = 0.13
    half_w: float = 0.12

    @property
    def radius(self):
        """제자리에서 돌 때 모서리가 그리는 원 반지름 (0.177)"""
        return math.hypot(max(self.front, self.back), self.half_w)


def wall_cells(known, info, x, y, reach, unknown_wall=True):
    """(x, y) 에서 reach m 안의 벽 칸 중심들 (N, 2). unknown_wall: 회색도 벽으로 (12-12 결정: 좁은 데 붙은 회색 = 숨은 벽일 수 있음)"""
    res = info["res"]
    r0 = int((y - info["oy"]) / res)
    c0 = int((x - info["ox"]) / res)
    k = int(math.ceil(reach / res)) + 1
    h, w = known.shape
    rs, re = max(0, r0 - k), min(h, r0 + k + 1)
    cs, ce = max(0, c0 - k), min(w, c0 + k + 1)
    win = known[rs:re, cs:ce]
    wall = win == OCC
    if unknown_wall:
        wall |= win == UNKNOWN
    rr, cc = np.nonzero(wall)
    px = info["ox"] + (cc + cs + 0.5) * res
    py = info["oy"] + (rr + rs + 0.5) * res
    return np.stack([px, py], axis=1)


def body_clear(known, info, x, y, yaw, body=Body(), unknown_wall=True, reach=0.5):
    """① 몸 검사: (x, y) 에 yaw 방향으로 몸을 두면 제일 가까운 벽 칸(타일 전체)까지 여유 (m). 음수 = 겹침 (깊이)
    반환: (여유, 그 벽 칸 중심 (x, y) 또는 None). reach 안에 벽이 없으면 (reach, None)

    계산: 네모와 타일(정사각형) 둘 다 볼록 → 안 겹칠 때 최단 거리는 "한쪽 꼭짓점 ↔ 다른 쪽" 중 최소.
      (가) 타일 꼭짓점 4개 → 몸 좌표로 돌려서 네모까지 거리
      (나) 몸 꼭짓점 4개 → 타일(지도 축 정렬)까지 거리
    겹치면: 몸 안으로 제일 깊이 들어온 타일 꼭짓점의 깊이를 음수로"""
    cells = wall_cells(known, info, x, y, reach + body.radius, unknown_wall)
    if len(cells) == 0:
        return reach, None
    half = info["res"] / 2
    c, s = math.cos(yaw), math.sin(yaw)

    # (가) 타일 꼭짓점 → 몸 좌표 (앞 = +bx, 왼쪽 = +by)
    corners = np.array([[-half, -half], [-half, half], [half, -half], [half, half]])
    pts = cells[:, None, :] + corners[None, :, :]                 # (N, 4, 2)
    dx, dy = pts[..., 0] - x, pts[..., 1] - y
    bx = c * dx + s * dy
    by = -s * dx + c * dy
    ox = np.maximum(np.maximum(bx - body.front, -body.back - bx), 0.0)   # 네모 밖으로 나간 만큼
    oy = np.maximum(np.abs(by) - body.half_w, 0.0)
    d_a = np.hypot(ox, oy)                                        # (N, 4), 네모 안이면 0
    inside = (bx <= body.front) & (bx >= -body.back) & (np.abs(by) <= body.half_w)
    depth = np.minimum(np.minimum(body.front - bx, bx + body.back), body.half_w - np.abs(by))

    # (나) 몸 꼭짓점 → 타일
    bc = np.array([[body.front, body.half_w], [body.front, -body.half_w],
                   [-body.back, body.half_w], [-body.back, -body.half_w]])
    wx = x + c * bc[:, 0] - s * bc[:, 1]
    wy = y + s * bc[:, 0] + c * bc[:, 1]
    tx = np.maximum(np.abs(wx[None, :] - cells[:, 0:1]) - half, 0.0)
    ty = np.maximum(np.abs(wy[None, :] - cells[:, 1:2]) - half, 0.0)
    d_b = np.hypot(tx, ty)                                        # (N, 4), 타일 안이면 0

    per_cell = np.minimum(d_a.min(axis=1), d_b.min(axis=1))       # 타일마다 몸까지 거리
    if inside.any():                                              # 겹침: 제일 깊은 꼭짓점
        dep = np.where(inside, depth, -np.inf).max(axis=1)
        i = int(np.argmax(dep))
        if dep[i] > 0:
            return -float(dep[i]), tuple(cells[i])
    if (per_cell == 0).any():                                     # 몸 꼭짓점이 타일 안 (깊이는 작음 → 0 으로)
        i = int(np.argmin(per_cell))
        return 0.0, tuple(cells[i])
    i = int(np.argmin(per_cell))
    return float(min(per_cell[i], reach)), tuple(cells[i])


def circle_clear(known, info, x, y, body=Body(), unknown_wall=True, reach=0.5):
    """제자리에서 돌아도 되나: 모서리 원(반지름 body.radius) 에서 제일 가까운 벽 타일까지 여유 (m). 음수 = 못 돎"""
    cells = wall_cells(known, info, x, y, reach + body.radius, unknown_wall)
    if len(cells) == 0:
        return reach
    half = info["res"] / 2
    tx = np.maximum(np.abs(cells[:, 0] - x) - half, 0.0)
    ty = np.maximum(np.abs(cells[:, 1] - y) - half, 0.0)
    return float(min(np.hypot(tx, ty).min() - body.radius, reach))


def best_yaw(known, info, x, y, body=Body(), n=12, unknown_wall=True):
    """방향 n 개 (0~180°, 네모는 앞뒤 대칭이라 반 바퀴면 됨 — front == back 일 때) 중 여유가 제일 큰 방향.
    반환: (yaw, 여유, [(yaw, 여유) ...])"""
    yaws = [math.pi * i / n for i in range(n)]
    table = [(a, body_clear(known, info, x, y, a, body, unknown_wall)[0]) for a in yaws]
    a, cl = max(table, key=lambda t: t[1])
    return a, cl, table


# ---------------------------------------------------------------------- ② 들어갈 각도
# 우리 로봇은 옆으로 못 감 (앞뒤 + 제자리 회전뿐) → 좁은 곳 안에서는 못 돎.
#   그래서: 돌 수 있는 자리(모서리 원이 들어감)에서 각도를 맞추고 → 그 각도 그대로 직선으로 목표까지.
#   그 직선 위 몸 분신이 "전부" 안 닿아야 함. 제일 좁은 한 곳만 보면 들어가는 길에 긁을 수 있음

def line_clear(known, info, x0, y0, x1, y1, yaw, body=Body(), step=0.02, unknown_wall=True):
    """(x0, y0) → (x1, y1) 직선을 yaw 방향 몸으로 지나갈 때, step 마다 세운 몸 분신 중 제일 작은 여유.
    반환: (제일 작은 여유, 그 자리 (x, y))"""
    n = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / step)))
    worst, where = math.inf, (x0, y0)
    for i in range(n + 1):
        t = i / n
        x, y = x0 + (x1 - x0) * t, y0 + (y1 - y0) * t
        cl, _ = body_clear(known, info, x, y, yaw, body, unknown_wall)
        if cl < worst:
            worst, where = cl, (x, y)
    return worst, where


def entries(known, info, x, y, body=Body(), n=72, back_max=1.0, back_step=0.05, unknown_wall=True):
    """② 목표 (x, y) 에 앞으로 들어가는 방법들. 방향 n 개 (360°, 5° 간격) 마다:
      1) 목표에 그 방향으로 몸이 끼나 (body_clear ≥ 0)
      2) 그 방향 반대쪽(= 들어오기 전 자리)으로 back_step 씩 물러나며 처음으로 "돌 수 있는 자리" 찾기 (back_max 까지)
      3) 그 자리 → 목표 직선 위 몸 분신 전부의 제일 작은 여유
    반환: [{"yaw", "turn_at": (x, y), "len", "clear", "where", "at_goal"}] 여유 큰 순 (같으면 짧은 순). 못 들어가는 방향은 뺌
    "앞으로 들어가기" = 몸 앞이 목표 쪽 (12-11 규칙: 후진은 지나온 길로만 → 나올 때 이 직선 그대로 후진)"""
    out = []
    for i in range(n):
        yaw = 2 * math.pi * i / n
        at_goal, _ = body_clear(known, info, x, y, yaw, body, unknown_wall)
        if at_goal < 0:
            continue
        c, s = math.cos(yaw), math.sin(yaw)
        turn_at = None
        d = 0.0
        while d <= back_max + 1e-9:
            px, py = x - c * d, y - s * d
            if circle_clear(known, info, px, py, body, unknown_wall) >= 0:
                turn_at = (px, py)
                break
            d += back_step
        if turn_at is None:
            continue
        cl, where = line_clear(known, info, turn_at[0], turn_at[1], x, y, yaw, body, unknown_wall=unknown_wall)
        if cl < 0:
            continue
        out.append({"yaw": yaw, "turn_at": turn_at, "len": d, "clear": cl, "where": where, "at_goal": at_goal})
    out.sort(key=lambda e: (-round(e["clear"], 3), e["len"]))
    return out
