"""tof_overlap — 라이다가 이미 아는 벽을 ToF 가 또 찍은 점 골라내기 (12-28, Jasper: "라이다랑 같은 자리면 버리자").

  왜: ToF 칸은 굵어서 (1 m 에서 ~10 cm) 벽을 앞뒤로 몇 cm 번지게 찍음 → 라이다 벽 둘레에 띠가 하나 더 생김.
  어떻게: ToF 점과 같은 방향 (칸 반폭 ±2.8°) 의 라이다 거리들과 비교. 아래 둘 중 하나면 버림
      같은 벽   라이다 점 하나라도 FRONT 앞 ~ BEHIND 뒤 안에 있음
      벽 너머   그 방향 라이다 점 전부보다 멂
    남는 것 = 라이다보다 앞에 있는데 라이다가 못 본 것 = 낮은 물건 (ToF 를 단 이유)
  근거 (12-20 녹화 13075 점): 약 50 % 가 라이다 거리 −5~+15 cm, 약 45 % 가 40 cm 넘게 앞, 그 사이 ~5 %.
  낭떠러지 점은 이 검사에 넣지 말 것.
"""
import math

import numpy as np

FRONT = 0.05                        # m, 라이다보다 이만큼 앞까지는 같은 벽. 대가: 벽에서 이보다 덜 튀어나온 낮은 것은 버림
BEHIND = 0.15                       # m, 라이다보다 이만큼 뒤까지는 같은 벽 (번짐)
HALF_CELL = math.radians(2.8)       # rad, ToF 한 칸의 반폭


def scan_polar(ranges, angle_min, angle_increment, laser_yaw=math.pi):
    """스캔 → 라이다 중심, 몸 방향 기준 (방향, 거리). 못 본 빔은 뺌"""
    r = np.asarray(ranges, float)
    bearing = angle_min + angle_increment * np.arange(len(r)) + laser_yaw
    bearing = np.arctan2(np.sin(bearing), np.cos(bearing))
    ok = np.isfinite(r) & (r > 0.05)
    return bearing[ok], r[ok]


def is_known_wall(x, y, bearing, dist):
    """라이다 중심 기준 ToF 점 (x 앞, y 왼쪽) 이 라이다가 이미 아는 벽인가"""
    point_bearing = math.atan2(y, x)
    point_dist = math.hypot(x, y)
    diff = np.abs(np.arctan2(np.sin(bearing - point_bearing), np.cos(bearing - point_bearing)))
    same_way = dist[diff < HALF_CELL]
    if len(same_way) == 0:
        return False                                    # 그 방향을 라이다가 못 봄 → 모르니 남김
    gap = point_dist - same_way                         # + = 라이다보다 뒤
    same_wall = bool(np.any((gap > -FRONT) & (gap < BEHIND)))
    beyond_all = bool(np.all(gap > -FRONT))
    return same_wall or beyond_all
