"""lidar_odom 의 계산 부분 (ROS 없음) — 시험대에서 바로 씀. 설명은 nodes/navigation/lidar_odom.py 맨 위."""
import math

import icp

KEY_D = 0.10                  # m, 기준 스캔에서 이만큼 움직이면 기준을 갈음
KEY_TH = math.radians(5.0)    # rad, 같은 뜻 (회전)
KEY_INLIER = 0.15             # 짝 비율이 이 아래로 떨어지면 (장면이 많이 바뀜) 기준을 갈음
MIN_INLIER = 0.08             # 스캔 한 장 (중앙값 아님) 이라 선으로 쓸 점이 적음 → 짝 비율 기준을 낮춤 (짝 개수·남은 거리 기준은 그대로)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    """a 자세에서 본 b (상대) → 바깥 좌표 자세"""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def rel(a, b):
    """a 에서 본 b"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    c, s = math.cos(-a[2]), math.sin(-a[2])
    return (c * dx - s * dy, s * dx + c * dy, wrap(b[2] - a[2]))


class LidarOdom:
    """스캔마다: 기준 스캔과 ICP → odom 자세. 스캔 사이 (빠른 TF) 는 바퀴·자이로 움직임만 덧붙임."""

    def __init__(self):
        self.key_pts = None
        self.key_pose = None          # 기준 스캔 때 우리 odom 자세
        self.pose = None              # 마지막 스캔 때 우리 odom 자세
        self.wheel = None             # 마지막 스캔 때 바퀴 odom 자세
        self.n = self.n_ok = self.n_weak = self.n_key = 0
        self.last = None              # 마지막 Match

    def on_scan(self, pts, wheel):
        """pts: 몸 좌표 점 (스캔 순서), wheel: 그 스캔 시각의 바퀴 odom 자세. → 이 스캔 때 우리 odom 자세"""
        self.n += 1
        if self.key_pts is None:
            self.key_pts, self.key_pose, self.pose, self.wheel = pts, wheel, wheel, wheel   # 바퀴 odom 에서 이어서 시작
            return self.pose
        pred = compose(self.pose, rel(self.wheel, wheel))          # 지난 스캔 (라이다 기준) + 그 뒤 바퀴 움직임
        guess = rel(self.key_pose, pred)
        m = icp.match(self.key_pts, pts, guess, min_inlier=MIN_INLIER)
        self.last = m
        if m.ok:
            self.n_ok += 1
            dx, dy, dth = m.dx, m.dy, m.dth
            if "앞뒤" in m.weak or "옆" in m.weak:                  # 통로: 위치는 바퀴, 방향은 라이다
                dx, dy = guess[0], guess[1]
                self.n_weak += 1
            if "회전" in m.weak:
                dth = guess[2]
            cur = (dx, dy, dth)
        else:
            cur = guess
        self.pose, self.wheel = compose(self.key_pose, cur), wheel
        if (not m.ok or math.hypot(cur[0], cur[1]) > KEY_D or abs(cur[2]) > KEY_TH or m.inlier < KEY_INLIER):
            self.key_pts, self.key_pose = pts, self.pose
            self.n_key += 1
        return self.pose

    def now(self, wheel_now):
        """지금 바퀴 odom 자세 → 지금 우리 odom 자세 (마지막 스캔 + 그 뒤 바퀴 움직임)"""
        if self.pose is None:
            return wheel_now
        return compose(self.pose, rel(self.wheel, wheel_now))
