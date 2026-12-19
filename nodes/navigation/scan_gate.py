#!/usr/bin/env python3
"""scan_gate — 돌고 있을 때 찍힌 스캔은 버리는 문 (12-20, Jasper 와). /scan → /scan_still.

  왜: 라이다는 한 장(0.1 s)을 한 바퀴 돌며 찍음 → 그동안 로봇이 돌면 스캔 처음과 끝이 다른 방향에서 찍혀 휨.
      초당 20° 면 한 장 안에서 2° → 2 m 앞 벽이 7 cm 밀려 보임. 이걸 받은 쪽이:
        SLAM — 회전 중 스캔을 계속 넣어 벽이 두 겹 (12-20 지도 두꺼움)
        world_model — 1 m 앞 의자 기둥이 5 cm 옆으로 → "기둥 자리로 빔이 지나감 = 없음" → 의자 지움 (12-20 563 s, 28 °/s 회전 직후)
      Jasper: "불안정한 데이터는 스무딩·중간값 또는 아예 안 씀. 회전이 네리에서 제일 불안한 시스템 → 뺀다"
  기준: 한 장 안에서 휘는 각 = 회전 속도 × 스캔 시간. SKEW_MAX 아래일 때만 통과 (방금 돌았으면 HOLD 동안 더 기다림).
      SKEW_MAX = 지도 한 칸(5 cm)의 절반이 2 m 앞에서 보이는 각 ≈ 0.7°. 스캔 시간은 메시지의 scan_time (없으면 0.1 s).
  받는 쪽: SLAM (config/slam_real.yaml scan_topic), world_model, floor_hazard.
  안 받는 쪽 (그대로 /scan): lidar_odom (돌 때도 위치를 이어가야 함, 휜 스캔도 ~0.6° 로 맞춤), 충돌 감시·costmap (안전은 모든 스캔).
  나중: 기울었을 때도 닫기 (IMU, design_collision_escape).

  [Pi] python3 -u nodes/navigation/scan_gate.py        (nav.launch.py 가 켬)
"""
import math
import time
from collections import deque

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

MAP_RES, RANGE = 0.05, 2.0
SKEW_MAX = math.atan2(MAP_RES / 2, RANGE)    # rad ≈ 0.72°
HOLD = 0.3                                   # s, 돌다 멈춘 뒤에도 이만큼은 닫아 둠 (스캔은 ~0.22 s 늦게 옴)


def w_still(scan_time=0.1):
    """이 속도 (rad/s) 아래면 한 장 안 휨이 SKEW_MAX 아래 — floor_hazard 의 사진 문도 같은 기준"""
    return SKEW_MAX / max(scan_time, 1e-3)


class ScanGate(Node):
    def __init__(self):
        super().__init__("scan_gate")
        self.pub = self.create_publisher(LaserScan, "scan_still", qos_profile_sensor_data)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "odom", self.on_odom, 20)
        self.w = deque()                         # (time.monotonic, |w|)
        self.n_pass = self.n_drop = 0
        self.create_timer(30.0, self.report)
        self.get_logger().info(f"[gate] 시작: 휨 {math.degrees(SKEW_MAX):.2f}° 아래만 통과 (10 Hz 스캔이면 {math.degrees(w_still()):.1f} °/s 아래)")

    def on_odom(self, m):
        now = time.monotonic()
        self.w.append((now, abs(m.twist.twist.angular.z)))
        while self.w and self.w[0][0] < now - 2.0:
            self.w.popleft()

    def on_scan(self, m):
        now = time.monotonic()
        lim = w_still(m.scan_time if m.scan_time > 0 else 0.1)
        recent = [w for t, w in self.w if t >= now - HOLD - (m.scan_time or 0.1)]
        if not self.w or (recent and max(recent) > lim):    # odom 없으면 (모름) 닫음
            self.n_drop += 1
            return
        self.n_pass += 1
        self.pub.publish(m)

    def report(self):
        n = self.n_pass + self.n_drop
        if n:
            self.get_logger().info(f"[gate] 30 s: 통과 {self.n_pass} · 버림 (회전 중) {self.n_drop} ({100 * self.n_drop / n:.0f}%)")
        self.n_pass = self.n_drop = 0


def main():
    rclpy.init()
    n = ScanGate()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == "__main__":
    main()
