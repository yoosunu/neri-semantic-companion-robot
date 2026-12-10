#!/usr/bin/env python3
"""slam_timing — SLAM 이 언제 스캔을 지도에 넣고, 언제 /map 을 내보내는지 시간표로 남기는 기록기. (12-10)

왜: step ⑤ (지도 기다리기) 를 "몇 초 기다리기" 가 아니라 "SLAM 이 실제로 넣었나" 로 짜려면, 실제 시간표를 먼저 봐야 함.
  예전 탐색기는 도착 뒤 무조건 7 s (탐색 시간의 51 %), 12-10 step 은 /map 한 번 오면 끝 → 0.3 s 만에 안 바뀐 지도를 받음.

옆에 켜두기만 하면 됨 (로봇을 움직이지 않음). 기록하는 사건:
  출발 / 멈춤      odom 속도로 판단 (0.02 m/s · 0.05 rad/s 문턱)
  SLAM 스캔 넣음   slam_toolbox 의 /pose 갱신 = 스캔 하나를 지도에 넣었다는 뜻. 지난번 이후 움직인 거리·각도도 같이
  /map 나옴        바뀐 칸 수 (지난 /map 대비), 아는 넓이, 마지막 'SLAM 스캔 넣음' 이후 몇 초

  [VM] python3 tools/lab/slam_timing.py --sim          (Ctrl+C 로 끝. 파일: logs/lab/step/timing_<시각>.log, timing_last.log)
"""
import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args

MOVE_V, MOVE_W = 0.02, 0.05      # m/s, rad/s — 이보다 크면 "움직이는 중"


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Timing(Node):
    def __init__(self, sim, paths):
        super().__init__("slam_timing", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)] if sim else [])
        self.files = [open(p, "w", encoding="utf-8", buffering=1) for p in paths]
        self.moving = None
        self.odom_prev = None                # (x, y, yaw)
        self.since_dist, self.since_turn = 0.0, 0.0      # 마지막 'SLAM 스캔 넣음' 이후 움직임 (odom)
        self.last_slam_t = None
        self.prev_map = None                 # (data ndarray, w, h, ox, oy)
        self.n_slam = self.n_map = 0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "map", self.on_map, latched)
        self.create_subscription(PoseWithCovarianceStamped, "pose", self.on_pose, 10)
        self.create_subscription(Odometry, "odom", self.on_odom, 20)
        self.out(f"기록 시작 — 파일 {paths[0]}")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def out(self, text):
        line = f"[{self.now():9.2f}] {text}"
        print(line, flush=True)
        for f in self.files:
            f.write(line + "\n")

    def on_odom(self, m):
        p = m.pose.pose
        cur = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.odom_prev is not None:
            self.since_dist += math.hypot(cur[0] - self.odom_prev[0], cur[1] - self.odom_prev[1])
            self.since_turn += abs(math.atan2(math.sin(cur[2] - self.odom_prev[2]), math.cos(cur[2] - self.odom_prev[2])))
        self.odom_prev = cur
        v, w = abs(m.twist.twist.linear.x), abs(m.twist.twist.angular.z)
        moving = v > MOVE_V or w > MOVE_W
        if moving != self.moving:
            if self.moving is not None:
                self.out(("출발" if moving else "멈춤") + f"   (odom v {v:.2f} m/s, w {w:.2f} rad/s)")
            self.moving = moving

    def on_pose(self, m):
        self.n_slam += 1
        t = self.now()
        gap = f", 지난번부터 {t - self.last_slam_t:.1f} s" if self.last_slam_t is not None else ""
        p = m.pose.pose
        self.out(f"SLAM 스캔 넣음 #{self.n_slam}  ({p.position.x:+.2f}, {p.position.y:+.2f}, {math.degrees(yaw_of(p.orientation)):+.0f}°)"
                 f"  그 사이 움직임 {self.since_dist * 100:.0f} cm · {math.degrees(self.since_turn):.0f}°{gap}")
        self.last_slam_t = t
        self.since_dist = self.since_turn = 0.0

    def on_map(self, m):
        self.n_map += 1
        w, h, res = m.info.width, m.info.height, m.info.resolution
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        data = np.array(m.data, dtype=np.int16)
        known = float((data >= 0).sum()) * res * res
        if self.prev_map is None:
            changed = "첫 지도"
        else:
            d0, w0, h0, ox0, oy0 = self.prev_map
            if (w0, h0) == (w, h) and abs(ox0 - ox) < 1e-6 and abs(oy0 - oy) < 1e-6:
                n = int((d0 != data).sum())
                changed = f"바뀐 칸 {n}" + ("  ← 내용 그대로" if n == 0 else "")
            else:
                changed = f"크기 바뀜 {w0}×{h0} → {w}×{h} (넓어짐)"
        since = f", 마지막 스캔 넣음 뒤 {self.now() - self.last_slam_t:.1f} s" if self.last_slam_t is not None else ""
        self.out(f"/map 나옴 #{self.n_map}  {changed} · 아는 넓이 {known:.2f} m²{since}")
        self.prev_map = (data, w, h, ox, oy)


def main():
    ap = argparse.ArgumentParser(description="SLAM 시간표 기록기 (로봇은 안 움직임)")
    ap.add_argument("--sim", action="store_true", help="시뮬 시계 (/clock)")
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])
    d = Path(__file__).resolve().parents[2] / "logs" / "lab" / "step"
    d.mkdir(parents=True, exist_ok=True)
    paths = [d / f"timing_{time.strftime('%Y%m%d_%H%M%S')}.log", d / "timing_last.log"]
    rclpy.init()
    n = Timing(a.sim, paths)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
