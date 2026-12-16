#!/usr/bin/env python3
"""[Pi] 제자리 회전 정확도 재기 (12-16 Jasper: "회전 보정이 늦은 건지 안 되는 건지 구별이 안 됨").

nav 가 켜진 상태에서 (explore_all.sh EXPLORE=0 그대로, 비전 켠 채) 로봇을 트인 곳에 두고:
  python3 -u tools/bench/turn_check.py [--n 4] [--deg 90] [--wait 5]

90° 마다 네 가지를 같이 찍음:
  odom   = 브리지가 믿는 회전 (자이로)          → 라이다와 차이 = 자이로 오차
  map@끝 = mover 가 "도착" 판정할 때 쓴 위치     → 라이다와 차이 = 우리가 믿고 다음 동작으로 넘어간 오차
  map@후 = SLAM 이 멈춘 뒤 스캔으로 고친 위치     → 라이다와 차이 = SLAM 보정이 남긴 오차
  라이다 = 출발 스캔과 겹쳐 본 실제 회전 (정답)
  SLAM 늦음 = 멈춘 시각 뒤에 찍힌 스캔으로 /pose 가 나오기까지 (없으면 "안 옴")
  밀림 = 출발 자리에서 몸 중심이 옮겨 간 거리 (map@후 기준)
"""
import argparse
import math
import os
import statistics
import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "nodes", "navigation"))
from mover import Mover, Pose2D  # noqa: E402
from step import TURN_STOP  # noqa: E402


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrapd(d):
    return (d + 180.0) % 360.0 - 180.0


def median_scan(scans):
    m = scans[0]
    n = len(m.ranges)
    out = []
    for i in range(n):
        v = [s.ranges[i] for s in scans if len(s.ranges) == n and math.isfinite(s.ranges[i]) and m.range_min < s.ranges[i] < m.range_max]
        out.append(statistics.median(v) if len(v) >= len(scans) // 2 + 1 else None)
    return out, m.angle_increment


def match(ref, now, inc):
    """now 를 한 칸씩 돌려 ref 와 가장 잘 겹치는 회전 (반시계 +, °) 과 겹침 오차 중앙값 (m)"""
    n = len(ref)
    best = None
    for k in range(n):
        d = [abs(now[i] - ref[(i + k) % n]) for i in range(n) if now[i] is not None and ref[(i + k) % n] is not None]
        if len(d) > n // 4:
            s = statistics.median(d)
            if best is None or s < best[0]:
                best = (s, k)
    return wrapd(math.degrees(best[1] * inc)), best[0]


class TurnCheck(Node):
    def __init__(self, a):
        super().__init__("turn_check")
        self.a = a
        self.mv = Mover(self)
        self.scans = []
        self.grab_t0 = None                                  # 이 시각 뒤 스캔만 모음 (멈춘 뒤 것)
        self.slam = None                                     # 마지막 /pose 의 스캔 시각 (ns)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, "pose", self.on_pose, 10)
        self.rows = []
        self.k = 0
        self.state = "start"
        self.t_mark = None
        self.create_timer(0.1, self.tick)

    def on_scan(self, m):
        if self.grab_t0 is None or Time.from_msg(m.header.stamp).nanoseconds >= self.grab_t0:
            self.scans.append(m)
            self.scans = self.scans[-12:]

    def on_pose(self, m):
        self.slam = Time.from_msg(m.header.stamp).nanoseconds

    def now(self):
        return self.get_clock().now().nanoseconds

    def odom_yaw(self):
        try:
            t = self.mv.tf.lookup_transform("odom", "base_footprint", Time())
            return yaw_of(t.transform.rotation)
        except Exception:
            return None

    GRAB = 7

    def start_grab(self, then):
        """지금 뒤에 찍힌 스캔 GRAB 장을 모은 다음 then(중앙값 스캔, 간격) — 콜백 안에서 spin 을 다시 돌리지 않으려고 상태로"""
        self.grab_t0 = self.now()
        self.scans = []
        self.grab_then = then
        self.state = "grab"

    def tick(self):
        if self.state == "start":
            p, o = self.mv.pose(), self.odom_yaw()
            if p is None or o is None or not self.scans:
                return
            self.start_grab(self.on_ref)
        elif self.state == "grab":
            if len(self.scans) >= self.GRAB:
                self.state = "busy"
                self.grab_t0 = None
                self.grab_then(*median_scan(self.scans[:self.GRAB]))
        elif self.state == "settle":
            got = self.slam is not None and self.slam >= self.t_mark
            if got or self.now() - self.t_mark > self.a.wait * 1e9:
                self.state = "busy"
                self.after(got)

    def on_ref(self, scan, inc):
        self.ref, self.inc = scan, inc
        self.p0, self.o0 = self.mv.pose(), self.odom_yaw()
        self.get_logger().info(f"출발 ({self.p0.x:+.3f}, {self.p0.y:+.3f}, {math.degrees(self.p0.yaw):+.1f}°) · {self.a.n} × {self.a.deg:+.0f}°")
        self.next_turn()

    def next_turn(self):
        if self.k >= self.a.n:
            return self.report()
        self.k += 1
        yaw = self.p0.yaw + math.radians(self.a.deg) * self.k
        self.mv.go(Pose2D(self.p0.x, self.p0.y, math.atan2(math.sin(yaw), math.cos(yaw))), "turn", stop=TURN_STOP, done=self.on_turn)

    def on_turn(self, res):
        p, o = self.mv.pose(), self.odom_yaw()
        self.cur = {"k": self.k, "res": res.reason, "map_end": p, "odom": o}
        self.t_mark = self.now()
        self.state = "settle"

    def after(self, got):
        waited = (self.now() - self.t_mark) / 1e9
        self.cur.update(got=got, waited=waited, p=self.mv.pose())
        self.start_grab(self.on_after_scan)

    def on_after_scan(self, scan, _inc):
        truth, err = match(self.ref, scan, self.inc)
        c = self.cur
        got, waited, p = c["got"], c["waited"], c["p"]
        want = wrapd(self.a.deg * c["k"])
        r = {"k": c["k"], "want": want, "truth": truth, "fit": err,
             "odom": wrapd(math.degrees(c["odom"] - self.o0)),
             "map_end": wrapd(math.degrees(c["map_end"].yaw - self.p0.yaw)),
             "map_after": wrapd(math.degrees(p.yaw - self.p0.yaw)),
             "got": got, "waited": waited,
             "shift": math.hypot(p.x - self.p0.x, p.y - self.p0.y), "res": c["res"]}
        self.rows.append(r)
        self.get_logger().info(
            f"#{r['k']} 목표 {r['want']:+6.1f}° | 라이다 {r['truth']:+6.1f}° (겹침 {r['fit'] * 100:.1f} cm) | "
            f"odom {r['odom']:+6.1f} ({wrapd(r['odom'] - r['truth']):+.1f}) | map@끝 {r['map_end']:+6.1f} ({wrapd(r['map_end'] - r['truth']):+.1f}) | "
            f"map@후 {r['map_after']:+6.1f} ({wrapd(r['map_after'] - r['truth']):+.1f}) | SLAM {'보정 옴' if got else '안 옴'} {waited:.1f} s | "
            f"밀림 {r['shift'] * 100:.1f} cm | {r['res']}")
        self.next_turn()

    def report(self):
        def avg(key):
            v = [abs(wrapd(r[key] - r["truth"])) for r in self.rows]
            return sum(v) / len(v), max(v)
        lines = ["요약 (라이다 정답 대비 |오차| 평균 / 최대)"]
        for key, name in (("odom", "odom (자이로)"), ("map_end", "map@끝 (도착 판정)"), ("map_after", "map@후 (SLAM 보정 뒤)")):
            m, x = avg(key)
            lines.append(f"  {name:<20} {m:4.1f}° / {x:4.1f}°")
        g = [r for r in self.rows if r["got"]]
        lines.append(f"  SLAM 보정 옴 {len(g)}/{len(self.rows)} · 기다림 평균 {sum(r['waited'] for r in g) / len(g):.1f} s" if g else
                     f"  SLAM 보정 안 옴 (전부 {self.a.wait:.0f} s 상한)")
        lines.append(f"  몸 밀림 최대 {max(r['shift'] for r in self.rows) * 100:.1f} cm · 목표 대비 실제 회전 {[round(wrapd(r['truth'] - r['want']), 1) for r in self.rows]}")
        for ln in lines:
            self.get_logger().info(ln)
        self.state = "done"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=4)
    ap.add_argument("--deg", type=float, default=90.0)
    ap.add_argument("--wait", type=float, default=5.0, help="SLAM 보정 기다리는 상한 (s)")
    a = ap.parse_args()
    rclpy.init()
    node = TurnCheck(a)
    try:
        while rclpy.ok() and node.state != "done":
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.mv.drive(0.0, 0.0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
