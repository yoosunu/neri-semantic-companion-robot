#!/usr/bin/env python3
"""[Pi/VM] 동작마다 odom · ICP · 정답 세 가지로 "실제로 얼마나 움직였나" 비교 (12-17).

  python3 -u tools/bench/icp_check.py [--map ~/maps/room_1216b_1216_1905.yaml] [--seq turn:90,turn:90,straight:0.3,straight:-0.3]
  시뮬: 같은 명령에 --sim (시뮬 시계)

  동작 하나 = 멈춘 채 스캔 5 장 (전) → /cmd_vel 로 움직임 (odom 이 목표에 닿으면 멈춤) → 0.5 s 쉼 → 스캔 5 장 (후)
    odom = 브리지가 믿는 움직임 (TF odom→base_footprint 전후 차이)
    ICP  = 전·후 스캔끼리 맞춘 움직임 (nodes/navigation/icp.py) — odom 을 출발점으로
    정답 = --map 이 있으면 전·후 스캔을 저장 지도에 맞춘 자리의 차이 (tools/bench/truth_watch.py 와 같은 계산)
  회전마다 "자이로(odom) − ICP" 를 모아서 끝에 눈금·쏠림을 따로 가름 (빨간 화살표의 두 번째 선생님이 될 값)
  arc:<도> (12-20): 곡선 — 앞으로 V 로 가면서 그 각도만큼 돎 (Nav2 곡선 주행 흉내, 반지름 ≈ 0.3 m). 바퀴 위치가 맞나 보기
  --teach (12-20): 회전마다 mover 처럼 /gyro/turn_check 를 보냄 → gyro_learner 를 켜 두면 이 시험으로 배우기를 볼 수 있음
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "nodes", "navigation"))
sys.path.insert(0, HERE)
import icp  # noqa: E402
from mover import LASER_X, LASER_YAW  # noqa: E402

V, W = 0.07, 0.25        # m/s, rad/s (mover 와 같은 느린 속도)
SETTLE = 0.5             # s, 멈춘 뒤 쉼
ARC_R = 0.30             # m, arc 반지름 (0.07 m/s → 0.23 rad/s)
N_SCANS = 5


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def rel(a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    c, s = math.cos(-a[2]), math.sin(-a[2])
    return (c * dx - s * dy, s * dx + c * dy, wrap(b[2] - a[2]))


class Check:
    def __init__(self, a):
        over = [Parameter("use_sim_time", Parameter.Type.BOOL, True)] if a.sim else []
        self.n = rclpy.create_node("icp_check", parameter_overrides=over)
        self.buf = Buffer()
        TransformListener(self.buf, self.n)
        self.pub = self.n.create_publisher(TwistStamped, "cmd_vel", 10)
        self.scans = []
        self.n.create_subscription(LaserScan, "scan", self.scans.append, qos_profile_sensor_data)
        self.M = None
        if a.map:
            import truth_watch as tw
            self.tw = tw
            self.M = tw.load_map(os.path.expanduser(a.map))
        self.truth = None
        self.teach = self.n.create_publisher(String, "gyro/turn_check", 10) if a.teach else None

    def spin(self, s):
        t = time.time() + s
        while time.time() < t:
            rclpy.spin_once(self.n, timeout_sec=0.02)

    def odom(self):
        try:
            t = self.buf.lookup_transform("odom", "base_footprint", Time())
            return (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
        except Exception:
            return None

    def drive(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.n.get_clock().now().to_msg()
        m.header.frame_id = "base_footprint"
        m.twist.linear.x, m.twist.angular.z = v, w
        self.pub.publish(m)

    def grab(self):
        """지금부터 N_SCANS 장 → 빔마다 중앙값 → 몸 좌표 점, 그리고 그 스캔 (정답 맞추기용 점)"""
        self.scans.clear()
        while len(self.scans) < N_SCANS + 1:
            rclpy.spin_once(self.n, timeout_sec=0.05)
        ss = self.scans[1:N_SCANS + 1]                    # 첫 장은 멈추기 전에 찍혔을 수 있음
        m0 = ss[0]
        r = icp.median_ranges([s.ranges for s in ss])
        return icp.to_body(r, m0.angle_min, m0.angle_increment, LASER_X, LASER_YAW), r, m0

    def locate(self, r, m0, guess):
        """정답: 저장 지도에 맞춘 자리 (처음엔 전체에서 찾고, 그다음은 직전 자리 + odom 근처)"""
        class S:
            pass
        s = S()
        s.ranges, s.angle_min, s.angle_increment, s.range_min = r, m0.angle_min, m0.angle_increment, m0.range_min
        pts = self.tw.Truth.points(None, s)
        if guess is None:
            c = self.tw.global_search(self.M, pts)
            return c[0][0], c[0][1]
        return self.tw.refine(self.M, pts, guess)

    def move(self, kind, amount):
        o0 = self.odom()
        t0 = time.time()
        while rclpy.ok():
            o = self.odom()
            if o is None:
                self.spin(0.05)
                continue
            d = rel(o0, o)
            if kind == "turn":
                done = abs(d[2]) >= abs(math.radians(amount)) - math.radians(0.5)
                self.drive(0.0, math.copysign(W, amount))
            elif kind == "arc":                                    # 앞으로 V, 반지름 ARC_R 로 돎
                done = abs(d[2]) >= abs(math.radians(amount)) - math.radians(0.5)
                self.drive(V, math.copysign(V / ARC_R, amount))
            else:
                done = abs(d[0]) >= abs(amount) - 0.005
                self.drive(math.copysign(V, amount), 0.0)
            if done or time.time() - t0 > 60:
                break
            self.spin(0.05)
        for _ in range(5):
            self.drive(0.0, 0.0)
            self.spin(0.03)
        return time.time() - t0

    def run(self, seq):
        while self.odom() is None or not self.scans:
            self.spin(0.1)
        rows, turns = [], []
        Pb, rb, mb = self.grab()
        ob = self.odom()
        if self.M is not None:
            tb, sc = self.locate(rb, mb, None)
            print(f"정답 지도에서 출발 자리 ({tb[0]:+.2f}, {tb[1]:+.2f}, {math.degrees(tb[2]):+.1f}°) 점수 {sc:.2f}", flush=True)
        for kind, amount in seq:
            dur = self.move(kind, amount)
            self.spin(SETTLE)
            Pa, ra, ma = self.grab()
            oa = self.odom()
            od = rel(ob, oa)
            t = time.time()
            m = icp.match(Pb, Pa, od)
            t_icp = time.time() - t
            line = (f"{kind} {amount:+g}: odom 앞 {od[0] * 100:+.1f} 옆 {od[1] * 100:+.1f} cm 회전 {math.degrees(od[2]):+.2f}° | "
                    f"ICP {m.line()} ({t_icp:.2f} s)")
            tr = None
            if self.M is not None:
                ta, sc = self.locate(ra, ma, self.tw.compose(tb, od))
                tr = rel(tb, ta)
                line += (f" | 정답 앞 {tr[0] * 100:+.1f} 옆 {tr[1] * 100:+.1f} cm 회전 {math.degrees(tr[2]):+.2f}° (점수 {sc:.2f})"
                         f" | 오차 odom {math.degrees(wrap(od[2] - tr[2])):+.2f}° ICP {math.degrees(wrap(m.dth - tr[2])):+.2f}°"
                         f" / {math.hypot(od[0] - tr[0], od[1] - tr[1]) * 100:.1f} · {math.hypot(m.dx - tr[0], m.dy - tr[1]) * 100:.1f} cm")
                tb = ta
            print(line, flush=True)
            rows.append((kind, od, m, tr))
            if kind == "turn" and m.ok:
                turns.append((od[2], m.dth, dur))
                if self.teach is not None and "회전" not in m.weak:
                    self.teach.publish(String(data=json.dumps({"odom": od[2], "icp": m.dth, "dur": dur})))
            Pb, ob = Pa, oa
        self.report(rows, turns)

    def report(self, rows, turns):
        print("── 요약")
        if any(r[3] for r in rows):
            eo = [abs(math.degrees(wrap(r[1][2] - r[3][2]))) for r in rows if r[3]]
            ei = [abs(math.degrees(wrap(r[2].dth - r[3][2]))) for r in rows if r[3] and r[2].ok]
            print(f"  회전 오차 (정답 대비) 평균/최대: odom {np.mean(eo):.2f}° / {max(eo):.2f}° · ICP {np.mean(ei):.2f}° / {max(ei):.2f}°" if ei else "  ICP 결과 없음")
        bad = sum(1 for r in rows if not r[2].ok)
        print(f"  ICP 못 믿음 {bad}/{len(rows)} 번")
        if len(turns) >= 2:
            # odom 회전 = (1 + k) × 실제 + b × 시간  → 눈금 k, 쏠림 b (최소제곱)
            A = np.array([[t[1], t[2]] for t in turns])
            y = np.array([t[0] - t[1] for t in turns])
            (k, b), *_ = np.linalg.lstsq(A, y, rcond=None)
            print(f"  자이로 (회전 {len(turns)} 번, ICP 기준): 눈금 {k * 100:+.2f} % · 쏠림 {math.degrees(b):+.3f} °/s"
                  f"  (+ = odom 이 더 돌았다고 믿음)")


def parse(s):
    out = []
    for part in s.split(","):
        k, v = part.split(":")
        out.append((k.strip(), float(v)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default=None)
    ap.add_argument("--seq", default="turn:90,turn:90,turn:90,turn:90,turn:-90,turn:-90,straight:0.3,straight:-0.3")
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--teach", action="store_true", help="회전마다 /gyro/turn_check (gyro_learner 가 배움)")
    a = ap.parse_args()
    rclpy.init()
    c = Check(a)
    try:
        c.run(parse(a.seq))
    except KeyboardInterrupt:
        c.drive(0.0, 0.0)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
