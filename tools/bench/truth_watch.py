#!/usr/bin/env python3
"""[Pi] 정답 지도에 라이다를 대서 "진짜 위치"를 구하고, odom(자이로·바퀴)·SLAM 이 그걸 얼마나 따라가는지 보기 (12-16 Jasper).

정답 = 이미 저장된 지도 (예: ~/maps/room_1216b_1216_1905.yaml). 스캔 한 장마다 그 지도에 직접 맞춰 위치를 구함
(odom 도 SLAM 도 안 믿음. 시작할 때 지도 전체에서 찾고, 그다음은 직전 자리 근처만).

  python3 -u tools/bench/truth_watch.py ~/maps/room_1216b_1216_1905.yaml spin       # 제자리 한 바퀴 (반시계, spinr = 시계)
  python3 -u tools/bench/truth_watch.py ~/maps/room_1216b_1216_1905.yaml shuttle    # 30 cm 앞 → 뒤
  python3 -u tools/bench/truth_watch.py ~/maps/room_1216b_1216_1905.yaml watch 30   # 안 움직이고 30 s 지켜봄 (손으로 돌려보기 등)

세 가지를 "출발 자세 기준으로 얼마나 움직였나" 로 같이 찍음 (좌표계가 달라도 비교 가능):
  정답 = 저장 지도에 맞춘 것 / odom = 브리지 (자이로·바퀴) / SLAM = 지금 SLAM 이 믿는 것 (map→base)
SLAM 보정 = map→odom 이 바뀐 횟수. 부하 = SLAM 과 이 도구의 CPU.
"""
import math
import os
import subprocess
import sys
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import TwistStamped
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "nodes", "navigation"))
from mover import LASER_X, LASER_YAW  # noqa: E402

SIGMA = 0.05          # m, 점이 벽에서 이만큼 떨어지면 점수 반쯤
N_PTS = 150           # 맞출 때 쓰는 스캔 점 수 (고르게 뽑음)


# ---------------------------------------------------------------- 지도 → 거리장
def load_map(path):
    m = yaml.safe_load(open(path))
    img_path = m["image"] if os.path.isabs(m["image"]) else os.path.join(os.path.dirname(path), m["image"])
    img = read_pgm(img_path)
    occ = img < 100                                           # trinary: 0 벽, 254 빈칸, 205 모름
    free = img > 250
    res, ox, oy = m["resolution"], m["origin"][0], m["origin"][1]
    dist = distance_field(occ) * res
    h = img.shape[0]
    # pgm 은 위가 y 큰 쪽 → 아래부터 행 0 으로 뒤집음
    return {"dist": dist[::-1].copy(), "free": free[::-1].copy(), "res": res, "ox": ox, "oy": oy, "h": h, "w": img.shape[1]}


def read_pgm(path):
    with open(path, "rb") as f:
        assert f.readline().strip() == b"P5"
        line = f.readline()
        while line.startswith(b"#"):
            line = f.readline()
        w, h = map(int, line.split())
        int(f.readline())
        return np.frombuffer(f.read(w * h), dtype=np.uint8).reshape(h, w)


def distance_field(occ):
    """벽 칸까지 거리 (칸 단위). cv2 있으면 정확히, 없으면 두 번 훑기 (근사)"""
    try:
        import cv2
        return cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5).astype(np.float32)
    except ImportError:
        h, w = occ.shape
        d = np.where(occ, 0.0, 1e6).astype(np.float32)
        s2 = math.sqrt(2)
        for r in range(h):
            for c in range(w):
                if r > 0:
                    d[r, c] = min(d[r, c], d[r - 1, c] + 1, d[r - 1, c - 1] + s2 if c > 0 else 1e6, d[r - 1, c + 1] + s2 if c < w - 1 else 1e6)
                if c > 0:
                    d[r, c] = min(d[r, c], d[r, c - 1] + 1)
        for r in range(h - 1, -1, -1):
            for c in range(w - 1, -1, -1):
                if r < h - 1:
                    d[r, c] = min(d[r, c], d[r + 1, c] + 1, d[r + 1, c + 1] + s2 if c < w - 1 else 1e6, d[r + 1, c - 1] + s2 if c > 0 else 1e6)
                if c < w - 1:
                    d[r, c] = min(d[r, c], d[r, c + 1] + 1)
        return d


def score(M, pts, poses):
    """poses (K,3) 마다 스캔 점들이 벽에 얼마나 붙나 (0~1). pts (N,2) = 로봇 몸 기준"""
    x, y, t = poses[:, 0:1], poses[:, 1:2], poses[:, 2:3]
    c, s = np.cos(t), np.sin(t)
    wx = x + c * pts[None, :, 0] - s * pts[None, :, 1]
    wy = y + s * pts[None, :, 0] + c * pts[None, :, 1]
    col = np.floor((wx - M["ox"]) / M["res"]).astype(np.int32)
    row = np.floor((wy - M["oy"]) / M["res"]).astype(np.int32)
    ok = (row >= 0) & (row < M["h"]) & (col >= 0) & (col < M["w"])
    d = np.full(wx.shape, 1.0, np.float32)
    d[ok] = M["dist"][row[ok], col[ok]]
    return np.exp(-(d * d) / (2 * SIGMA * SIGMA)).mean(axis=1)


def grid(center, dxy, nxy, dth, nth):
    x0, y0, t0 = center
    xs = x0 + dxy * np.arange(-nxy, nxy + 1)
    ys = y0 + dxy * np.arange(-nxy, nxy + 1)
    ts = t0 + dth * np.arange(-nth, nth + 1)
    X, Y, T = np.meshgrid(xs, ys, ts, indexing="ij")
    return np.stack([X.ravel(), Y.ravel(), T.ravel()], axis=1)


def refine(M, pts, p):
    for dxy, nxy, dth, nth in ((0.03, 3, math.radians(1.0), 4), (0.01, 3, math.radians(0.3), 4), (0.003, 3, math.radians(0.1), 3)):
        P = grid(p, dxy, nxy, dth, nth)
        sc = score(M, pts, P)
        p = tuple(P[int(np.argmax(sc))])
    return p, float(score(M, pts, np.array([p]))[0])


def global_search(M, pts):
    """지도 전체 (몸이 들어가는 빈칸, 10 cm) × 방향 5° → 상위 몇 개 다듬기. 반환: 최고, 2등 (다른 자리), 점수들"""
    step = max(1, int(round(0.10 / M["res"])))
    rows, cols = np.nonzero(M["free"][::step, ::step] & (M["dist"][::step, ::step] >= 0.15))
    xs = M["ox"] + (cols * step + 0.5) * M["res"]
    ys = M["oy"] + (rows * step + 0.5) * M["res"]
    best = []
    for th in np.radians(np.arange(0, 360, 5)):
        P = np.stack([xs, ys, np.full_like(xs, th)], axis=1)
        sc = score(M, pts, P)
        k = np.argsort(sc)[-3:]
        best += [(float(sc[i]), tuple(P[i])) for i in k]
    best.sort(reverse=True)
    out = []
    for _, p in best[:12]:
        q, s = refine(M, pts, p)
        if all(math.hypot(q[0] - o[0][0], q[1] - o[0][1]) > 0.15 or abs(wrap(q[2] - o[0][2])) > 0.2 for o in out):
            out.append((q, s))
    out.sort(key=lambda o: -o[1])
    return out


# ---------------------------------------------------------------- 자세 계산
def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def rel(a, b):
    """a 에서 본 b (dx, dy, dyaw): 출발 자세 기준으로 얼마나 움직였나"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    c, s = math.cos(-a[2]), math.sin(-a[2])
    return (c * dx - s * dy, s * dx + c * dy, wrap(b[2] - a[2]))


def compose(a, d):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * d[0] - s * d[1], a[1] + s * d[0] + c * d[1], wrap(a[2] + d[2]))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def cpu_sec(pid):
    f = open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()
    return (int(f[11]) + int(f[12])) / os.sysconf("SC_CLK_TCK")


# ---------------------------------------------------------------- 노드
class Truth:
    def __init__(self, M, mode, dur):
        self.M, self.mode = M, mode
        self.n = rclpy.create_node("truth_watch")
        self.buf = Buffer(cache_time=Duration(seconds=30))
        TransformListener(self.buf, self.n)
        self.pub = self.n.create_publisher(TwistStamped, "cmd_vel", 10)
        self.scan = None
        self.n.create_subscription(LaserScan, "scan", lambda m: setattr(self, "scan", m), qos_profile_sensor_data)
        self.plan = {"spin": [(0.0, 0.25, 2 * math.pi / 0.25)], "spinr": [(0.0, -0.25, 2 * math.pi / 0.25)],   # spinr = 시계 방향
                     "shuttle": [(0.07, 0.0, 0.30 / 0.07), (0.0, 0.0, 1.0), (-0.07, 0.0, 0.30 / 0.07)],
                     "watch": [(None, None, dur)]}[mode] + [(0.0, 0.0, 3.0)]

    def tf(self, a, b, stamp=None):
        try:
            t = self.buf.lookup_transform(a, b, stamp or Time())
            return (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
        except Exception:
            if stamp is not None:
                return self.tf(a, b)
            return None

    def points(self, m):
        a = m.angle_min + m.angle_increment * np.arange(len(m.ranges))
        r = np.asarray(m.ranges, np.float32)
        ok = np.isfinite(r) & (r > max(m.range_min, 0.15)) & (r < 8.0)
        a, r = a[ok], r[ok]
        if len(r) > N_PTS:
            idx = np.linspace(0, len(r) - 1, N_PTS).astype(int)
            a, r = a[idx], r[idx]
        lx, ly = r * np.cos(a), r * np.sin(a)                                # 라이다 기준
        c, s = math.cos(LASER_YAW), math.sin(LASER_YAW)
        return np.stack([LASER_X + c * lx - s * ly, s * lx + c * ly], axis=1)  # 몸 기준

    def drive(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.n.get_clock().now().to_msg()
        m.header.frame_id = "base_footprint"
        m.twist.linear.x, m.twist.angular.z = v, w
        self.pub.publish(m)

    def run(self):
        n = self.n
        t_end = time.time() + 6
        while (self.scan is None or self.tf("odom", "base_footprint") is None or self.tf("map", "odom") is None) and time.time() < t_end:
            rclpy.spin_once(n, timeout_sec=0.1)
        if self.scan is None:
            sys.exit("스캔/TF 없음 (nav 켜져 있나?)")
        # 1. 정답 지도에서 지금 자리 찾기
        t0 = time.time()
        cands = global_search(self.M, self.points(self.scan))
        (p0, s0) = cands[0]
        s1 = cands[1][1] if len(cands) > 1 else 0.0
        print(f"정답 지도에서 찾은 자리 ({p0[0]:+.2f}, {p0[1]:+.2f}, {math.degrees(p0[2]):+.1f}°) 점수 {s0:.2f} "
              f"(2등 {s1:.2f}{' ← 비슷함, 헷갈릴 수 있음' if s1 > 0.85 * s0 else ''}) · {time.time() - t0:.1f} s", flush=True)
        if s0 < 0.4:
            print("  점수가 낮음 → 지도와 지금 방이 많이 다름. 결과 믿지 말 것", flush=True)
        stamp = Time.from_msg(self.scan.header.stamp)
        od0, mo0 = self.tf("odom", "base_footprint", stamp), self.tf("map", "odom")
        if od0 is None or mo0 is None:
            sys.exit("TF odom→base 또는 map→odom 없음")
        sl0 = compose(mo0, od0)                                                 # SLAM 이 믿는 위치 = map→odom ∘ odom→base
        mo_last, fixes = mo0, 0
        truth, od_prev, last_scan = p0, od0, self.scan.header.stamp
        rows, scores = [], [s0]
        pid = int(subprocess.run(["pgrep", "-f", "async_slam"], capture_output=True, text=True).stdout.split()[0])
        c_slam, c_me, w0 = cpu_sec(pid), cpu_sec(os.getpid()), time.time()
        t_print = 0.0
        print(f"{'시각':>5} | {'정답 Δ방향':>9} {'odom':>7} {'SLAM':>7} | {'odom 오차':>8} {'SLAM 오차':>9} | {'위치 오차 odom/SLAM':>18} | 맞춤", flush=True)
        # 2. 움직이며 스캔마다 정답 따라가기
        for v, w, dur in self.plan:
            te = time.time() + dur
            while time.time() < te:
                if v is not None:
                    self.drive(v, w)
                rclpy.spin_once(n, timeout_sec=0.02)
                mo = self.tf("map", "odom")
                if mo and mo_last and (abs(mo[0] - mo_last[0]) > 1e-4 or abs(mo[1] - mo_last[1]) > 1e-4 or abs(mo[2] - mo_last[2]) > 1e-4):
                    fixes += 1
                    mo_last = mo
                m = self.scan
                if m is None or m.header.stamp == last_scan:
                    continue
                last_scan = m.header.stamp
                stamp = Time.from_msg(m.header.stamp)
                od = self.tf("odom", "base_footprint", stamp)
                if od is None or mo_last is None:
                    continue
                sl = compose(mo_last, od)
                guess = compose(truth, rel(od_prev, od))                        # 직전 정답 + odom 이 말한 만큼
                truth, sc = refine(self.M, self.points(m), guess)
                od_prev = od
                scores.append(sc)
                rt, ro, rs = rel(p0, truth), rel(od0, od), rel(sl0, sl)
                rows.append((time.time() - w0, rt, ro, rs, sc))
                if time.time() - w0 - t_print >= 1.0:
                    t_print = time.time() - w0
                    self.line(rows[-1])
        for _ in range(5):
            self.drive(0.0, 0.0)
            time.sleep(0.05)
        dt = time.time() - w0
        u_slam, u_me = cpu_sec(pid) - c_slam, cpu_sec(os.getpid()) - c_me
        # 3. 요약
        print("── 끝 (멈춘 뒤 마지막 자세)")
        self.line(rows[-1])
        eo = [abs(math.degrees(wrap(r[2][2] - r[1][2]))) for r in rows]
        es = [abs(math.degrees(wrap(r[3][2] - r[1][2]))) for r in rows]
        po = [math.hypot(r[2][0] - r[1][0], r[2][1] - r[1][1]) * 100 for r in rows]
        ps = [math.hypot(r[3][0] - r[1][0], r[3][1] - r[1][1]) * 100 for r in rows]
        print(f"방향 오차 (정답 대비)  odom 끝 {eo[-1]:.1f}° · 최대 {max(eo):.1f}°  |  SLAM 끝 {es[-1]:.1f}° · 최대 {max(es):.1f}°")
        print(f"위치 오차 (정답 대비)  odom 끝 {po[-1]:.1f} cm · 최대 {max(po):.1f}  |  SLAM 끝 {ps[-1]:.1f} cm · 최대 {max(ps):.1f}")
        print(f"정답 맞춤 점수 평균 {np.mean(scores):.2f} · 최저 {min(scores):.2f} (0.5 아래면 그 순간 정답도 흐림)")
        print(f"SLAM 보정 {fixes}번 · SLAM CPU 코어 하나의 {u_slam / dt * 100:.0f}% · 이 도구 {u_me / dt * 100:.0f}% · 부하 {open('/proc/loadavg').read().split()[0]}")
        n.destroy_node()

    def line(self, r):
        t, rt, ro, rs, sc = r
        d = math.degrees
        print(f"{t:5.1f} | {d(rt[2]):+9.1f} {d(ro[2]):+7.1f} {d(rs[2]):+7.1f} | {d(wrap(ro[2] - rt[2])):+8.1f} {d(wrap(rs[2] - rt[2])):+9.1f} | "
              f"{math.hypot(ro[0] - rt[0], ro[1] - rt[1]) * 100:7.1f} / {math.hypot(rs[0] - rt[0], rs[1] - rt[1]) * 100:4.1f} cm | {sc:.2f}", flush=True)


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    M = load_map(os.path.expanduser(sys.argv[1]))
    mode = sys.argv[2]
    dur = float(sys.argv[3]) if len(sys.argv) > 3 else 30.0
    rclpy.init()
    try:
        Truth(M, mode, dur).run()
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == "__main__":
    main()
