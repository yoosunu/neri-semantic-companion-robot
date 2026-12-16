#!/usr/bin/env python3
"""[Pi] 간단한 움직임을 직접 넣고 SLAM 이 얼마나 자주·얼마나 고치는지, 얼마나 먹는지 보기 (12-16 Jasper).
Nav2·mover 안 씀. /cmd_vel 에 바로 (브리지가 받음). 방 가운데 트인 곳에서.

  python3 -u tools/bench/slam_watch.py spin        # 제자리 한 바퀴 (0.25 rad/s, 약 25 s)
  python3 -u tools/bench/slam_watch.py shuttle     # 앞으로 30 cm → 뒤로 30 cm (0.07 m/s)

찍는 것:
  보정 = map→odom 이 바뀐 순간마다 (언제, 얼마나). SLAM 이 스캔을 맞춰 고칠 때만 바뀜
  odom = 브리지가 믿는 움직임 합계
  SLAM CPU = 움직이는 동안 SLAM 프로세스가 쓴 CPU (% = 코어 하나 기준)
"""
import math
import os
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def cpu_sec(pid):
    """프로세스가 지금까지 쓴 CPU 초 (/proc, 사용자 + 커널)"""
    f = open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()
    return (int(f[11]) + int(f[12])) / os.sysconf("SC_CLK_TCK")


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "spin"
    plan = {"spin": [(0.0, 0.25, 2 * math.pi / 0.25)],                       # (v, w, 초)
            "shuttle": [(0.07, 0.0, 0.30 / 0.07), (0.0, 0.0, 1.0), (-0.07, 0.0, 0.30 / 0.07)]}[mode]
    pid = int(subprocess.run(["pgrep", "-f", "async_slam"], capture_output=True, text=True).stdout.split()[0])

    rclpy.init()
    n = rclpy.create_node("slam_watch")
    buf = Buffer()
    TransformListener(buf, n)
    pub = n.create_publisher(TwistStamped, "cmd_vel", 10)

    def tf(a, b):
        try:
            t = buf.lookup_transform(a, b, Time())
            return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)
        except Exception:
            return None

    t_end = time.time() + 5
    while (tf("map", "odom") is None or tf("odom", "base_footprint") is None) and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    mo0, od0 = tf("map", "odom"), tf("odom", "base_footprint")
    if mo0 is None or od0 is None:
        sys.exit("TF 없음 (nav 켜져 있나?)")
    c0, w0 = cpu_sec(pid), time.time()
    print(f"[{mode}] 시작. map→odom ({mo0[0]:+.3f}, {mo0[1]:+.3f}, {math.degrees(mo0[2]):+.2f}°)", flush=True)

    last, fixes, t0 = mo0, [], time.time()
    odom_turn, prev_yaw = 0.0, od0[2]

    def watch():
        nonlocal last, odom_turn, prev_yaw
        mo, od = tf("map", "odom"), tf("odom", "base_footprint")
        if od:
            odom_turn += math.atan2(math.sin(od[2] - prev_yaw), math.cos(od[2] - prev_yaw))
            prev_yaw = od[2]
        if mo and (abs(mo[0] - last[0]) > 1e-4 or abs(mo[1] - last[1]) > 1e-4 or abs(mo[2] - last[2]) > 1e-4):
            dyaw = math.degrees(math.atan2(math.sin(mo[2] - last[2]), math.cos(mo[2] - last[2])))
            dxy = math.hypot(mo[0] - last[0], mo[1] - last[1]) * 100
            fixes.append((time.time() - t0, dxy, dyaw))
            last = mo

    try:
        for v, w, dur in plan + [(0.0, 0.0, 3.0)]:                          # 마지막 3 s 는 멈춘 채 지켜봄
            te = time.time() + dur
            while time.time() < te:
                m = TwistStamped()
                m.header.stamp = n.get_clock().now().to_msg()
                m.header.frame_id = "base_footprint"
                m.twist.linear.x, m.twist.angular.z = v, w
                pub.publish(m)
                rclpy.spin_once(n, timeout_sec=0.05)
                watch()
    except KeyboardInterrupt:
        pass
    for _ in range(5):                                                       # 확실히 세움
        pub.publish(TwistStamped())
        time.sleep(0.05)

    dt = time.time() - w0
    used = cpu_sec(pid) - c0
    od1 = tf("odom", "base_footprint")
    print(f"보정 {len(fixes)}번 (움직인 {dt:.0f} s 동안, 초당 {len(fixes) / dt:.1f}번)")
    for t, dxy, dyaw in fixes[:12]:
        print(f"  {t:5.1f} s  위치 {dxy:4.1f} cm  방향 {dyaw:+5.2f}°")
    if len(fixes) > 12:
        print(f"  … (+{len(fixes) - 12}번)")
    tot = sum(f[2] for f in fixes)
    print(f"odom 이 믿는 회전 {math.degrees(odom_turn):+.1f}° · 이동 {math.hypot(od1[0] - od0[0], od1[1] - od0[1]) * 100:.1f} cm (출발점 기준)")
    print(f"SLAM 이 고친 방향 합 {tot:+.2f}° → 로봇이 믿는 최종 회전 {math.degrees(odom_turn) + tot:+.1f}°")
    print(f"SLAM CPU {used:.1f} 초 / {dt:.0f} 초 = 코어 하나의 {used / dt * 100:.0f}% · 부하 {open('/proc/loadavg').read().split()[0]}")
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
