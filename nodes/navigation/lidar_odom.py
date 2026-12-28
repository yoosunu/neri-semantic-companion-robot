#!/usr/bin/env python3
"""lidar_odom — 라이다로 재는 odom (12-20, Jasper 와). 바퀴·자이로 대신 스캔끼리 맞춘 움직임이 /odom + TF odom→base_footprint.

  왜 (12-20 실측, tools/bench/icp_check.py --map, 정답 지도 대비):
      저속 스키드 스티어 곡선 90° 마다 odom(자이로) 방향이 늘 반시계로 ~5° (평균 5.0°, 최대 5.5°) — 곡선 중 자이로가 ~0.8 °/s 쏠림.
      제자리 회전 0.18 °/s, 직진 0.2 °/s 와 달라 하나의 보정값(gyro_learner)으로는 못 맞춤. 같은 곡선에서 ICP 는 0.58°.
      그 틀린 odom 을 SLAM·Nav2·물체 추적·costmap 이 다 받아서 → 겹친 벽, 의자·침대 "옮겨짐/없음" 오판 (12-20 탐색).
      Jasper: "저속이면 엄청 미끄러짐. 틀어지는 게 당연 → 다른 방식(라이다)으로 확신해야".
  어떻게:
      스캔마다 (10 Hz) 기준 스캔과 점-선 ICP (nodes/navigation/icp.py) → 이 스캔 때 몸 자세.
        첫 추측 = 지난 스캔 자세 + 그 뒤 바퀴 odom 움직임 (/wheel_odom, 브리지 v10).
        기준은 10 cm / 5° 움직였거나 장면이 많이 바뀌면 (짝 비율↓) 갈음 — 매 스캔 이어 붙이면 작은 오차가 쌓임.
        통로 ("앞뒤/옆 모름") → 위치는 바퀴, 방향은 라이다. 못 믿음 → 바퀴 움직임으로 이어감 (그리고 기준 갈음).
      스캔 사이 (바퀴 odom 20 Hz 마다) = 마지막 스캔 자세 + 그 뒤 바퀴 움직임 → /odom, TF (Nav2 제어 주기용).
      속도(twist) 는 바퀴 odom 것을 그대로 (움직이나/멈췄나 판단용).
  12-20 밤 실물: ICP 와 TF 를 한 줄(스레드)에서 하니 ICP 가 늦으면 (평균 20~58 ms, 한 번 413 ms) 그동안 TF 가 끊김 →
      SLAM·costmap·Nav2·mover 가 "그 시각 위치 없음" (extrapolation) → 길 없음·회전 과다·no_pose 로 탐색 멈춤.
      → ICP 는 작업 스레드 (가장 최근 스캔만, 바쁘면 건너뜀), TF 는 바퀴 odom 이 올 때마다 마지막 결과로 바로 냄.
  스캔 휨 펴기: 12-28 부터 /scan_deskew 를 받음 (scan_gate.py 가 폄).  안 하는 것 (나중): 기울었을 때 멈추기.
  켜기: robot.launch.py odom_source:=lidar (브리지 odom_topic=wheel_odom, publish_tf=false + 이 노드)
  계산 부분: lidar_odom_core.py (시험: tests/lidar_odom_sim.py)
"""
import math
import os
import sys
import threading
import time
from collections import deque

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import icp  # noqa: E402
import lidar_odom_core as core  # noqa: E402

LASER_X = 0.078          # m, 라이다는 몸 중심 앞 7.8 cm (mover.py 와 같게, 11-18 실측)
LASER_YAW = math.pi      # 라이다가 뒤집혀 달림 (URDF laser_yaw)
HIST = 3.0               # s, 바퀴 odom 기록 (스캔은 ~0.22 s 늦게 옴)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class LidarOdomNode(Node):
    def __init__(self):
        super().__init__("lidar_odom")
        self.lo = core.LidarOdom()
        self.hist = deque()                          # (시각 s, 바퀴 자세)
        self.pub = self.create_publisher(Odometry, "odom", 10)
        self.tfb = TransformBroadcaster(self)
        self.create_subscription(Odometry, "wheel_odom", self.on_wheel, 20)
        # 12-28 규칙 1 (docs/design/sensor-rules.md): 편 스캔을 받음. 안 편 /scan 은 회전 한 번에 방향이 중간 0.38°, 최대 2.6° 틀림
        #   (12-20 녹화 회전 23 번, 합 979° 재계산: 오차 합 7.4° → 편 스캔 0.2°). 펴는 곳은 scan_gate 하나 (robot.launch 가 같이 켬)
        self.create_subscription(LaserScan, "scan_deskew", self.on_scan, qos_profile_sensor_data)
        self.t_icp, self.n_old_scan, self.n_skip = [], 0, 0
        self.job = None                              # (몸 좌표 점, 바퀴 자세) — 작업 스레드가 가져갈 가장 최근 스캔
        self.job_cv = threading.Condition()
        threading.Thread(target=self.worker, daemon=True).start()
        self.wheel_last = None
        self.n_reported = 0                          # 지난 보고 때까지 처리한 스캔 수
        self.create_timer(10.0, self.report)
        self.get_logger().info("[lodom] 시작: /wheel_odom + /scan_deskew → /odom, TF odom→base_footprint")

    def on_wheel(self, m):
        t = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        p = m.pose.pose
        w = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.hist.append((t, w))
        while self.hist and self.hist[0][0] < t - HIST:
            self.hist.popleft()
        self.wheel_last = w
        x, y, th = self.lo.now(w)
        out = Odometry()
        out.header.stamp, out.header.frame_id, out.child_frame_id = m.header.stamp, "odom", "base_footprint"
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
        out.twist = m.twist
        self.pub.publish(out)
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = m.header.stamp, "odom", "base_footprint"
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(th / 2), math.cos(th / 2)
        self.tfb.sendTransform(tf)

    def wheel_at(self, t):
        """스캔 시각의 바퀴 자세 (앞뒤 기록 사이를 이음)"""
        h = self.hist
        if not h or t < h[0][0]:
            return None
        if t >= h[-1][0]:
            return h[-1][1]
        for (t0, a), (t1, b) in zip(h, list(h)[1:]):
            if t0 <= t <= t1:
                f = (t - t0) / max(t1 - t0, 1e-6)
                return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), a[2] + f * core.wrap(b[2] - a[2]))
        return h[-1][1]

    def on_scan(self, m):
        t = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        w = self.wheel_at(t)
        if w is None:
            self.n_old_scan += 1
            return
        pts = icp.to_body(m.ranges, m.angle_min, m.angle_increment, LASER_X, LASER_YAW)
        with self.job_cv:                            # 12-20: 계산은 작업 스레드. 아직 못 가져간 스캔이 있으면 새 것으로 바꿈 (건너뜀)
            if self.job is not None:
                self.n_skip += 1
            self.job = (pts, w)
            self.job_cv.notify()

    def worker(self):
        while rclpy.ok():
            with self.job_cv:
                while self.job is None and rclpy.ok():
                    self.job_cv.wait(0.5)
                job, self.job = self.job, None
            if job is None:
                continue
            t0 = time.monotonic()
            try:
                self.lo.on_scan(*job)
            except Exception as e:                   # noqa: BLE001 — 한 장 실패로 odom 이 멈추면 안 됨
                self.get_logger().error(f"[lodom] ICP 예외 (이 스캔 건너뜀): {e}")
            self.t_icp.append(time.monotonic() - t0)

    def report(self):
        lo = self.lo
        if lo.n == 0:
            self.get_logger().warn(f"[lodom] /scan_deskew 아직 없음 (바퀴 기록 {len(self.hist)}개, 너무 옛 스캔 {self.n_old_scan})")
            return
        if lo.n == self.n_reported:                  # 12-28: 편 스캔이 끊기면 조용히 바퀴로만 감 → 크게 알림
            self.get_logger().error("[lodom] 10 s 동안 /scan_deskew 가 안 옴 → 바퀴 odom 으로만 가는 중. scan_gate 가 살아 있나 확인")
        self.n_reported = lo.n
        t = list(self.t_icp)
        ms = 1000 * sum(t) / max(1, len(t))
        mx = 1000 * max(t) if t else 0.0
        d = ""
        if self.wheel_last is not None and lo.pose is not None:
            p = lo.now(self.wheel_last)
            d = (f" · 바퀴 odom 과 차이 {math.hypot(p[0] - self.wheel_last[0], p[1] - self.wheel_last[1]) * 100:.1f} cm "
                 f"{math.degrees(core.wrap(p[2] - self.wheel_last[2])):+.1f}°")
        self.get_logger().info(f"[lodom] 스캔 {lo.n} · 믿음 {lo.n_ok} · 통로 {lo.n_weak} · 기준 갈음 {lo.n_key} · "
                               f"ICP 평균 {ms:.0f} ms 최대 {mx:.0f} ms · 건너뜀 {self.n_skip}{d}")
        self.t_icp.clear()
        self.n_skip = 0


def main():
    rclpy.init()
    n = LidarOdomNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == "__main__":
    main()
