#!/usr/bin/env python3
"""gyro_learner — SLAM 이 브리지를 가르치는 "빨간 화살표" (12-17, Jasper 와).

  왜: 자이로가 정지 땐 맞는데 모터가 돌 때만 약 +0.25 °/s 쏠림 (12-16 정답 지도 측정). 탐색 6 분에 odom 방향 89°.
      SLAM 은 그만큼 map→odom 으로 계속 메꿨지만 (고치는 고리), 브리지한테 "너 쏠려" 라고 알려주지 않음 (배우는 고리 없음)
      → odom 좌표에서 도는 지역 costmap·물체 추적이 무너짐.
  어떻게: 움직이는 동안 map→odom 방향이 얼마나 꾸준히 변하나 = SLAM 이 메꾸는 속도 = 자이로 쏠림.
      움직인 시간 WINDOW 초마다 그 속도를 재서 보정값을 GAIN 만큼만 따라감 (SLAM 보정도 가끔 틀리니까 한 번에 다 안 믿음).
      → /gyro/motion_fix (rad/s, std_msgs/Float32) → 브리지가 바퀴가 돌 때만 자이로 각속도에 더함.
      배운 값은 ~/scr_logs/gyro_fix.json 에 남겨서 다음에 켤 때 이어서 씀.
  map→odom 의 정의: 진짜 방향 θ − odom 방향 φ. 이게 초당 r 씩 커지면 odom 이 r 만큼 덜 돌았다고 믿는 것 → w 에 +r.
  안 믿는 것: 한 번에 JUMP 넘게 튄 보정 (루프 클로징·잘못 맞춤), 보정값 ±1 °/s 넘는 것.

  두 번째 선생님 (12-17): mover 가 회전을 끝낼 때마다 직전·직후 스캔끼리 맞춘 ICP 각도를 보냄 (/gyro/turn_check).
      (ICP − odom) ÷ 회전 시간 = 그 회전 동안의 쏠림. SLAM 보다 빠르고 지도 품질과 상관없음 → TURN_GAIN 만큼 바로 따라감.
      둘 다 같은 꼴 ("진짜 − odom" 이 초당 얼마) 이라 같은 보정값을 같이 고침.
      12-20 실물: 회전 한 번의 잡음(±0.7°)이 쏠림(6 s 에 ~1.1°)과 비슷 → 튀는 한 번(2.9°)에 보정값이 0.14 → 0.30 으로 끌려감.
      → 회전마다 "그때 보정값 + 남은 쏠림" = 자이로의 진짜 쏠림 추정을 쌓고, 최근 TURN_N 번의 중앙값 쪽으로 따라감 (튀는 한 번은 무시됨).

  [Pi] python3 -u nodes/system/gyro_learner.py            (explore_all.sh 가 켬)
"""
import json
import math
import statistics
import time
from collections import deque
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformListener

WINDOW = 30.0                   # s, 움직인 시간 이만큼 모이면 한 번 배움
GAIN = 0.6                      # 잰 쏠림의 이만큼만 보정값에 더함
JUMP = math.radians(3.0)        # 한 번에 이보다 크게 바뀐 map→odom 은 안 셈 (쏠림이 아니라 튐)
FIX_MAX = math.radians(1.0)     # rad/s, 보정값 상한 (브리지도 같은 상한)
TURN_GAIN = 0.3                 # 회전 한 번의 ICP 답은 이만큼만 따라감
TURN_MIN = math.radians(20)     # 이보다 작은 회전은 안 씀 (짧으면 잡음이 큼)
TURN_N = 5                      # 최근 이만큼 회전의 중앙값 (12-20)
AFTER = 1.5                     # s, 멈춘 뒤에도 이만큼은 움직임으로 침 (SLAM 보정이 늦게 옴)
SAVE = Path.home() / "scr_logs" / "gyro_fix.json"


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class GyroLearner(Node):
    def __init__(self):
        super().__init__("gyro_learner")
        self.buf = Buffer()
        TransformListener(self.buf, self)
        self.pub = self.create_publisher(Float32, "gyro/motion_fix", 10)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(String, "gyro/turn_check", self.on_turn, 10)
        self.fix = 0.0
        try:
            self.fix = float(json.loads(SAVE.read_text())["fix"])
            self.get_logger().info(f"[gyro] 이어서: 보정값 {math.degrees(self.fix):+.3f} °/s ({SAVE})")
        except Exception:
            self.get_logger().info("[gyro] 처음: 보정값 0")
        self.turns = deque(maxlen=TURN_N)        # 회전마다 진짜 쏠림 추정 (rad/s) = 그때 보정값 + 남은 쏠림
        self.moved_t = -1e9
        self.prev = None                         # 직전 map→odom 방향
        self.acc, self.span, self.jumps = 0.0, 0.0, 0
        self.last = time.monotonic()
        self.create_timer(0.1, self.tick)
        self.create_timer(1.0, self.send)

    def on_odom(self, m):
        if abs(m.twist.twist.linear.x) > 0.005 or abs(m.twist.twist.angular.z) > 0.02:
            self.moved_t = time.monotonic()

    def on_turn(self, msg):
        try:
            j = json.loads(msg.data)
            odom, real, dur = float(j["odom"]), float(j["icp"]), float(j["dur"])
        except Exception:
            return
        if abs(real) < TURN_MIN or dur < 1.0:
            return
        r = wrap(real - odom) / dur                 # rad/s, + = odom 이 덜 돌았다고 믿음 (지금 보정값을 넣고도 남은 것)
        self.turns.append(self.fix + r)             # 자이로의 진짜 쏠림 추정
        med = statistics.median(self.turns)
        old = self.fix
        self.fix = max(-FIX_MAX, min(FIX_MAX, self.fix + TURN_GAIN * (med - self.fix)))
        self.get_logger().info(
            f"[gyro] 회전 {math.degrees(real):+.1f}° (odom {math.degrees(odom):+.1f}°, {dur:.1f} s, ICP) → 남은 쏠림 {math.degrees(r):+.3f} °/s "
            f"· 최근 {len(self.turns)}번 중앙값 {math.degrees(med):+.3f} → 보정값 {math.degrees(old):+.3f} → {math.degrees(self.fix):+.3f} °/s")
        self.send()
        self.save()

    def save(self):
        try:
            SAVE.parent.mkdir(parents=True, exist_ok=True)
            SAVE.write_text(json.dumps({"fix": self.fix, "t": time.time()}))
        except Exception:
            pass

    def send(self):
        self.pub.publish(Float32(data=float(self.fix)))

    def tick(self):
        now = time.monotonic()
        dt, self.last = now - self.last, now
        try:
            q = self.buf.lookup_transform("map", "odom", Time()).transform.rotation
        except Exception:
            return
        d = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.prev is None:
            self.prev = d
            return
        inc, self.prev = wrap(d - self.prev), d
        if now - self.moved_t > AFTER:          # 서 있음 → 안 셈
            return
        self.span += dt
        if abs(inc) > JUMP:
            self.jumps += 1
        else:
            self.acc += inc
        if self.span >= WINDOW:
            self.learn()

    def learn(self):
        r = self.acc / self.span                 # rad/s, SLAM 이 메꾼 속도 = 자이로 쏠림 (+ = odom 이 덜 돎)
        old = self.fix
        self.fix = max(-FIX_MAX, min(FIX_MAX, self.fix + GAIN * r))
        self.get_logger().info(
            f"[gyro] 움직인 {self.span:.0f} s 동안 SLAM 이 {math.degrees(self.acc):+.1f}° 메꿈 (튄 것 {self.jumps}번 뺌) "
            f"→ 남은 쏠림 {math.degrees(r):+.3f} °/s → 보정값 {math.degrees(old):+.3f} → {math.degrees(self.fix):+.3f} °/s")
        self.acc, self.span, self.jumps = 0.0, 0.0, 0
        self.send()
        self.save()


def main():
    rclpy.init()
    n = GyroLearner()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
