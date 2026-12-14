#!/usr/bin/env python3
"""explore — 탐색 한 판: 집에서 나오기 → step 반복 → 지도 저장 → 집으로 들어가기. (12-14, step 위의 층)

  나오기    집(지도 원점, 앞 = +x)에서 침대를 따라 앞으로 직진 → 나온 자리 (OUT, 0)   [mover straight]
            (12-14 Jasper: "침대에 붙어서 나오면 문제가 없다". 집 앞 턱이 있어서 Nav2 대신 일직선)
  탐색      step 을 끝날 때까지 (분신 없음 = 끝) 또는 --n 발자국
  저장      map_saver → ~/maps/<이름>   (집 들어가기 전에 먼저 — 들어가다 실패해도 지도는 남음)
  들어가기  Nav2 로 나온 자리 근처 → 그 점을 보고 돌기 + 앞으로 다가가기 → 0° (집 반대쪽) 보기
            → 같은 직선으로 천천히 후진해서 집 (0, 0)   [후진 = 나올 때 지나온 길 → 12-11 규칙 안]
            뒤는 안 봄 (머리 사각 + 집 뒤 벽이 '막힘'으로 잡힘). 부딪히면 no_progress 로 멈춤

  지도 원점 = 출발 자리 → 로봇을 집에 놓고 nav 를 켠 뒤에 실행해야 함 (처음 자리가 (0,0,0) 에서 10 cm / 10° 넘게 다르면 거절)

  [Pi] python3 -u nodes/navigation/explore.py --out 1.40 --name room_1214
       --no-dock (탐색 후 그 자리에 멈춤) / --no-undock (이미 나와 있음) / --n 15 / --sim
  출력 = 화면 + logs/lab/explore/step_<시각>.log + last.log
"""
import argparse
import math
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nbv  # noqa: E402
from mover import Mover, Pose2D, Stop, wrap  # noqa: E402
from step import (APPROACH_MIN, APPROACH_STOP, MOVE_STOP, STEP_MIN_DIST, TURN_STOP,  # noqa: E402
                  Stepper, TeeLogger, log_paths)

UNDOCK_STOP = Stop(tol=0.03, timeout=60.0, no_progress=10.0)            # 나오기: 턱에서 10 s 못 가면 멈춤
DOCK_STOP = Stop(tol=0.03, timeout=60.0, no_progress=6.0, front=0.0)    # 들어가기 후진: 부딪히면 6 s 안에 멈춤, 뒤는 안 봄
START_TOL, START_YAW_TOL = 0.10, math.radians(10)                       # 처음 자리가 집 (0,0,0) 인지


class Explore:
    def __init__(self, node, mv, st, a):
        self.node, self.mv, self.st, self.a = node, mv, st, a
        self.log = node.get_logger()
        self.out = Pose2D(a.out, 0.0, 0.0)
        self.home = Pose2D(0.0, 0.0, 0.0)
        self.results = []
        self.done = False
        self.t0 = None
        self.times = {}

    def say(self, text):
        self.log.info(f"[explore] {text}")

    def mark(self, name):
        """구간 길이 (앞 구간 끝 → 지금). 12-14 첫 판은 시작부터 누적으로 찍었음"""
        now = self.mv.clock() - self.t0
        self.times[name] = now - sum(self.times.values())

    def stop(self, why):
        self.say(f"멈춤: {why}")
        self.summary()
        self.done = True

    def summary(self):
        known = self.results[-1].known if self.results else 0.0
        total = sum(r.chosen.get("dist", 0.0) for r in self.results)
        marks = " · ".join(f"{k} {v:.1f} s" for k, v in self.times.items())
        self.say(f"요약 — 발자국 {len(self.results)} · 고른 길 합 {total:.2f} m · 아는 넓이 {known:.2f} m² · {marks}")

    # ------------------------------------------------------------------ 시작
    def start(self):
        self.t0 = self.mv.clock()
        p = self.mv.pose()
        self.say(f"처음 자리 ({p.x:+.3f}, {p.y:+.3f}, {math.degrees(p.yaw):+.1f}°) · 나온 자리 ({self.out.x:.2f}, 0)")
        if self.a.no_undock:
            return self.next_step()
        if math.hypot(p.x, p.y) > START_TOL or abs(wrap(p.yaw)) > START_YAW_TOL:
            return self.stop("처음 자리가 집 (0,0,0) 이 아님 — 집에 놓고 nav 를 다시 켜거나 --no-undock")
        self.say("① 나오기: 침대 따라 직진")
        self.mv.go(self.out, "straight", stop=UNDOCK_STOP, done=self.on_undocked)

    def on_undocked(self, res):
        self.say(f"나오기 {res}")
        self.mark("나오기")
        if not res.ok:
            return self.stop("못 나옴")
        self.next_step()

    # ------------------------------------------------------------------ 탐색
    def next_step(self):
        self.st.step(self.on_step)

    def on_step(self, r):
        self.results.append(r)
        self.log.info("[step] " + r.line())
        if r.end or r.reason in ("no_map", "no_pose", "busy") or len(self.results) >= self.a.n:
            self.mark("탐색")
            self.say(f"② 탐색 끝 ({r.reason}) → ③ 지도 저장")
            self.save_map()
            if self.a.no_dock:
                return self.stop("--no-dock: 여기서 멈춤")
            return self.dock()
        self.next_step()

    def save_map(self):
        path = Path.home() / "maps" / f"{self.a.name}_{time.strftime('%m%d_%H%M')}"
        path.parent.mkdir(parents=True, exist_ok=True)
        cmd = ["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", str(path),
               "--ros-args", "-p", "save_map_timeout:=10.0"]
        if self.a.sim:
            cmd += ["-p", "use_sim_time:=true"]
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=40)
            ok = Path(str(path) + ".yaml").exists()
            self.say(f"지도 저장 {'됨' if ok else '실패'}: {path}.yaml" + ("" if ok else f" | {r.stderr.strip()[-200:]}"))
        except Exception as e:                                               # 저장 실패해도 집에는 감
            self.say(f"지도 저장 실패: {e}")
        self.mark("저장")

    # ------------------------------------------------------------------ 들어가기
    def dock(self):
        self.say("④ 들어가기: Nav2 로 나온 자리 근처")
        self.mv.go(Pose2D(self.out.x, self.out.y, None), "nav2", stop=MOVE_STOP, done=self.on_near)

    def on_near(self, res):
        self.say(f"근처 {res}")
        if not res.ok:
            return self.stop("나온 자리 근처로 못 감")
        p = self.mv.pose()
        if math.hypot(self.out.x - p.x, self.out.y - p.y) <= APPROACH_MIN:
            return self.face_out()
        line = math.atan2(self.out.y - p.y, self.out.x - p.x)               # 앞으로만 다가감
        self.mv.go(Pose2D(p.x, p.y, line), "turn", stop=TURN_STOP,
                   done=lambda r: self.mv.go(Pose2D(self.out.x, self.out.y, line), "straight",
                                             stop=APPROACH_STOP, done=self.on_at_out))

    def on_at_out(self, res):
        self.say(f"나온 자리 {res}")
        if not res.ok:
            return self.stop("나온 자리에 못 맞춤")
        self.face_out()

    def face_out(self):
        self.mv.go(self.out, "turn", stop=TURN_STOP, done=self.on_faced)    # 0° = 집 반대쪽 (나올 때 방향)

    def on_faced(self, res):
        self.say(f"0° 보기 {res}")
        if not res.ok:
            return self.stop("0° 로 못 돎")
        self.say("⑤ 후진으로 집까지 (지나온 길)")
        self.mv.go(self.home, "straight", stop=DOCK_STOP, done=self.on_home)

    def on_home(self, res):
        self.say(f"집 {res}")
        self.mark("들어가기")
        self.stop("집 도착" if res.ok else f"집 못 들어감 ({res.reason})")


def main():
    ap = argparse.ArgumentParser(description="탐색 한 판: 나오기 → step 반복 → 지도 저장 → 들어가기")
    ap.add_argument("--out", type=float, default=1.40, help="집에서 앞으로 몇 m 나올지 (발닦개 중심 앞, 11-27 지도로 1.44)")
    ap.add_argument("--name", default="room", help="지도 이름 (~/maps/<이름>_<날짜시각>)")
    ap.add_argument("--n", type=int, default=20, help="발자국 최대")
    ap.add_argument("--no-undock", action="store_true")
    ap.add_argument("--no-dock", action="store_true")
    ap.add_argument("--sim", action="store_true")
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node("explore", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)] if a.sim else [])
    paths = log_paths("logs/lab/explore")
    tee = TeeLogger(node.get_logger(), lambda: node.get_clock().now().nanoseconds * 1e-9, paths)
    node.get_logger = lambda: tee
    mv = Mover(node)
    st = Stepper(node, mv, nbv.P(min_dist=STEP_MIN_DIST))
    ex = Explore(node, mv, st, a)
    node.get_logger().info(f"[explore] 기록 파일: {paths[0]} — 지도·비용지도·스캔·위치 기다리는 중")

    state = {"started": False}

    def kick():
        if not state["started"] and mv.clock() > 0 and st.ready and mv.pose() is not None:
            state["started"] = True
            ex.start()
    node.create_timer(0.5, kick)
    try:
        while rclpy.ok() and not ex.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        mv.drive(0.0, 0.0)
        if mv.busy:
            mv.cancel("canceled")
            for _ in range(20):
                rclpy.spin_once(node, timeout_sec=0.1)
                if not mv.busy:
                    break
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
