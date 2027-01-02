#!/usr/bin/env python3
"""explore — 탐색 한 판: 집에서 나오기 → step 반복 → 지도 저장 → 집으로 들어가기. (12-14, step 위의 층)

  나오기    집(지도 원점, 앞 = +x)에서 침대를 따라 앞으로 직진 → 나온 자리 (OUT, 0)   [mover straight]
            (12-14 Jasper: "침대에 붙어서 나오면 문제가 없다". 집 앞 턱이 있어서 Nav2 대신 일직선)
  탐색      step 을 끝날 때까지 (분신 없음 = 끝) 또는 --n 발자국
  저장      map_saver → ~/maps/<이름>   (집 들어가기 전에 먼저 — 들어가다 실패해도 지도는 남음)
  들어가기  (12-15 Jasper: "집에 들어가는 건 훈련된 동작. Nav2 는 대기 자리까지만")
            대기 자리 = 집 축(집에서 앞 = +x 직선) 위에서 집과 제일 가까운 트인 칸 (전역 비용지도 < OPEN_COST)
              → 거기서는 직선 후진 한 번이면 집. 거리 제한 없음, 매번 비용지도로 고름
            [Nav2] 어디서든 → 대기 자리   [우리] 그 점 보고 돌기 + 앞으로 다가가기 → 집 쪽(180°) 보기
              → 집 축 따라 앞으로 직진 (라이다·ToF 가 앞을 봄) → 집에서 DOCK_TURN_AT 앞 → 제자리 0° → 그대로 후진 → 집 (0, 0)
              (12-15 Jasper: 눈 감고 가는 건 마지막 1 m, 그것도 방금 보고 지나온 길. 회전 자리 = wiggle ① 몸 검사로 원이 들어가나 확인.
               좁아서 못 돌면 멈추고 알림 — "전선을 치우세요" 처럼 환경을 맞춰 줄 몫으로 남김, 다른 자리 찾기 안 함)
            후진 = 나올 때 지나온 길 (12-11 규칙 안). 뒤는 안 봄 (머리 사각 + 집 뒤 벽). 부딪히면 no_progress 로 멈춤
            (12-14·15 실물: Nav2 로 '나온 자리'(침대에 붙은 곳) 를 바로 가라 했더니 부풀리기 안이라 no_path 두 번)

  지도 원점 = 출발 자리 → 로봇을 집에 놓고 nav 를 켠 뒤에 실행해야 함 (처음 자리가 (0,0,0) 에서 10 cm / 10° 넘게 다르면 거절)

  [Pi] python3 -u nodes/navigation/explore.py --out 1.40 --name room_1214
       --no-dock (탐색 후 그 자리에 멈춤) / --no-undock (이미 나와 있음) / --dock-only (지금 자리에서 들어가기만) / --n 15 / --sim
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
from wiggle import circle_clear  # noqa: E402
from step import (APPROACH_MIN, APPROACH_STOP, BROKEN, MOVE_STOP, STEP_MIN_DIST, TURN_STOP,  # noqa: E402
                  Stepper, TeeLogger, grid_of, log_paths, step_params)

UNDOCK_STOP = Stop(tol=0.03, timeout=60.0, no_progress=10.0, tilt=False, escape=False)  # 12-20 밤 tilt 끔 (발닦개). 나오기: 턱에서 10 s 못 가면 멈춤
DOCK_STOP = Stop(tol=0.03, timeout=60.0, no_progress=6.0, front=0.0, tilt=False, icp=False, escape=False)  # 12-20 밤 tilt 끔. icp 끔: 집 통로는 양옆 벽이 나란해 ICP 가 앞뒤를 못 잼 (1220i 7~8 cm 어긋남) → "마저" 가 집을 지나 더 밀었음. 들어가기 후진: 부딪히면 6 s 안에 멈춤, 뒤는 안 봄
START_TOL, START_YAW_TOL = 0.10, math.radians(10)                       # 처음 자리가 집 (0,0,0) 인지
OPEN_COST = 30                                                           # 전역 비용지도 (0~100) 이 미만 = 트인 칸 (대기 자리)
DOCK_TURN_AT = 1.0                                                       # m, 대기 자리 찾기 시작점 (나오기·들어가기 좋은 자리는 이보다 바깥)
TURN_MIN, TURN_MARGIN = 0.30, 0.03                                       # m, 돌 자리 찾기: 집에서 이만큼부터, 몸이 돌 원 여유 이 이상
                                                                         #   12-16 Jasper: "1 m 고정 말고 분신으로 돌아도 되는 자리. 가까운 쪽부터, 안 되면 넘어도"
                                                                         #   12-15 실물: 1.00 m = 침대 끝 다리 옆 (여유 −4 cm) → 멈춤. 지도로 재 보니 0.30~0.65 m +6~24 cm
WAIT_FROM, WAIT_TO, WAIT_STEP = DOCK_TURN_AT, 3.0, 0.05                  # m, 집 축 위에서 대기 자리 찾는 범위
                                                                         #   12-15 시뮬: 0.30 부터 찾았더니 주머니 안(비용 0)이 잡혀 Nav2 가 주머니까지 운전
                                                                         #   → 회전 자리보다 안쪽은 안 봄. 매번 같은 동작 (앞 직진 → 1 m 앞에서 회전 → 후진)
LOOK_MAX = 1.0                                                           # 둘러보기 자리: 걸어가는 길 이 안 (12-16 Jasper: 1.5 도 길다, 엉뚱한 데서 시작 금지)
LOOK_HERE = 0.10                                                         # 고른 자리가 이만큼 가까우면 그냥 여기서
LOOK_TURNS, LOOK_PAUSE = 4, 2.0                                          # 처음 둘러보기: 90° × 4, 멈출 때마다 s (12-15 Jasper: 비전이 침대·발닦개를 먼저 칠하게)
HOME_RUN_STOP = Stop(tol=0.03, timeout=60.0, no_progress=10.0, front=0.20)   # 집 쪽으로 앞 직진: 몸 중심 20 cm 안에 점 → blocked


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
        self.say(f"요약 — {self.st.tries.summary()}")

    # ------------------------------------------------------------------ 시작
    def start(self):
        self.t0 = self.mv.clock()
        p = self.mv.pose()
        self.say(f"처음 자리 ({p.x:+.3f}, {p.y:+.3f}, {math.degrees(p.yaw):+.1f}°) · 나온 자리 ({self.out.x:.2f}, 0)")
        if self.a.dock_only:
            return self.dock()
        if self.a.no_undock:
            return self.next_step()
        if math.hypot(p.x, p.y) > START_TOL or abs(wrap(p.yaw)) > START_YAW_TOL:
            return self.stop("처음 자리가 집 (0,0,0) 이 아님 — 집에 놓고 nav 를 다시 켜거나 --no-undock")
        # 12-15 Jasper: 나올 때도 좋은 자리를 찾아서 (들어가기 대기 자리와 같은 함수). 1.40 고정 → 발닦개 옆 비용 99 에 박혀 Nav2 가 출발 못 함
        target, c = self.find_wait()
        if target is None:
            target, c = self.out, self.cost_at(self.out.x, 0.0)
            self.say(f"집 축에 트인 칸 없음 → 예전처럼 {self.out.x:.2f} m 까지")
        blocked = [x / 100 for x in range(15, int(target.x * 100) + 1, 5) if self.cost_at(x / 100, 0.0) == 100]
        if blocked:
            return self.stop(f"집 축 {blocked[0]:.2f} m 에 막힌 칸 (비용 100) — 나가는 길을 비워 주세요")
        self.say(f"① 나오기: 침대 따라 직진 → 좋은 자리 ({target.x:.2f}, 0) 비용 {c}")
        self.mv.go(target, "straight", stop=UNDOCK_STOP, done=self.on_undocked)

    def on_undocked(self, res):
        self.say(f"나오기 {res}")
        self.mark("나오기")
        if not res.ok:
            return self.stop("못 나옴")
        if not self.a.look:                                                  # 12-16 Jasper: 기본 끔 (넓은 곳을 미리 알 수 없음 → 탐색이 꼼꼼히 닫는 쪽으로)
            return self.next_step()
        self.go_look_spot()

    # ------------------------------------------------------------------ 나오기 캡슐: 빼기 → 자리 고르기 → 가기 → 둘러보기
    def go_look_spot(self):
        c, n = self.st.look_spot(LOOK_MAX)
        p = self.mv.pose()
        if c is None or p is None:
            self.say(f"② 둘러보기 자리: {LOOK_MAX:.1f} m 안에 돌 수 있는 분신 없음 → 여기서")
            return self.look_around()
        d = math.hypot(c["x"] - p.x, c["y"] - p.y)
        self.say(f"② 둘러보기 자리: ({c['x']:+.2f}, {c['y']:+.2f}) 한 바퀴 보고 {c['gain']:.2f} m² · 길 {c['dist']:.2f} m (분신 {n}개)")
        if d < LOOK_HERE:
            return self.look_around()
        self.st.leave(lambda: self.st.drive_to(Pose2D(c["x"], c["y"], None), MOVE_STOP, self.on_look_spot))

    def on_look_spot(self, res):
        self.say(f"둘러보기 자리 {res}")
        self.mark("자리 가기")
        if not res.ok:
            self.say("못 감 → 지금 자리에서 둘러보기")
        self.look_around()

    # ------------------------------------------------------------------ 처음 둘러보기
    def look_around(self):
        """좋은 자리에서 제자리 한 바퀴 (90° × LOOK_TURNS, 멈출 때마다 LOOK_PAUSE). 몸이 돌 원이 안 들어가면 건너뜀"""
        p = self.mv.pose()
        if p is None or self.st.cost_msg is None:
            return self.next_step()
        grid, info = self.st.cost_grid()                                    # 사실 칸 (라이다·ToF·비전·위스커)
        c = circle_clear(grid, info, p.x, p.y, unknown_wall=False)
        if c < 0:
            self.say(f"② 둘러보기 건너뜀: 돌 원 여유 {c * 100:+.1f} cm")
            return self.next_step()
        self.say(f"② 둘러보기: 제자리 {LOOK_TURNS} × 90°, 멈출 때 {LOOK_PAUSE:.0f} s (돌 원 여유 {c * 100:+.1f} cm)")
        self.look_yaws = [p.yaw + math.pi / 2 * (k + 1) for k in range(LOOK_TURNS)]
        self.look_xy = (p.x, p.y)
        self.look_next()

    def look_next(self, res=None):
        if not self.look_yaws:
            self.mark("둘러보기")
            return self.next_step()
        yaw = self.look_yaws.pop(0)
        x, y = self.look_xy
        self.mv.go(Pose2D(x, y, math.atan2(math.sin(yaw), math.cos(yaw))), "turn", stop=TURN_STOP, done=self.look_pause)

    def look_pause(self, res):
        t = {}

        def go_on():
            t["timer"].cancel()
            self.look_next()
        t["timer"] = self.node.create_timer(LOOK_PAUSE, go_on)

    # ------------------------------------------------------------------ 탐색
    def next_step(self):
        self.st.step(self.on_step)

    def on_step(self, r):
        self.results.append(r)
        self.log.info("[step] " + r.line())
        if r.end or r.reason in ("no_map", "no_pose", "busy") or (self.a.n > 0 and len(self.results) >= self.a.n):
            self.mark("탐색")
            self.say(f"③ 탐색 끝 ({r.reason}) → ④ 지도 저장")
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

    # ------------------------------------------------------------------ 들어가기 (훈련된 동작)
    def cost_at(self, x, y):
        """전역 비용지도 (x, y) 값. 모르면 None"""
        cm = self.st.cost_msg
        if cm is None:
            return None
        i = int((y - cm.info.origin.position.y) / cm.info.resolution)
        j = int((x - cm.info.origin.position.x) / cm.info.resolution)
        if not (0 <= i < cm.info.height and 0 <= j < cm.info.width):
            return None
        return cm.data[i * cm.info.width + j]

    def find_wait(self):
        """집 축 (y = 0, x > 0) 위에서 집과 제일 가까운 트인 칸 (그 칸과 5 cm 바깥 칸 둘 다 비용 < OPEN_COST)"""
        n = int(round((WAIT_TO - WAIT_FROM) / WAIT_STEP))
        for k in range(n):
            x = WAIT_FROM + k * WAIT_STEP
            c0, c1 = self.cost_at(x, 0.0), self.cost_at(x + WAIT_STEP, 0.0)
            if c0 is not None and c1 is not None and 0 <= c0 < OPEN_COST and 0 <= c1 < OPEN_COST:
                return Pose2D(x, 0.0, 0.0), c0
        return None, None

    def dock(self):
        self.wait, c = self.find_wait()
        if self.wait is None:
            return self.stop(f"집 축 위 {WAIT_FROM}~{WAIT_TO} m 에 트인 칸 없음 (비용 < {OPEN_COST})")
        self.say(f"⑤ 들어가기: 대기 자리 ({self.wait.x:.2f}, 0) 비용 {c} → Nav2")
        self.st.leave(lambda: self.st.drive_to(Pose2D(self.wait.x, 0.0, None), MOVE_STOP, self.on_near))   # 12-15 비싼 곳이면 먼저 빼기, 12-16 가깝거나 뒤면 우리가

    def again(self, res):
        """12-29: 집에 가다 걸려서 탈출했으면 (자리가 바뀜) 처음부터 다시 집으로. 다섯 번까지. True = 다시 가는 중"""
        if res.ok or res.reason not in ("stuck", "tilt"):
            return False
        self.home_tries = getattr(self, "home_tries", 0) + 1
        if self.home_tries > 5:
            return False
        self.say(f"집에 가다 걸림 → 빠져나왔으니 다시 집으로 ({self.home_tries}/5)")
        self.dock()
        return True

    def on_near(self, res):
        self.say(f"대기 자리 근처 {res}")
        if self.again(res):
            return
        if not res.ok:
            return self.stop("대기 자리로 못 감")
        p = self.mv.pose()
        if math.hypot(self.wait.x - p.x, self.wait.y - p.y) <= APPROACH_MIN:
            return self.at_wait()
        line = math.atan2(self.wait.y - p.y, self.wait.x - p.x)             # 앞으로만 다가감
        self.mv.go(Pose2D(p.x, p.y, line), "turn", stop=TURN_STOP,
                   done=lambda r: self.on_at_wait(r) if r.reason in BROKEN else
                   self.mv.go(Pose2D(self.wait.x, self.wait.y, line), "straight", stop=APPROACH_STOP, done=self.on_at_wait))

    def on_at_wait(self, res):
        self.say(f"대기 자리 {res}")
        if self.again(res):
            return
        if not res.ok:
            return self.stop("대기 자리에 못 맞춤")
        self.at_wait()

    def find_turn(self):
        """돌 자리 = 집 축 위 대기 자리 ~ TURN_MIN, **대기 자리(바깥) 쪽부터** 몸이 돌 원 여유 ≥ TURN_MARGIN 인 첫 자리 (SLAM 지도, 분신 검사).
        12-20 저녁 (1220i): 집에서 가까운 쪽부터 고르면 여유 3.6 cm 자리 (0.35 m) 에서 돌다 옆으로 14 cm 끌림 → 후진 40 cm 로는
        다 못 되돌려 집에 −4.2° 비뚤게 들어감. 넓은 바깥에서 돌면 덜 끌리고, 긴 후진이 집 축으로 끌어당길 거리도 생김.
        반환: (x, 여유, 잰 줄) 또는 (None, None, 잰 줄)"""
        if not self.map_msg_ok():
            return self.wait.x, None, "지도 없음"
        grid, info = grid_of(self.st.map_msg)
        seen = []
        n = int(round((self.wait.x - TURN_MIN) / WAIT_STEP))
        for k in range(n + 1):
            x = max(self.wait.x - k * WAIT_STEP, TURN_MIN)
            c = circle_clear(grid, info, x, 0.0)
            seen.append(f"{x:.2f}:{c * 100:+.0f}")
            if c >= TURN_MARGIN:
                return x, c, " ".join(seen)
        return None, None, " ".join(seen)

    def at_wait(self):
        """대기 자리에 섬 → 돌 자리 찾기 → (대기 자리보다 안쪽이면) 집 쪽 보고 앞 직진 → 돌기 → 후진"""
        x, c, seen = self.find_turn()
        self.say(f"돌 자리 찾기 (x:여유 cm) {seen}")
        if x is None:
            return self.stop(f"집 축 {TURN_MIN:.2f}~{self.wait.x:.2f} m 에 몸이 돌 자리가 없음 — 집 앞을 비워 주세요")
        self.turn_at = Pose2D(x, 0.0, 0.0)
        self.say(f"여기서 돌면 되겠다: ({x:.2f}, 0) 여유 {'?' if c is None else f'{c * 100:+.1f}'} cm → 돌아서 후진 {x:.2f} m")
        if x >= self.wait.x - APPROACH_MIN:
            return self.face_out()                                          # 대기 자리에서 바로 돎
        self.mv.go(Pose2D(self.wait.x, 0.0, math.pi), "turn", stop=TURN_STOP, done=self.on_face_home)

    def map_msg_ok(self):
        return self.st.map_msg is not None

    def on_face_home(self, res):
        self.say(f"집 쪽 보기 {res}")
        if self.again(res):
            return
        if not res.ok:
            return self.stop("집 쪽으로 못 돎")
        self.say(f"⑥ 집 쪽으로 앞 직진 → ({self.turn_at.x:.2f}, 0)")
        self.mv.go(Pose2D(self.turn_at.x, 0.0, math.pi), "straight", stop=HOME_RUN_STOP, done=self.on_at_turn)

    def on_at_turn(self, res):
        self.say(f"회전 자리 {res}")
        if self.again(res):
            return
        if not res.ok:
            return self.stop(f"회전 자리까지 못 감 ({res.reason})")
        self.face_out()

    def face_out(self):
        self.mv.go(self.turn_at, "turn", stop=TURN_STOP, done=self.on_faced)  # 0° = 집 반대쪽 (나올 때 방향)

    def on_faced(self, res):
        self.say(f"0° 보기 {res}")
        if self.again(res):
            return
        if not res.ok:
            # 12-20 저녁 (1220h): 집 앞 회전이 끌려서 시간 초과 → 판이 집 45 cm 앞에서 멈춤. 한 번 더 돌고,
            #   그래도 안 되면 후진 직진에 맡김 (직진이 집 축을 따라 방향을 되돌림). 거기서 막히면 그때 "못 들어감"
            self.face_tries = getattr(self, "face_tries", 0) + 1
            if self.face_tries == 1:
                self.say("0° 로 못 돎 → 한 번 더")
                return self.face_out()
            self.say("0° 로 또 못 돎 → 후진 직진에 맡김 (직진이 방향을 되돌림)")
        self.say("⑦ 집 축 그대로 후진 (방금 지나온 길)")
        self.mv.go(self.home, "straight", stop=DOCK_STOP, done=self.on_home)

    def on_home(self, res):
        self.say(f"집 {res}")
        self.mark("들어가기")
        self.stop("집 도착" if res.ok else f"집 못 들어감 ({res.reason})")


def main():
    ap = argparse.ArgumentParser(description="탐색 한 판: 나오기 → step 반복 → 지도 저장 → 들어가기")
    ap.add_argument("--out", type=float, default=1.40, help="집에서 앞으로 몇 m 나올지 (발닦개 중심 앞, 11-27 지도로 1.44)")
    ap.add_argument("--name", default="room", help="지도 이름 (~/maps/<이름>_<날짜시각>)")
    ap.add_argument("--n", type=int, default=0, help="발자국 최대 (0 = 끝까지. 12-16 Jasper: 상한 말고 맴돌기를 없앨 것)")
    ap.add_argument("--look", action="store_true", help="나온 뒤 둘러보기 (12-16 기본 끔)")
    ap.add_argument("--no-undock", action="store_true")
    ap.add_argument("--no-dock", action="store_true")
    ap.add_argument("--dock-only", action="store_true", help="지금 자리에서 들어가기만 (지도 원점 = 집이어야 함)")
    ap.add_argument("--sim", action="store_true")
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node("explore", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)] if a.sim else [])
    paths = log_paths("logs/lab/explore")
    tee = TeeLogger(node.get_logger(), lambda: node.get_clock().now().nanoseconds * 1e-9, paths)
    node.get_logger = lambda: tee
    mv = Mover(node)
    st = Stepper(node, mv, step_params())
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
