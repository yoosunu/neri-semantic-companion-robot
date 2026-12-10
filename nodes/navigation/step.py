#!/usr/bin/env python3
"""step — 한 발자국. ① 보기 → ② 고르기 → ③ 가기 → ④ 결과 → ⑤ 지도 기다리기 → StepResult. (12-10, Jasper 설계)

mover 가 "한 번 가기"였다면 step 은 "한 번 가고 나서 판단하기"까지. 탐색 전체(반복·끝내기·집 가기)는 이 위에 얹을 것.

  ① 보기      지금 SLAM 지도 + Nav2 비용지도 → 분신 세우기 (아는 빈칸 25 cm 격자, 벽·가구에서 떨어진 칸) → 분신마다 보고
  ② 고르기    보고 × (1 − 깎기)^거리 1등. 문턱·걸음 대비 수확·서 봤던 자리 거르기. 없으면 "끝" (end=True)
  ③ 가기      Nav2 로 근처까지 → (남은 거리 > APPROACH_MIN 이면) 목표 쪽으로 돌기 + straight 로 정확히 다가가기
              → 제일 잘 보이는 방향으로 돌기. Nav2 는 위치만, 마지막 20 cm 와 방향은 우리가 (12-10 Jasper: "핸들 뺏기")
              (Nav2 도착 기준 0.20 m → 매번 15~20 cm 덜 감. 방향은 안 봄 (yaw 허용 180°) → 고른 방향에서 15~56° 틀어짐.
               뒤 50° 가 안 보이니 방향이 중요. Nav2 에 방향을 보게 하면 실물에서 목표 앞 4분 헤맨 적 있음 → 방향은 turn)
  ④ 결과      mover 의 이유 + 실제로 새로 알게 된 넓이 + 배우기 (보일 줄 알았는데 안 보인 칸)
  ⑤ 보기      도착 뒤 진짜 스캔 SCANS_AFTER 장 (≈0.2 s) 을 받아 지도에 직접 그림. SLAM 은 안 기다림.
              (12-10 Jasper: "이동 한 번 하고 그때 보이는 걸 받으면 된다". SLAM 은 15~50 cm 움직여야 스캔을 넣고 /map 은 5 s 마다
               → 예전 탐색기 7 s 기다림 · 탐색 시간 51 %. SLAM 은 뒤에서 정확한 장기 지도를 만들고, 판단은 SLAM 지도 + 우리 스캔)

판단은 전부 nbv.py (시험대 tools/lab/nbv_lab.py 와 같은 코드). 이 파일은 배관: 지도 받기, mover 연결, 기다리기, 기록.

  [VM] X=-0.45 Y=1.05 GUI=false WORLD=room_1127 robot up slam
  [VM] python3 tools/sim/room_pub.py "Claude outputs/room_1127/room_at_1150.json" --sim --start -0.45 1.05
  [VM] python3 nodes/navigation/step.py --sim            # 한 발자국 하고 끝 (결과 줄 출력)
  [VM] python3 nodes/navigation/step.py --sim --n 6      # 여섯 발자국 (끝이면 먼저 멈춤)
  출력은 화면 + logs/lab/step/step_<시각>.log + logs/lab/step/last.log (Claude 가 바로 읽음. 12-10: VM 클립보드가 시뮬 뒤 끊김)
"""
import argparse
import math
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nbv  # noqa: E402
from mover import LASER_X, LASER_YAW, Mover, Pose2D, Stop  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402

SCANS_AFTER = 2          # 도착 뒤 이만큼 스캔을 받으면 ⑤ 끝 (10 Hz → 0.2 s). 첫 장은 멈추는 중일 수 있어서 2장
SCAN_WAIT = 2.0          # s, 스캔이 안 오면 이만큼만 기다리고 넘어감
STEP_MIN_DIST = 0.30     # m, step 의 nbv.P.min_dist (Nav2 도착 기준 0.20 m + 여유)
VIEWS_KEEP = 30          # 우리가 직접 그릴 '도착 스캔' 몇 장까지 기억 (SLAM 이 아직 안 넣었을 수 있어서 매번 다시 그림)
ALLOWED_COST = 99        # Nav2 전역 비용지도 이 이상인 칸에는 분신을 안 세움 (99 = 몸 닿음, 100 = 장애물·가구 semantic)
                         #   비용지도의 회색(−1)은 막지 않음: 12-10 시뮬에서 비용지도가 SLAM 지도보다 늦게 따라와
                         #   SLAM 빈칸 1890 중 비용지도 빈칸 831 → 회색까지 막으니 분신 1개. 빈칸·벽 판단은 SLAM 지도(safe_cells)가 함
OCC_THRESH = 50          # OccupancyGrid 값 이 이상 = 벽 (slam_toolbox 는 0 / 100 / −1)
MOVE_STOP = Stop(timeout=90.0, no_progress=30.0)
TURN_STOP = Stop(timeout=20.0, no_progress=10.0, yaw_tol=math.radians(5))    # 도착 뒤 방향 맞추기 (5° 안)
APPROACH_MIN = 0.05      # m, Nav2 도착 뒤 목표까지 이보다 멀면 우리가 다가감
APPROACH_STOP = Stop(tol=0.03, timeout=15.0, no_progress=8.0, front=0.20)  # straight 다가가기 (몸 중심 20 cm 안에 점 → blocked)
BODY_R = 0.15            # m, 로봇이 서 있는 자리 = 무조건 빈칸 (몸이 있는 곳에 장애물이 있을 리 없음. Nav2 의 footprint clearing 과 같은 생각)
                         #   12-10: 시뮬에서 팬틸트 머리가 로봇 바로 뒤 벽으로 찍혀 분신 0개였음


@dataclass
class StepResult:
    n: int                                   # 몇 번째 발자국
    end: bool = False                        # 더 갈 데 없음 (탐색 끝 후보)
    reason: str = ""                         # picked / no_candidate / no_map / no_pose / mover 이유
    n_cands: int = 0
    n_pass: int = 0
    chosen: dict = field(default_factory=dict)   # x, y, yaw, gain(보고), dist, util
    move: object = None                      # mover Result (nav2)
    approach: object = None                  # mover Result (마지막 다가가기 straight). 안 했으면 None
    turn: object = None                      # mover Result (도착 뒤 방향 맞추기). 안 했으면 None
    actual: float = 0.0                      # m², 이번에 새로 알게 된 넓이
    new_unseen: float = 0.0                  # m², 이번에 '볼 수 없음'이 된 넓이
    known: float = 0.0                       # m², 지금 아는 넓이
    t_think: float = 0.0                     # s, ①② 계산
    t_move: float = 0.0                      # s, ③
    t_settle: float = 0.0                    # s, ⑤ (스캔 받기)
    end_pose: tuple = None                   # 다 끝난 자리 (x, y, yaw)

    def line(self):
        if self.end or not self.chosen:
            return f"{self.n:>2} 끝: {self.reason} (분신 {self.n_cands}, 통과 {self.n_pass}) · 아는 넓이 {self.known:.2f} m²"
        c = self.chosen
        mv = self.move.reason if self.move else "-"
        if self.approach is not None:
            mv += f" + 다가가기 {self.approach.reason}"
        if self.turn is not None:
            mv += f" + 돌기 {self.turn.reason}"
        if self.end_pose is not None:
            mv += f" (끝 {math.hypot(self.end_pose[0] - self.chosen['x'], self.end_pose[1] - self.chosen['y']) * 100:.0f} cm 떨어짐)"
        return (f"{self.n:>2} ({c['x']:+.2f}, {c['y']:+.2f}) {math.degrees(c['yaw']):4.0f}° "
                f"길 {c['dist']:4.2f} m · 보고 {c['gain']:4.2f} → 실제 {self.actual:4.2f} m² · 못봄+ {self.new_unseen:4.2f} · "
                f"{mv} · 생각 {self.t_think:.1f} s / 가기 {self.t_move:.1f} s / 스캔 {self.t_settle:.1f} s · "
                f"아는 넓이 {self.known:.2f} m² · 분신 {self.n_pass}/{self.n_cands}")


def grid_of(msg):
    """OccupancyGrid → (numpy grid −1/0/100, info)"""
    w, h = msg.info.width, msg.info.height
    raw = np.array(msg.data, dtype=np.int16).reshape(h, w)
    grid = np.full((h, w), nbv.UNKNOWN, dtype=np.int16)
    grid[(raw >= 0) & (raw < OCC_THRESH)] = nbv.FREE
    grid[raw >= OCC_THRESH] = nbv.OCC
    info = {"res": msg.info.resolution, "ox": msg.info.origin.position.x, "oy": msg.info.origin.position.y}
    return grid, info


def clear_body(grid, info, allowed, pose):
    """로봇 몸 반경 안의 벽 표시를 빈칸으로, 비용지도 허락도 켬 (복사본에서). 몸에 붙은 가짜 벽 때문에 아무 데도 못 가는 것 막기"""
    h, w = grid.shape
    k = int(math.ceil(BODY_R / info["res"]))
    r0, c0 = nbv.to_cell(info, pose.x, pose.y)
    yy, xx = np.mgrid[max(0, r0 - k):min(h, r0 + k + 1), max(0, c0 - k):min(w, c0 + k + 1)]
    near = (yy - r0) ** 2 + (xx - c0) ** 2 <= k * k
    yy, xx = yy[near], xx[near]
    g = grid.copy()
    g[yy, xx] = np.where(g[yy, xx] == nbv.OCC, nbv.FREE, g[yy, xx])
    if allowed is not None:
        allowed = allowed.copy()
        allowed[yy, xx] = True
    return g, allowed


def known_area(grid, info):
    return float((grid != nbv.UNKNOWN).sum()) * info["res"] ** 2


class Stepper:
    """한 발자국씩. step(done) → 끝나면 done(StepResult). 한 번에 하나만."""

    def __init__(self, node, mover, p, debug=None):
        self.node, self.mover, self.p = node, mover, p
        self.debug = debug                       # 경로를 주면 발자국마다 ①의 재료(지도·필터·위치)를 .npz 로 남김
        self.map_msg, self.map_t = None, 0.0     # 마지막 /map 과 받은 시각
        self.cost_msg = None
        self.scan, self.scan_n = None, 0         # 마지막 스캔, 받은 수
        self.views = []                          # 우리가 직접 그리는 스캔들 [(x, y, yaw, scan)] — 출발 + 도착마다
        self.mem = nbv.Memory(p)                 # 배우기 (지도 좌표로 기억)
        self.trail = []                          # 서 봤던 자리 [(x, y)] — 다시 고르지 않음
        self.n = 0
        self.job = None                          # 지금 발자국 기록 (dict)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(OccupancyGrid, "map", self.on_map, latched)
        node.create_subscription(OccupancyGrid, "global_costmap/costmap", lambda m: setattr(self, "cost_msg", m), latched)
        node.create_subscription(LaserScan, "scan", self.on_scan, 5)
        node.create_timer(0.1, self.settle_tick)

    # ------------------------------------------------------------------ 도구
    def clock(self):
        return self.mover.clock()

    def say(self, text):
        self.node.get_logger().info(f"[step] {text}")

    def on_map(self, m):
        self.map_msg, self.map_t = m, self.clock()

    def on_scan(self, m):
        self.scan = m
        self.scan_n += 1

    @property
    def ready(self):
        """지도·비용지도·스캔·위치가 다 있어야 시작 (12-10: 비용지도 없이 시작해서 가구 필터 없이 고른 적 있음)"""
        return (self.map_msg is not None and self.cost_msg is not None and self.scan is not None
                and self.mover.pose() is not None)

    def remember_view(self):
        """지금 자세 + 마지막 스캔을 '우리가 그릴 스캔' 목록에 넣음"""
        pose = self.mover.pose()
        if pose is not None and self.scan is not None:
            self.views.append((pose.x, pose.y, pose.yaw, self.scan))
            self.views = self.views[-VIEWS_KEEP:]

    def known_now(self):
        """판단에 쓰는 지도 = 최신 SLAM 지도 + 우리가 받은 스캔들 (SLAM 이 아직 안 넣은 것까지)"""
        grid, info = grid_of(self.map_msg)
        for x, y, yaw, sc in self.views:
            nbv.paint_scan(grid, info, x, y, yaw, sc.ranges, sc.angle_min, sc.angle_increment, sc.range_min, sc.range_max,
                           LASER_X, LASER_YAW)
        return grid, info

    def cost_on(self, grid, info):
        """Nav2 전역 비용지도를 SLAM 지도 칸에 맞춰 옮긴 값 (비용지도 밖 = −1). 비용지도 없으면 None"""
        cm = self.cost_msg
        if cm is None:
            return None
        h, w = grid.shape
        cw, ch, cres = cm.info.width, cm.info.height, cm.info.resolution
        cox, coy = cm.info.origin.position.x, cm.info.origin.position.y
        cost = np.array(cm.data, dtype=np.int16).reshape(ch, cw)
        yy, xx = np.mgrid[:h, :w]
        ci = np.floor((info["oy"] + (yy + 0.5) * info["res"] - coy) / cres).astype(int)
        cj = np.floor((info["ox"] + (xx + 0.5) * info["res"] - cox) / cres).astype(int)
        inside = (ci >= 0) & (ci < ch) & (cj >= 0) & (cj < cw)
        out = np.full((h, w), -1, dtype=np.int16)
        out[inside] = cost[ci[inside], cj[inside]]
        return out

    def allowed(self, grid, info):
        """분신을 세워도 되는 칸 = 비용지도가 막지 않은 칸 (비용 < ALLOWED_COST, 회색 −1 은 허락). 비용지도 없으면 None"""
        c = self.cost_on(grid, info)
        return None if c is None else (c < ALLOWED_COST)

    def dump(self, grid, info, allowed, pose):
        """--debug: 분신 세우기 재료를 숫자로 찍고 파일로 남김 (Claude 가 그대로 다시 돌려볼 수 있게)"""
        safe = nbv.safe_cells(grid, info, self.p)
        both = safe & allowed if allowed is not None else safe
        r, c = nbv.to_cell(info, pose.x, pose.y)
        h, w = grid.shape
        here = (0 <= r < h and 0 <= c < w)
        reach = np.isfinite(nbv.path_dist(both, (r, c))).sum()
        cm = self.cost_msg
        cost_vals = np.unique(np.array(cm.data, dtype=np.int16), return_counts=True) if cm is not None else ([], [])
        self.say(f"[debug] 지도 {w}×{h} 칸 · 빈칸 {(grid == nbv.FREE).sum()} · 벽 {(grid == nbv.OCC).sum()} · 회색 {(grid == nbv.UNKNOWN).sum()}"
                 f" · 서도 됨 {safe.sum()} · 비용지도 허락 {'없음' if allowed is None else allowed.sum()} · 둘 다 {both.sum()}"
                 f" · 로봇 칸 ({r}, {c}) 지도 안 {here} 값 {grid[r, c] if here else '-'} 서도 됨 {bool(safe[r, c]) if here else '-'}"
                 f" 허락 {bool(allowed[r, c]) if (here and allowed is not None) else '-'} · 로봇에서 닿는 칸 {reach}")
        if cm is not None:
            self.say(f"[debug] 비용지도 {cm.info.width}×{cm.info.height} res {cm.info.resolution} 원점 ({cm.info.origin.position.x:.2f}, "
                     f"{cm.info.origin.position.y:.2f}) · 값 종류 {dict(zip(*(v.tolist() for v in cost_vals))) if len(cost_vals[0]) < 12 else len(cost_vals[0])}")
        path = Path(self.debug)
        path.parent.mkdir(parents=True, exist_ok=True)
        cost = self.cost_on(grid, info)
        np.savez(path.with_name(f"{path.stem}_{self.n:02d}.npz"), grid=grid, allowed=allowed if allowed is not None else np.zeros(0),
                 cost=cost if cost is not None else np.zeros(0),
                 info=np.array([info["res"], info["ox"], info["oy"]]), pose=np.array([pose.x, pose.y, pose.yaw]))

    # ------------------------------------------------------------------ ① 보기 + ② 고르기 + ③ 가기
    def step(self, done):
        self.n += 1
        if self.job is not None:
            return done(StepResult(self.n, reason="busy"))
        if self.map_msg is None:
            return done(StepResult(self.n, reason="no_map"))
        pose = self.mover.pose()
        if pose is None:
            return done(StepResult(self.n, reason="no_pose"))
        t0 = self.clock()
        if not self.trail:
            self.trail.append((pose.x, pose.y))                             # 출발 자리도 "서 봤던 자리"
            self.remember_view()                                            # 출발 자리 스캔도 그림
        grid, info = self.known_now()
        unseeable = self.mem.unseeable(grid, info)
        allowed = self.allowed(grid, info)
        if self.debug:
            self.dump(grid, info, allowed, pose)
        body_grid, allowed = clear_body(grid, info, allowed, pose)           # 분신 세우기·보고는 몸 자리를 비운 지도로
        cands = nbv.candidates(body_grid, info, (pose.x, pose.y), self.p, unseeable, allowed)
        chosen = nbv.pick(cands, self.p, self.trail)
        n_pass = sum(c["gain"] >= self.p.min_gain for c in cands)
        r = StepResult(self.n, n_cands=len(cands), n_pass=n_pass, known=known_area(grid, info), t_think=self.clock() - t0)
        if chosen is None:
            r.end, r.reason = True, "no_candidate"
            return done(r)
        r.reason = "picked"
        r.chosen = {k: chosen[k] for k in ("x", "y", "yaw", "gain", "dist", "util")}
        self.say(f"#{self.n} 분신 {len(cands)}개 중 ({chosen['x']:+.2f}, {chosen['y']:+.2f}) {math.degrees(chosen['yaw']):.0f}° "
                 f"보고 {chosen['gain']:.2f} m² · 길 {chosen['dist']:.2f} m → 감")
        self.job = {"r": r, "done": done, "ids": chosen["ids"], "info": info, "w": grid.shape[1],
                    "known0": known_area(grid, info), "t_go": self.clock(), "settle_since": None, "scan_n0": 0}
        self.mover.go(Pose2D(chosen["x"], chosen["y"], chosen["yaw"]), "nav2", stop=MOVE_STOP, done=self.on_moved)

    # ------------------------------------------------------------------ ④ 결과 (가기 끝) → ⑤ 기다리기
    def on_moved(self, res):
        j = self.job
        if j is None:
            return
        j["r"].move = res
        c = j["r"].chosen
        self.trail.append((c["x"], c["y"]))                                # 못 갔어도 다시 고르지 않음 (못 갔을 때 v0)
        if not res.ok:
            return self.start_settle()
        pose = self.mover.pose()
        if pose is None or math.hypot(c["x"] - pose.x, c["y"] - pose.y) <= APPROACH_MIN:
            return self.final_turn()
        b = math.atan2(c["y"] - pose.y, c["x"] - pose.x)                   # 목표 쪽 방향
        back = math.atan2(math.sin(b + math.pi), math.cos(b + math.pi))     # 반대 (뒤로 다가가기)
        turn = lambda a1, a2: abs(math.atan2(math.sin(a2 - a1), math.cos(a2 - a1)))
        # 앞으로든 뒤로든, "지금 → 다가갈 방향" + "다가간 뒤 → 고른 방향" 돌기 합이 작은 쪽
        # (12-10: 지금 덜 도는 쪽만 봤더니 다가간 뒤 124° 를 4.7 s 동안 돎)
        cost = lambda line: turn(pose.yaw, line) + turn(line, c["yaw"])
        j["line"] = b if cost(b) <= cost(back) else back
        self.mover.go(Pose2D(pose.x, pose.y, j["line"]), "turn", stop=TURN_STOP, done=self.on_line_turned)

    def on_line_turned(self, res):
        """다가갈 직선에 맞췄으면 straight 로 목표 점까지 (목표 yaw = 그 직선 → mover 의 B 가 직선 위로 끌어당김)"""
        j = self.job
        if j is None:
            return
        c = j["r"].chosen
        self.mover.go(Pose2D(c["x"], c["y"], j["line"]), "straight", stop=APPROACH_STOP, done=self.on_approached)

    def on_approached(self, res):
        j = self.job
        if j is None:
            return
        j["r"].approach = res                                               # 못 다가가도 (blocked 등) 거기서 돌고 봄
        self.final_turn()

    def final_turn(self):
        c = self.job["r"].chosen
        self.mover.go(Pose2D(c["x"], c["y"], c["yaw"]), "turn", stop=TURN_STOP, done=self.on_turned)

    def on_turned(self, res):
        j = self.job
        if j is None:
            return
        j["r"].turn = res                                                   # 못 돌았어도 그 자리에서 본 걸로 침
        self.start_settle()

    def start_settle(self):
        j = self.job
        j["r"].t_move = self.clock() - j["t_go"]
        j["settle_since"] = self.clock()
        j["scan_n0"] = self.scan_n

    def settle_tick(self):
        """⑤ 도착 뒤 스캔 SCANS_AFTER 장 받으면 끝 (SLAM 안 기다림)"""
        j = self.job
        if j is None or j["settle_since"] is None:
            return
        waited = self.clock() - j["settle_since"]
        if self.scan_n - j["scan_n0"] >= SCANS_AFTER or waited > SCAN_WAIT:
            self.finish(waited)

    def finish(self, waited):
        j, self.job = self.job, None
        r = j["r"]
        r.t_settle = waited
        self.remember_view()                                                # 도착 자리에서 본 것 → 이후 판단에 계속 그림
        pose = self.mover.pose()
        if pose is not None:
            r.end_pose = (pose.x, pose.y, pose.yaw)
        grid, info = self.known_now()
        r.known = known_area(grid, info)
        r.actual = r.known - j["known0"]
        if r.move is not None and r.move.ok:                                # 그 자리에서 봤을 때만 배움 (돌기는 실패해도 됨)
            r.new_unseen = self.mem.learn(j["ids"], j["info"], j["w"], grid, info) * info["res"] ** 2
        j["done"](r)


class TeeLogger:
    """노드 로거를 감싸서 같은 줄을 파일에도 씀 (mover 의 [go] 줄까지 같이 남게 node.get_logger 를 이걸로 바꿔 끼움)"""

    def __init__(self, logger, clock, paths):
        self.logger, self.clock = logger, clock
        self.files = [open(p, "w", encoding="utf-8", buffering=1) for p in paths]

    def _w(self, level, msg):
        line = f"[{self.clock():9.2f}] {level} {msg}"
        for f in self.files:
            f.write(line + "\n")

    def info(self, msg, *a, **k):
        self._w("INFO", msg)
        return self.logger.info(msg)

    def warn(self, msg, *a, **k):
        self._w("WARN", msg)
        return self.logger.warn(msg)

    warning = warn

    def error(self, msg, *a, **k):
        self._w("ERROR", msg)
        return self.logger.error(msg)

    def __getattr__(self, name):
        return getattr(self.logger, name)


def log_paths(repo_dir="logs/lab/step"):
    d = Path(__file__).resolve().parents[2] / repo_dir
    d.mkdir(parents=True, exist_ok=True)
    return [d / f"step_{time.strftime('%Y%m%d_%H%M%S')}.log", d / "last.log"]


# ---------------------------------------------------------------------- 혼자 실행: N 발자국
def main():
    ap = argparse.ArgumentParser(description="step 시험: 한 발자국씩 (끝이면 먼저 멈춤)")
    ap.add_argument("--n", type=int, default=1, help="발자국 수")
    ap.add_argument("--sim", action="store_true", help="시뮬 시계 (/clock)")
    ap.add_argument("--discount", type=float, default=None)
    ap.add_argument("--depth", type=float, default=None, help="회색 몇 m 까지 셀지 (0 = 끝까지)")
    ap.add_argument("--min-rate", type=float, default=None)
    ap.add_argument("--debug", nargs="?", const="logs/lab/step/debug", default=None,
                    help="분신 세우기 재료를 찍고 logs/lab/step/debug_NN.npz 로 남김")
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])
    p = nbv.P(min_dist=STEP_MIN_DIST)
    if a.discount is not None:
        p.discount = a.discount
    if a.depth is not None:
        p.unknown_depth = a.depth or None
    if a.min_rate is not None:
        p.min_rate = a.min_rate

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node("step", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)] if a.sim else [])
    paths = log_paths()
    tee = TeeLogger(node.get_logger(), lambda: node.get_clock().now().nanoseconds * 1e-9, paths)
    node.get_logger = lambda: tee                                           # mover·stepper 의 모든 줄이 파일에도
    mv = Mover(node)
    st = Stepper(node, mv, p, a.debug)
    state = {"left": a.n, "started": False, "done": False, "results": []}
    log = node.get_logger()
    log.info(f"[step] 기록 파일: {paths[0]} (= {paths[1].name})")
    log.info(f"[step] 깎기 {p.discount:.0%} · 회색 {p.unknown_depth} m 까지 · 걸음 대비 {p.min_rate} m²/m · 문턱 {p.min_gain} m² · 사각 "
             f"{math.degrees(p.blind):.0f}° · 최소 길 {p.min_dist} m — 지도·비용지도·스캔·위치 기다리는 중")

    def after(r):
        state["results"].append(r)
        log.info("[step] " + r.line())
        state["left"] -= 1
        if r.end or r.reason in ("no_map", "no_pose", "busy") or state["left"] <= 0:
            total = sum(x.chosen.get("dist", 0.0) for x in state["results"])
            log.info(f"[step] 끝 — 발자국 {len(state['results'])} · 고른 길 합 {total:.2f} m · 아는 넓이 {r.known:.2f} m²")
            state["done"] = True
            return
        st.step(after)

    def kick():
        if not state["started"] and mv.clock() > 0 and st.ready:
            state["started"] = True
            st.step(after)
    node.create_timer(0.5, kick)
    try:
        while rclpy.ok() and not state["done"]:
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
