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
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nbv  # noqa: E402
import wiggle  # noqa: E402
from mover import LASER_X, LASER_YAW, Mover, Pose2D, Stop  # noqa: E402

# 돌기 → 직진처럼 이어지는 동작에서, 앞 동작이 이렇게 끝났으면 다음 동작을 안 함 (자리가 바뀌었거나 믿을 수 없음). 27-01-02 리뷰
#   나머지 (blocked_tof · timeout 등 덜 돈 것) 는 예전처럼 이어 감: 많이 틀어졌으면 mover 가 misaligned 로 거절함
BROKEN = ("canceled", "error", "stuck", "tilt", "no_pose", "busy")
from sensor_msgs.msg import LaserScan, PointCloud2  # noqa: E402

SCANS_AFTER = 2          # 도착 뒤 이만큼 스캔을 받으면 ⑤ 끝 (10 Hz → 0.2 s). 첫 장은 멈추는 중일 수 있어서 2장
SCAN_WAIT = 2.0          # s, 스캔이 안 오면 이만큼만 기다리고 넘어감
STEP_MIN_DIST = 0.15     # m, step 의 nbv.P.min_dist. 12-16: 0.30 → 0.15 (= no_revisit). 가까운 건 drive_to 가 우리 운전으로 감
ARRIVE_TOL = 0.25        # m, 12-20 밤 0.15 → 0.25: 다가가기를 뺐으니 Nav2 도착 기준(nav2_explore.yaml 0.20) 안이면 도착 (+5 cm 여유). 12-16 Jasper "완료했는지 신경을 안 씀": 끝난 자리가 고른 분신에서 이보다 멀면 못 간 걸로 침 (벌점)


def step_params():
    """12-16 Jasper: 탐색은 "볼 수 있는 분신이 있는 회색" 이 남아 있으면 계속. 크기·걸음 대비로 끝내지 않음.
    보이는 회색이 조금이라도 있으면 후보 (min_gain ≈ 0), 걸음 대비 수확은 거르지 않고 점수(거리 깎기)로 순서만.
    맴돌기는 "모든 시도는 뭔가를 닫는다" 로 막음: 보면 닫힘 / 가서 안 보이면 못 봄으로 배움 / 못 가면 벌점."""
    # 12-20 밤 (1220p): 방을 다 본 뒤(아는 넓이 9.9 m²) 0.02~0.03 m² (손바닥 반 장) 회색을 쫓아 집 앞 비싼 자리에서 빼기 ↔ Nav2 막힘을
    #   10 번 반복. → 몸 크기(발자국 넓이)보다 작은 회색은 갈 이유가 없음: 문턱 = 몸 네모 넓이 (0.26 × 0.24 = 0.06 m²). 다 탈락 = 탐색 끝 → 집
    b = wiggle.Body()
    return nbv.P(min_dist=STEP_MIN_DIST, min_gain=(b.front + b.back) * 2 * b.half_w, min_rate=0.0)
VIEWS_KEEP = 30          # 우리가 직접 그릴 '도착 스캔' 몇 장까지 기억 (SLAM 이 아직 안 넣었을 수 있어서 매번 다시 그림)
ALLOWED_COST = 99        # Nav2 전역 비용지도 이 이상인 칸에는 분신을 안 세움 (99 = 몸 닿음, 100 = 장애물·가구 semantic)
                         #   비용지도의 회색(−1)은 막지 않음: 12-10 시뮬에서 비용지도가 SLAM 지도보다 늦게 따라와
                         #   SLAM 빈칸 1890 중 비용지도 빈칸 831 → 회색까지 막으니 분신 1개. 빈칸·벽 판단은 SLAM 지도(safe_cells)가 함
OCC_THRESH = 50          # OccupancyGrid 값 이 이상 = 벽 (slam_toolbox 는 0 / 100 / −1)
MOVE_STOP = Stop(timeout=90.0, no_progress=30.0)
TURN_STOP = Stop(timeout=20.0, no_progress=10.0, yaw_tol=math.radians(5))    # 도착 뒤 방향 맞추기 (5° 안)
APPROACH_MIN = 0.05      # m, Nav2 도착 뒤 목표까지 이보다 멀면 우리가 다가감
APPROACH_STOP = Stop(tol=0.03, timeout=15.0, no_progress=8.0, front=0.20)  # straight 다가가기 (몸 중심 20 cm 안에 점 → blocked)
POSE_WAIT = 5.0          # s, 12-20 저녁: 위치(TF)를 못 찾아도 이만큼은 다시 해 봄 (한 번 실패로 판 끝내지 않기)
ESCAPE_COST = 50         # Nav2 에 넘기기 전 지금 자리 전역 비용이 이 이상이면 먼저 빠져나옴 (12-15 Jasper: "비싼 곳이면 일단 나와야 상식")
ESCAPE_NEAR = 0.10       # m, 마지막 다가가기 끝 자리에서 이 안에 있을 때만 "들어온 길로 빼기" (아니면 어떻게 왔는지 모름 → v0 는 그냥 Nav2)
ESCAPE_STOP = Stop(tol=0.03, timeout=20.0, no_progress=6.0, front=0.0)   # 빼기 = 들어온 직선 그대로 후진 (지나온 길, 뒤는 안 봄)
ESCAPE_R = (0.10, 0.60, 0.05)      # m, 좋은 자리 찾기: 반지름 범위·간격 (12-15 Jasper: "앞으로만 말고, 후진처럼 좋은 자리로 빼기")
ESCAPE_DIRS = 24                   # 방향 수 (15°)
ESCAPE_V, ESCAPE_W = 0.08, 0.25    # m/s, rad/s — 고를 때 시간으로 셈 (실물 속도, nbv 회전 비용과 같은 생각)
NEAR_GOAL = 0.60                   # m, 목표가 이 안이면 Nav2 대신 우리가 (돌고 → 직진)
BEHIND = math.radians(90)          # 목표 쪽이 지금 방향에서 이만큼 넘게 돌아 있으면 먼저 우리가 돌고 Nav2 에
                                   #   12-16: 실물 02:2x #2 — 34 cm 뒤쪽 목표에 MPPI 가 30 s 동안 회전 −0.02 rad/s 만 냄
                                   #   (후진 금지 + 경로 점수 → "돌지 말자"). 브리지는 바닥선 20 % 미만 = 망설임 → 안 밂 (11-05 설계대로)
                                   #   → Nav2 가 약한 그 경우에만 운전대를 뺏음. 우리 구간은 wiggle 몸 검사를 통과한 회전·직선만
TOF_FRESH, TOF_AHEAD, TOF_MIN_PTS = 1.0, 0.50, 3   # s, m, 개 — 실패 순간 ToF 가 앞 50 cm 안에 점 3개 이상 (1 s 안) = 진짜 막힘
NEAR_STOP = Stop(tol=0.03, timeout=30.0, no_progress=10.0, front=0.20)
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
        self.plan_ac = ActionClient(node, ComputePathToPose, "compute_path_to_pose")   # 12-20 밤: 가기 전에 "길 있어?" 묻기
        self.plan_escaped = False
        self.debug = debug                       # 경로를 주면 발자국마다 ①의 재료(지도·필터·위치)를 .npz 로 남김
        self.map_msg, self.map_t = None, 0.0     # 마지막 /map 과 받은 시각
        self.cost_msg = None
        self.scan, self.scan_n = None, 0         # 마지막 스캔, 받은 수
        self.views = []                          # 우리가 직접 그리는 스캔들 [(x, y, yaw, scan)] — 출발 + 도착마다
        self.mem = nbv.Memory(p)                 # 배우기 (지도 좌표로 기억)
        mover.path_ok = self.path_ok             # 12-29 탈출이 밀기 전에 비용지도를 보게
        self.trail = []                          # 서 봤던 자리 [(x, y)] — 다시 고르지 않음
        self.n = 0
        self.job = None                          # 지금 발자국 기록 (dict)
        self.tries = nbv.Tries()                 # 12-16 못 갔을 때 벌점 (지역마다 성공·실패)
        self.tof_near, self.tof_t = 0, -1e9      # 12-16 마지막 ToF: 앞 TOF_AHEAD 안 점 개수, 받은 시각
        self.last_in = None                      # 12-15 마지막 다가가기: {"from": Nav2 가 멈춘 자리 (yaw = 다가간 방향), "end": (x, y)} → 빼기에 씀
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(OccupancyGrid, "map", self.on_map, latched)
        node.create_subscription(OccupancyGrid, "global_costmap/costmap", lambda m: setattr(self, "cost_msg", m), latched)
        node.create_subscription(LaserScan, "scan", self.on_scan, 5)
        node.create_subscription(PointCloud2, "tof/points", self.on_tof, 5)   # 시뮬엔 없음 → 늘 "ToF 깨끗"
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

    # ------------------------------------------------------------------ 둘러보기 자리 고르기
    def look_spot(self, max_d):
        """12-16 Jasper: 나오기 캡슐의 "좋은 자리" = 한 바퀴 돌면 회색을 제일 많이 보는 분신 (걸어가는 길 max_d 안, 돌 원 여유 ≥ 0).
        탐색 점수와 같되 보고는 360° 전부 (어차피 한 바퀴 돎 → 뒤 사각·방향·회전 비용 없음). 반환: (분신, 후보 수) 또는 (None, 0)"""
        pose = self.mover.pose()
        if pose is None or self.map_msg is None or self.cost_msg is None:
            return None, 0
        grid, info = self.known_now()
        unseeable = self.mem.unseeable(grid, info)
        body_grid, allowed = clear_body(grid, info, self.allowed(grid, info), pose)
        p = replace(self.p, blind=0.0, turn_cost=False)
        cands = [c for c in nbv.candidates(body_grid, info, (pose.x, pose.y), p, unseeable, allowed)
                 if c["dist"] <= max_d and self.tries.chance(c["x"], c["y"]) > 0.0]
        cgrid, cinfo = self.cost_grid()
        cands = [c for c in cands if wiggle.circle_clear(cgrid, cinfo, c["x"], c["y"], unknown_wall=False) >= 0.0]
        if not cands:
            return None, 0
        return max(cands, key=lambda c: c["util"]), len(cands)

    # ------------------------------------------------------------------ ① 보기 + ② 고르기 + ③ 가기
    def step(self, done):
        self.n += 1
        if self.job is not None:
            return done(StepResult(self.n, reason="busy"))
        if self.map_msg is None:
            return done(StepResult(self.n, reason="no_map"))
        pose = self.mover.pose()
        if pose is None:
            # 12-20 저녁: 위치를 한 번 못 찾았다고 판을 끝내지 않음 (1220c·e·f 셋 다 회전 막힘 직후 no_pose 한 번으로 끝남).
            #   0.5 s 마다 다시, POSE_WAIT 동안 못 찾으면 그때 끝. 이유(TF 오류 글)는 로그에
            self.n -= 1
            self.pose_miss = getattr(self, "pose_miss", 0) + 1
            self.say(f"위치 모름 {self.pose_miss}번째: {self.mover.pose_err}")
            if self.pose_miss * 0.5 < POSE_WAIT:
                t = None
                def again():
                    t.cancel()
                    self.step(done)
                t = self.node.create_timer(0.5, again)
                return
            self.pose_miss = 0
            self.n += 1
            return done(StepResult(self.n, reason="no_pose"))
        self.pose_miss = 0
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
        cands = nbv.candidates(body_grid, info, (pose.x, pose.y), self.p, unseeable, allowed, yaw=pose.yaw)
        n_pen = 0
        for c in cands:                                                     # 12-16 벌점: 갈 수 있을 확률을 곱함 (0 = 포기한 지역)
            ch = self.tries.chance(c["x"], c["y"])
            if ch < 1.0:
                n_pen += 1
                c["util"] *= ch
                if ch == 0.0:
                    c["gain"] = 0.0                                         # 문턱에서 떨어지게
        if n_pen:
            self.say(f"벌점 받은 분신 {n_pen}개 · {self.tries.summary()}")
        # 12-20 밤 (Jasper): 좁은 틈에 비집고 들어가 한참 깔짝거림 → "제자리에서 한 바퀴 돌 수 없는 자리는 안 감" (돌아 나올 수 있어야 함).
        #   둘러보기 자리(look_spot)와 같은 기준: costmap 장애물에 몸 모서리 원이 안 닿음. 못 돌 자리의 회색은 다른 자리에서 봄
        if self.cost_msg is not None:
            cgrid, cinfo = self.cost_grid()
            n0 = len(cands)
            cands = [c for c in cands if wiggle.circle_clear(cgrid, cinfo, c["x"], c["y"], unknown_wall=False) >= 0.0]
            n1 = len(cands)
            # 12-20 밤 (Jasper: 좁은 곳을 10 번 비집고 들어갔다 나옴): 도착하면 "비싼 자리 → 빼기" 가 걸릴 자리를 목표로 고르면
            #   가서 → 빼고 → 또 그 근처를 고르고 → 또 빼기 (1220o 침대 옆 구석, 비용 74·80). 빼는 기준과 고르는 기준이 어긋난 것.
            #   → 빼기 기준(ESCAPE_COST) 이상인 자리는 목표로 안 고름. 거기 회색은 싼 자리에서 라이다가 들여다봄
            cands = [c for c in cands if (lambda v: v is not None and 0 <= v < ESCAPE_COST)(self.cost_here(c["x"], c["y"]))]
            if len(cands) < n0:
                self.say(f"못 도는 자리 분신 {n0 - n1}개 · 비싼 자리 (비용 ≥ {ESCAPE_COST}) {n1 - len(cands)}개 뺌")
        n_pass = sum(c["gain"] >= self.p.min_gain for c in cands)
        r = StepResult(self.n, n_cands=len(cands), n_pass=n_pass, known=known_area(grid, info), t_think=self.clock() - t0)
        self.plan_try(list(cands), r, done, grid, info, 0)

    # ------------------------------------------------------------------ 12-20 밤: 가기 전에 Nav2 에 "길 있어?" (운전 없이 경로만)
    def plan_try(self, cands, r, done, grid, info, n_no):
        """Jasper: "못 가는 곳 앞에서 왜 깔짝거리냐 — 못 가면 애초에 다른 데를 찍어야지". 지금까지는 고르고 → 일단 가 보고 → 막혀야 알았음.
        → 점수 순으로 Nav2 경로 계산(ComputePathToPose, 운전 없음, ~0.1 s)을 먼저 물어 길이 없으면 바퀴 안 굴리고 다음 후보.
        Nav2 가 "길 있음" 이라 한 곳만 감. 장소마다 규칙 없음 (집 입구·침대 옆·의자 사이 다 같은 규칙).
        전부 "길 없음" 이면 지금 자리(출발 칸)가 막힌 것일 수 있음 → 한 번 빼고 다시 고름, 그래도 없으면 탐색 끝"""
        chosen = nbv.pick(cands, self.p, self.trail)
        if chosen is None:
            if n_no and not self.plan_escaped:
                self.plan_escaped = True
                self.say(f"후보 {n_no}개 전부 길 없음 → 지금 자리가 막혔을 수 있음, 한 번 빼고 다시 고름")
                self.n -= 1
                return self.leave(lambda: self.step(done))
            r.end, r.reason = True, "no_candidate"
            return done(r)
        if not self.plan_ac.server_is_ready():
            return self.go_chosen(chosen, r, done, grid, info)
        g = ComputePathToPose.Goal()
        g.goal = PoseStamped()
        g.goal.header.frame_id = "map"
        g.goal.header.stamp = self.node.get_clock().now().to_msg()
        g.goal.pose.position.x, g.goal.pose.position.y = float(chosen["x"]), float(chosen["y"])
        g.goal.pose.orientation.z, g.goal.pose.orientation.w = math.sin(chosen["yaw"] / 2), math.cos(chosen["yaw"] / 2)
        g.use_start = False
        nxt = (cands, chosen, r, done, grid, info, n_no)
        self.plan_ac.send_goal_async(g).add_done_callback(lambda fu: self.on_plan_accepted(fu, nxt))

    def on_plan_accepted(self, fu, nxt):
        h = fu.result()
        if h is None or not h.accepted:
            return self.on_plan(None, nxt)
        h.get_result_async().add_done_callback(lambda fr: self.on_plan(fr, nxt))

    def on_plan(self, fr, nxt):
        cands, chosen, r, done, grid, info, n_no = nxt
        res = fr.result() if fr is not None else None
        ok = res is not None and res.status == 4 and len(res.result.path.poses) > 0
        if ok:
            self.plan_escaped = False
            return self.go_chosen(chosen, r, done, grid, info)
        self.say(f"({chosen['x']:+.2f}, {chosen['y']:+.2f}) 보고 {chosen['gain']:.2f} m² → Nav2 길 없음, 안 가고 다음 후보")
        cands.remove(chosen)
        self.plan_try(cands, r, done, grid, info, n_no + 1)

    def go_chosen(self, chosen, r, done, grid, info):
        r.reason = "picked"
        r.chosen = {k: chosen[k] for k in ("x", "y", "yaw", "gain", "dist", "util")}
        self.say(f"#{self.n} 분신 {r.n_cands}개 중 ({chosen['x']:+.2f}, {chosen['y']:+.2f}) {math.degrees(chosen['yaw']):.0f}° "
                 f"보고 {chosen['gain']:.2f} m² · 길 {chosen['dist']:.2f} m · 회전 {math.degrees(chosen['turn']):.0f}° → 감")
        self.job = {"r": r, "done": done, "ids": chosen["ids"], "info": info, "w": grid.shape[1],
                    "known0": known_area(grid, info), "t_go": self.clock(), "settle_since": None, "scan_n0": 0}
        to = Pose2D(chosen["x"], chosen["y"], chosen["yaw"])
        self.leave(lambda: self.drive_to(to, MOVE_STOP, self.on_moved))    # 12-15: 비싼 곳이면 먼저 빠져나옴 → 12-16 가깝거나 뒤면 우리가

    # ------------------------------------------------------------------ ④ 결과 (가기 끝) → ⑤ 기다리기
    def on_moved(self, res):
        j = self.job
        if j is None:
            return
        j["r"].move = res
        c = j["r"].chosen
        if res.ok:
            pass                                                            # 성공/실패는 다가가기까지 끝난 자리로 판단 (arrived)
        else:                                                               # 12-16: 영영 버리지 않고 벌점 (ToF 가 막힘을 봤으면 확정)
            if res.reason in ("no_path", "no_progress", "nav2_stuck"):
                self.save_fail(res.reason, c)                               # 12-20: "길 없음" 순간 비용지도 그림 (원인 보기)
            hard = False                                                    # 12-20 (Jasper): ToF 로 "영영 포기" 안 함 — 일반 벌점만
            t = self.tries.record(c["x"], c["y"], False, res.reason, hard, event=self.n)
            if res.reason not in ("stuck", "tilt"):                         # 12-29: 걸린 자리는 mover 가 이미 표시, 지금 자리는 빠져나온 좋은 자리
                self.mark_stuck(res)
            self.say(f"못 감 ({res.reason}){' · ToF 가 앞을 막음 → 이 지역 확정 포기' if hard else ''} · 이 지역 실패 {t['f']} 성공 {t['s']}")
            return self.start_settle()
        pose = self.mover.pose()
        # 12-20 밤 (Jasper: "왜 costmap 안에 머리를 처박고 그제서야 잘못됐다고 판단해? → 다가가기가 costmap 을 반영하게"):
        #   Nav2 는 costmap 을 보고 목표 20 cm 앞에서 멈추는데, 다가가기 (돌기 + 직진) 는 앞 라이다 20 cm·ToF 만 보고 남은 길을 밀고 들어감
        #   → 부풀린 띠 안에서 막히고 그제서야 빼기. → 다가가기 전에 그 직선을 costmap 에 대 봄: 몸이 장애물에 닿거나 (wiggle 선 검사)
        #   지나는 칸 중 빼기 기준(ESCAPE_COST) 이상이 있으면 안 다가가고 Nav2 가 멈춘 자리를 도착으로 침
        if pose is not None:
            self.say(f"이동 끝 자리 비용 {self.cost_here(pose.x, pose.y)} ({res.how})")
        if pose is None or math.hypot(c["x"] - pose.x, c["y"] - pose.y) <= APPROACH_MIN or not self.approach_ok(pose, c):
            self.arrived()
            return self.final_turn()
        # 앞으로만 다가감 (12-11 규칙: 후진은 우리가 운전대를 뺏어서 지나온 길로 갈 때만 — 집 들어가기 등).
        #   12-10 판은 "앞/뒤 중 덜 도는 쪽" 이라 20 cm 까지 후진할 수 있었음 → 뺌. 도는 양은 고를 때 회전 비용으로 셈
        j["line"] = math.atan2(c["y"] - pose.y, c["x"] - pose.x)           # 목표 쪽 방향
        j["in_from"] = (pose.x, pose.y)                                    # 다가가기 시작 = Nav2 가 멈춘 자리 (빼기 목적지)
        self.mover.go(Pose2D(pose.x, pose.y, j["line"]), "turn", stop=TURN_STOP, done=self.on_line_turned)

    def approach_ok(self, pose, c):
        """다가갈 직선 (지금 자리 → 목표) 이 costmap 에서 괜찮나: 몸 선 검사 ≥ 0 이고, 2.5 cm 마다 비용 < ESCAPE_COST"""
        if self.cost_msg is None:
            return True
        grid, info = self.cost_grid()
        head = math.atan2(c["y"] - pose.y, c["x"] - pose.x)
        clear = wiggle.line_clear(grid, info, pose.x, pose.y, c["x"], c["y"], head, unknown_wall=False)[0]
        d = math.hypot(c["x"] - pose.x, c["y"] - pose.y)
        worst = 0
        for i in range(1, int(d / 0.025) + 1):
            v = self.cost_here(pose.x + (c["x"] - pose.x) * i * 0.025 / d, pose.y + (c["y"] - pose.y) * i * 0.025 / d)
            if v is not None and v > worst:
                worst = v
        ok = clear >= 0.0 and worst < ESCAPE_COST
        if not ok:
            self.say(f"다가가기 안 함: 남은 {d * 100:.0f} cm 직선이 costmap 에서 몸 여유 {clear * 100:+.1f} cm · 제일 비싼 칸 {worst} "
                     f"(기준 {ESCAPE_COST}) → Nav2 가 멈춘 자리를 도착으로")
        return ok

    def on_line_turned(self, res):
        """다가갈 직선에 맞췄으면 straight 로 목표 점까지 (목표 yaw = 그 직선 → mover 의 B 가 직선 위로 끌어당김)"""
        j = self.job
        if j is None:
            return
        if res.reason in BROKEN:
            j["r"].approach = res
            self.arrived()                                                  # 거리로 도착인지 판단 (멀면 실패)
            return self.final_turn()
        c = j["r"].chosen
        self.mover.go(Pose2D(c["x"], c["y"], j["line"]), "straight", stop=APPROACH_STOP, done=self.on_approached)

    def on_approached(self, res):
        j = self.job
        if j is None:
            return
        j["r"].approach = res                                               # 못 다가가도 (blocked 등) 거기서 돌고 봄
        p = self.mover.pose()
        if p is not None:
            fx, fy = j["in_from"]
            self.last_in = {"from": Pose2D(fx, fy, j["line"]), "end": (p.x, p.y)}
        self.arrived()
        self.final_turn()

    def arrived(self):
        """12-16: 정말 거기 섰나. 끝난 자리 = 서 본 자리 (trail). 고른 분신에서 ARRIVE_TOL 넘게 멀면 실패로 벌점
        (19:05·21:07 판: Nav2 가 30 cm 떨어진 데서 "도착" → 그대로 믿고 넘어감)"""
        c = self.job["r"].chosen
        p = self.mover.pose()
        if p is None:
            self.trail.append((c["x"], c["y"]))
            return
        self.trail.append((p.x, p.y))
        d = math.hypot(c["x"] - p.x, c["y"] - p.y)
        if d <= ARRIVE_TOL:
            self.tries.record(c["x"], c["y"], True)
            return
        hard = False                                                        # 12-20: ToF 영구 포기 안 함
        t = self.tries.record(c["x"], c["y"], False, "far", hard, event=self.n)
        self.say(f"분신에서 {d * 100:.0f} cm 떨어져 끝남 → 못 간 걸로 침{' (ToF 가 앞을 막음 → 확정 포기)' if hard else ''} · "
                 f"이 지역 실패 {t['f']} 성공 {t['s']} (여기서 본 건 그대로 씀)")

    def mark_stuck(self, res):
        """12-20 밤 (Jasper: "못 가는 곳 앞에서 왜 깔짝거리냐 — 집에 그런 데가 얼마나 많겠냐"): 못 갔을 때 목표만 벌점 주면
        로봇이 막혀 선 그 자리는 기억 안 함 → 빼기·다음 목표가 또 그 자리로 돌아와 같은 데서 막힘 (1220p 집 앞 10 번).
        → 막혀 선 자리도 실패로 셈. 두 번 막힌 자리 둘레(0.3 m)는 탐색 목표로도 빼기 자리로도 안 씀 (어디든 같은 규칙)"""
        e = res.end
        if e is None:
            return
        t = self.tries.record(e.x, e.y, False, "stuck_" + res.reason, event=self.n)
        if t["f"] >= 2 and t["s"] == 0:
            self.say(f"({e.x:+.2f}, {e.y:+.2f}) 둘레에서 두 번 막힘 → 이제 목표·빼기 자리로 안 씀")

    # ------------------------------------------------------------------ 12-15 빠져나오기 (Nav2 에 넘기기 전)
    def cost_here(self, x, y):
        """전역 비용지도 (x, y) 값 0~100. 모르면 None"""
        cm = self.cost_msg
        if cm is None:
            return None
        i = int((y - cm.info.origin.position.y) / cm.info.resolution)
        k = int((x - cm.info.origin.position.x) / cm.info.resolution)
        if not (0 <= i < cm.info.height and 0 <= k < cm.info.width):
            return None
        return cm.data[i * cm.info.width + k]

    def path_ok(self, sign, dist):
        """12-29 탈출: 지금 방향 그대로 앞(+)/뒤(−) 로 dist 갈 때 비용지도에서 몸이 막힌 칸에 (지금보다 더) 닿나. 닿으면 이유 글"""
        p = self.mover.pose()
        if p is None or self.cost_msg is None:
            return None
        grid, info = self.cost_grid()
        floor = min(0.0, wiggle.body_clear(grid, info, p.x, p.y, p.yaw, unknown_wall=False)[0]) - 0.005
        x, y = p.x + sign * dist * math.cos(p.yaw), p.y + sign * dist * math.sin(p.yaw)
        c = wiggle.line_clear(grid, info, p.x, p.y, x, y, p.yaw, unknown_wall=False)[0]
        return None if c >= floor else f"비용지도에 막힌 칸 (몸 여유 {c * 100:+.1f} cm)"

    def leave(self, then):
        """지금 자리가 비싸고 (비용 ≥ ESCAPE_COST) 방금 우리가 밀고 들어온 직선이 있으면 → 그 직선 그대로 후진해서 뺀 뒤 then().
        아니면 바로 then(). (12-15 시뮬: 분신 자리에 2 cm 까지 밀어 넣은 뒤 Nav2 가 31.8 s 동안 5 cm 움직이고 no_progress.
         MPPI 는 출발점이 비싸면 모든 길이 나빠 보여 제자리에서 돌기만 함. 넣은 사람이 뺀다 → 분신은 계속 과감하게 골라도 됨)"""
        li, self.last_in = self.last_in, None
        p = self.mover.pose()
        c = None if p is None else self.cost_here(p.x, p.y)
        if p is None or c is None or c < ESCAPE_COST:
            return then()
        if li is None or math.hypot(p.x - li["end"][0], p.y - li["end"][1]) > ESCAPE_NEAR:
            return self.escape_any(p, c, then)                             # 2순위: 둘레에서 좋은 자리 찾아 빼기
        back = li["from"]
        self.say(f"비싼 자리 (비용 {c}) → 들어온 직선으로 빼기 ({back.x:+.2f}, {back.y:+.2f})")

        def backed(r):
            self.say(f"빼기 {r} · 비용 {self.cost_here(*self.mover_xy())}")
            then()
        self.mover.go(Pose2D(p.x, p.y, back.yaw), "turn", stop=TURN_STOP,
                      done=lambda r: backed(r) if r.reason in BROKEN else self.mover.go(back, "straight", stop=ESCAPE_STOP, done=backed))

    def save_fail(self, reason, goal):
        """12-20: 못 간 순간의 전역 비용지도 → logs/lab/explore/fail_<시각>_<번호>_<이유>.ppm (+ .npz 원자료).
        색: 흰 = 0, 회색 = 1~98 (부풀림), 빨강 = 99~252, 검정 = 253 이상 (몸이 못 들어감), 파랑 = 모름, 초록 = 로봇, 노랑 = 목표.
        그림 하나로 '몸 모양 (좁은 틈)' / 'ToF·비전 헛것' / '목표가 막힌 칸' 중 무엇인지 가름"""
        cm = self.cost_msg
        p = self.mover.pose()
        if cm is None or p is None:
            return
        try:
            w, h, res = cm.info.width, cm.info.height, cm.info.resolution
            ox, oy = cm.info.origin.position.x, cm.info.origin.position.y
            c = np.array(cm.data, dtype=np.int16).reshape(h, w)
            img = np.full((h, w, 3), 255, np.uint8)
            img[(c > 0) & (c < 99)] = (170, 170, 170)
            img[(c >= 99) & (c < 253)] = (220, 60, 60)
            img[c >= 253] = (0, 0, 0)
            img[c < 0] = (90, 120, 220)

            def dot(x, y, col):
                r0, c0 = int((y - oy) / res), int((x - ox) / res)
                img[max(0, r0 - 1):r0 + 2, max(0, c0 - 1):c0 + 2] = col
            dot(p.x, p.y, (40, 200, 40))
            dot(goal["x"], goal["y"], (240, 200, 0))
            img = img[::-1].repeat(6, 0).repeat(6, 1)                          # 위 = +y, 6 배 크게
            d = Path("logs/lab/explore")
            d.mkdir(parents=True, exist_ok=True)
            stem = d / f"fail_{time.strftime('%m%d_%H%M%S')}_{self.n:02d}_{reason}"
            with open(stem.with_suffix(".ppm"), "wb") as fo:
                fo.write(f"P6 {img.shape[1]} {img.shape[0]} 255\n".encode() + img.tobytes())
            np.savez(stem.with_suffix(".npz"), cost=c, info=np.array([res, ox, oy]),
                     robot=np.array([p.x, p.y, p.yaw]), goal=np.array([goal["x"], goal["y"]]))
            r0, c0 = int((goal["y"] - oy) / res), int((goal["x"] - ox) / res)
            gv = int(c[r0, c0]) if 0 <= r0 < h and 0 <= c0 < w else None
            self.say(f"못 간 순간 비용지도 저장: {stem}.ppm · 목표 칸 비용 {gv}")
        except Exception as e:                                              # noqa: BLE001 — 기록 실패로 탐색을 멈추진 않음
            self.say(f"비용지도 저장 실패: {e}")

    def cost_grid(self):
        """전역 비용지도 → wiggle 이 읽는 지도 (100 = 막힘(라이다·ToF·비전·위스커), −1 = 모름, 0 = 나머지)"""
        cm = self.cost_msg
        c = np.array(cm.data, dtype=np.int16).reshape(cm.info.height, cm.info.width)
        g = np.where(c < 0, nbv.UNKNOWN, np.where(c >= 100, nbv.OCC, nbv.FREE)).astype(np.int16)
        return g, {"res": cm.info.resolution, "ox": cm.info.origin.position.x, "oy": cm.info.origin.position.y}

    def find_escape(self, p):
        """둘레 (ESCAPE_R 반지름 × ESCAPE_DIRS 방향) 에서 비용 < ESCAPE_COST 인 자리. 가는 법 = 그쪽 보고 앞으로 / 반대쪽 보고 뒤로.
        시간 (거리 ÷ v + 회전 ÷ w) 짧은 순으로 몸 검사 (wiggle ①): 도는 동안·가는 동안 몸 여유가 지금보다 나빠지지 않으면 채택.
        반환: (목표 Pose2D (yaw = 가는 동안 몸 방향), 비용, 앞/뒤) 또는 None"""
        grid, info = self.cost_grid()
        now_clear, _ = wiggle.body_clear(grid, info, p.x, p.y, p.yaw, unknown_wall=False)
        floor = min(0.0, now_clear) - 0.005                                # 지금보다 나빠지지만 않으면 OK (이미 살짝 겹쳐 있을 수 있음)
        cands = []
        r0, r1, dr = ESCAPE_R
        for i in range(int(round((r1 - r0) / dr)) + 1):
            r = r0 + i * dr
            for k in range(ESCAPE_DIRS):
                a = p.yaw + 2 * math.pi * k / ESCAPE_DIRS
                tx, ty = p.x + r * math.cos(a), p.y + r * math.sin(a)
                c = self.cost_here(tx, ty)
                if c is None or c < 0 or c >= ESCAPE_COST or self.tries.chance(tx, ty) == 0.0:
                    continue                                               # 12-20 밤: 두 번 막힌 자리로는 안 뺌 (같은 데로 빼고 또 막히기 고리)
                for fwd in (True, False):
                    head = a if fwd else math.atan2(math.sin(a + math.pi), math.cos(a + math.pi))
                    turn = abs(math.atan2(math.sin(head - p.yaw), math.cos(head - p.yaw)))
                    cands.append((r / ESCAPE_V + turn / ESCAPE_W, c, tx, ty, head, turn, fwd))
        cands.sort(key=lambda t: (t[0], t[1]))
        for t, c, tx, ty, head, turn, fwd in cands:
            n = max(1, int(turn / math.radians(10)))                       # 도는 동안 10° 마다 몸 검사
            d = math.atan2(math.sin(head - p.yaw), math.cos(head - p.yaw))
            if any(wiggle.body_clear(grid, info, p.x, p.y, p.yaw + d * i / n, unknown_wall=False)[0] < floor
                   for i in range(1, n + 1)):
                continue
            if wiggle.line_clear(grid, info, p.x, p.y, tx, ty, head, unknown_wall=False)[0] < floor:
                continue
            return Pose2D(tx, ty, head), c, fwd, t
        return None

    def escape_any(self, p, c, then):
        found = self.find_escape(p)
        if found is None:
            self.say(f"비싼 자리 (비용 {c}) — 둘레 {ESCAPE_R[1]:.1f} m 안에 몸이 갈 수 있는 싼 자리 없음 → 그냥 Nav2")
            return then()
        to, c2, fwd, t = found
        self.say(f"비싼 자리 (비용 {c}) → 좋은 자리로 빼기 ({to.x:+.2f}, {to.y:+.2f}) 비용 {c2} · "
                 f"{'앞으로' if fwd else '뒤로'} · 어림 {t:.1f} s")

        def done(r):
            self.say(f"빼기 {r} · 비용 {self.cost_here(*self.mover_xy())}")
            then()
        self.mover.go(Pose2D(p.x, p.y, to.yaw), "turn", stop=TURN_STOP,
                      done=lambda r: done(r) if r.reason in BROKEN else self.mover.go(to, "straight", stop=ESCAPE_STOP, done=done))

    def turn_ok(self, grid, info, p, head):
        """p 에서 head 까지 제자리로 도는 동안 몸 여유가 지금보다 나빠지지 않나 (10° 마다 분신)"""
        now_clear, _ = wiggle.body_clear(grid, info, p.x, p.y, p.yaw, unknown_wall=False)
        floor = min(0.0, now_clear) - 0.005
        d = math.atan2(math.sin(head - p.yaw), math.cos(head - p.yaw))
        n = max(1, int(abs(d) / math.radians(10)))
        return all(wiggle.body_clear(grid, info, p.x, p.y, p.yaw + d * i / n, unknown_wall=False)[0] >= floor
                   for i in range(1, n + 1)), floor

    def drive_to(self, to, stop, done):
        """Nav2 로 보내되, Nav2 가 약한 경우만 우리가 (12-16 Jasper: "진짜 원인인 부분에서만 운전대를 뺏자")
          가까움 (< NEAR_GOAL) + 도는 것·직선 둘 다 몸 검사 통과 → 우리가 돌고 직진 (Nav2 안 씀)
          뒤쪽 (> BEHIND) + 도는 것 통과 → 우리가 그쪽을 보고 나서 Nav2
          그 밖 / 검사 실패 → 그냥 Nav2"""
        p = self.mover.pose()
        if p is None or self.cost_msg is None:
            return self.mover.go(to, "nav2", stop=stop, done=done)
        dist = math.hypot(to.x - p.x, to.y - p.y)
        head = math.atan2(to.y - p.y, to.x - p.x)
        off = abs(math.atan2(math.sin(head - p.yaw), math.cos(head - p.yaw)))
        if dist >= NEAR_GOAL and off <= BEHIND:
            return self.mover.go(to, "nav2", stop=stop, done=done)
        grid, info = self.cost_grid()
        ok_turn, floor = self.turn_ok(grid, info, p, head)
        if dist < NEAR_GOAL and ok_turn and wiggle.line_clear(grid, info, p.x, p.y, to.x, to.y, head, unknown_wall=False)[0] >= floor:
            self.say(f"가까움 {dist:.2f} m · {math.degrees(off):.0f}° → Nav2 대신 우리가 돌고 직진")
            line_to = Pose2D(to.x, to.y, head)
            return self.mover.go(Pose2D(p.x, p.y, head), "turn", stop=TURN_STOP,
                                 done=lambda r: done(r) if r.reason in BROKEN else self.mover.go(line_to, "straight", stop=NEAR_STOP, done=done))
        if off > BEHIND and ok_turn:
            self.say(f"목표가 뒤쪽 {math.degrees(off):.0f}° → 먼저 우리가 그쪽을 보고 Nav2")
            return self.mover.go(Pose2D(p.x, p.y, head), "turn", stop=TURN_STOP,
                                 done=lambda r: done(r) if r.reason in BROKEN else self.mover.go(to, "nav2", stop=stop, done=done))
        self.say(f"가깝거나 뒤쪽인데 몸 검사 통과 못 함 (거리 {dist:.2f} m, {math.degrees(off):.0f}°) → 그냥 Nav2")
        return self.mover.go(to, "nav2", stop=stop, done=done)

    def on_tof(self, m):
        try:
            from sensor_msgs_py import point_cloud2
            pts = point_cloud2.read_points_list(m, field_names=("x", "y", "z"))
            self.tof_near = sum(1 for p in pts if p.x < TOF_AHEAD)
            self.tof_t = self.clock()
        except Exception:
            pass

    def tof_blocked(self):
        """실패 순간 ToF 가 앞을 막고 있었나 (1 s 안의 장애물 점이 앞 50 cm 안에 3개 이상)"""
        return self.clock() - self.tof_t < TOF_FRESH and self.tof_near >= TOF_MIN_PTS

    def mover_xy(self):
        p = self.mover.pose()
        return (p.x, p.y) if p is not None else (0.0, 0.0)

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
    p = step_params()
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
