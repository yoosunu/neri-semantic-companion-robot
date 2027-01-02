#!/usr/bin/env python3
"""mover — 이동 함수 하나: go(어디로, 어떻게, 언제 그만) → 결과(성공/실패 + 이유). (12-08, Jasper 설계)

"집으로" 같은 함수를 따로 만들지 않는다. 집도 그냥 장소표의 이름 하나.

  go(to, how="nav2", stop=Stop(), done=콜백)
    to   = 좌표 (x, y) / (x, y, yaw)  또는  장소 이름 "home"  (장소표 → 좌표)
    how  = "nav2"     운전사(MPPI)에게 맡김. 넓은 곳
           "straight" 지금 방향 그대로 똑바로 앞/뒤 (방향을 꺾지 않음). 좁은 곳 — 집 들어가기·나오기
           "turn"     제자리에서 yaw 로 돌기 (to 의 yaw 사용)
           ("crawl"  = 기어가기는 아직 scr_explore 안에 있음 → 나중에 여기로)
    stop = 언제 그만 (도착 기준·시간 제한·진척 없음·앞 장애물)
    done = 끝나면 Result 를 받는 함수

  Result.reason (실패 다루기는 이걸 보고 다음 수를 정한다):
    arrived      도착
    no_path      Nav2 가 실패 (길 없음·복구 실패)
    no_progress  stop.no_progress 초 동안 stop.progress_m 도 못 다가감
    timeout      stop.timeout 초 넘음
    blocked      straight: 가는 쪽 stop.front m 안에 LiDAR 점
    misaligned   straight: 목표 방향과 지금 방향 차이 > MISALIGN_MAX (15°) → 먼저 turn 하라는 뜻. 바로 돌아옴 (기다림 없음)
    no_pose      로봇 위치(TF map→base_footprint)를 모름
    rejected     Nav2 가 목표를 안 받음
    busy         이미 다른 이동 중
    canceled     누가 cancel() 함
    stuck        걸려서 (명령했는데 라이다로 보면 안 움직임) 탈출 모듈이 빼냄 → 자리가 바뀌었으니 부른 쪽이 다시 고름 (12-29 escape.py)
    error        우리 코드에서 예외 (버그) → 바퀴 세우고 어디서 터졌는지 로그 (@safe)

왜 겉은 함수, 속은 콜백인가: ROS 노드 안에서 "도착할 때까지 기다리기"를 하면 노드 전체(구독·타이머)가 멈춘다.
  그래서 go() 는 바로 돌아오고, 끝나면 done(result) 이 불린다.

장소표 (config/places.yaml): 지도(map) 좌표. 탐색(SLAM) 세션은 map 원점 = 출발 자리라서 출발 자리에 따라 표가 다르다.

  혼자 실행 (차례대로, 실패하면 멈춤):  자리[:how] 또는 x,y[,yaw_deg][:how]
  [VM] python3 nodes/navigation/mover.py --sim --set sim_room_1127 home_front:nav2 home_front:turn home:straight
  [VM] python3 nodes/navigation/mover.py --sim 0.3,0 -0.2,0:straight
"""
import argparse
import functools
import json
import math
import struct
import sys
import traceback
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
try:
    from nav2_msgs.msg import CollisionMonitorState
except ImportError:                      # 시험대 (Nav2 없음)
    CollisionMonitorState = None
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Imu, LaserScan, PointCloud2, PointField
from std_msgs.msg import Float32MultiArray, String
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "system"))
import escape  # noqa: E402  (12-29 걸림 알아채기·빠져나오기)
import icp  # noqa: E402
from mounts import TOF_X  # noqa: E402  (12-28 센서 자리는 한 곳에만)

STRAIGHT_V = 0.07        # m/s, 똑바로 가기 속도 (0.05 아래는 브리지가 톡톡 모드)
TURN_W_MAX, TURN_W_MIN = 0.5, 0.15   # rad/s, 돌기 (0.13 아래는 브리지가 톡톡 모드)
K_YAW, K_SIDE = 1.5, 3.0  # straight: 방향 오차·옆 밀림을 되돌리는 세기 (조정 대상)
# 12-17 Jasper: 우리가 직접 하는 움직임에도 ToF 가 지켜야 함 (침대 안쪽으로 돌다가 박음 — 그땐 출발 전 wiggle 판단 뒤 눈 감고 돌았음).
#   ToF 점 (tof_node, tof_link 기준, 장애물 점만) 이 몸이 지나갈 자리에 들어오면 멈추고 blocked_tof. 다음 행동은 부른 쪽이 정함.
BODY_FRONT, BODY_HALF_W = 0.14, 0.13   # m, 몸 앞면 (중심에서), 몸 반폭 (24 cm / 2 + 1 cm)
TOF_STOP_D = 0.08         # m, 직진: 앞면에서 이 거리 안 몸 폭 띠에 점 → 멈춤 (0.07 m/s × ToF 늦음 ~0.35 s ≈ 2.5 cm + 여유)
TOF_TURN_R = 0.21         # m, 회전: 몸 모서리가 쓰는 원 (반지름 0.19) + 2 cm 안 점 → 멈춤
TOF_FRESH = 0.5           # s, 이보다 오래된 ToF 는 안 봄 (ToF 꺼져 있으면 예전처럼 동작)
# 12-17 Jasper: "한 동작이 맞았나" 는 SLAM 을 기다리지 말고 직전·직후 스캔끼리 맞춰 (ICP) 바로 앎 → 남은 만큼 마저.
#   지도 위 목표를 출발할 때 "이만큼 돌고/가라" 는 상대 명령으로 바꿔 두고, 끝났는지는 ICP 가 잰 실제 움직임으로 판단.
ICP_TURN_TOL = math.radians(0.5)   # rad, (12-20 부터 회전은 아래 "멈춤 배우기" 가 정함 — Stop(icp=False) 일 때만 씀)
# 12-20 회전 다시 (Jasper: "깔짝거림 제대로 해결"). 실물 원인 둘:
#   ① 남은 각도에 비례해 느려지다 (K_TURN) 끝에 0.15 rad/s → 무거운 몸이 그 속도에선 안 돎 (브리지 기록 PWM 44, 바퀴 안 굴러감)
#   ② step 의 TURN_STOP 이 일부러 5° 남기고 멈춤 → 매번 1~5° "마저" → 작은 회전은 출발 힘에 지나침 → 왔다 갔다
#   → 일정한 속도로 돌다가 "멈추라 한 뒤 더 도는 양 (관성)" 만큼 일찍 멈춤. 관성은 숫자로 안 박고 ICP 로 매번 재서 배움 (바닥 바뀌어도 따라감).
#     마저 돌기는 "몸이 매번 얼마나 들쭉날쭉한가" (배움) 의 두 배보다 클 때만 → 할 수 없는 정밀도를 쫓지 않음 (Jasper: 틀어져도 상관없게)
TURN_W = 0.35            # rad/s, 일정한 회전 속도 (멈춤 직전까지 안 느려짐. 0.13 아래는 브리지가 못 돎)
COAST0 = math.radians(3.0)        # 관성 첫 값 (배우기 전)
COAST_SPREAD0 = math.radians(1.0) # 관성 들쭉날쭉 첫 값
COAST_GAIN = 0.3                  # 한 번 잰 관성을 이만큼 따라감
COAST_MAX = math.radians(15.0)
TURN_FIX_MIN = math.radians(1.0)  # 마저 돌기 기준의 바닥 (ICP 잡음 ~0.5°)
# 12-20 밤 (Jasper): 턱·문턱에 올라타면 멈추고 그 자리를 "못 감" 으로 표시 → step 이 빼고 다른 길. 기준은 위스커 실측 그대로
#   (whisker.py SLOPE_*, 11-07·08: 평소 ≤ 3.2° / 선 ≤ 2.8° / 올라탄 문턱 5.6~10°). 가속도계는 우리 가속에 속으니 자이로가 조용할 때만 봄
SLOPE_DEG, SLOPE_QUIET, SLOPE_WIN = 4.0, 3.0, 0.5   # °, °/s (자이로 앞뒤·좌우 크기 평균), s
LIFT_DEG = 1.8                    # °, 흔들리는 동안 자이로로 쌓인 실제 기울기 (whisker LIFT_DEG, 11-07 평소 ≤ 1.5°)
BUMP_AHEAD, BUMP_HALF, BUMP_STEP = 0.17, 0.12, 0.04   # m, 표시 = 몸 앞 끝(0.13) 바로 앞, 몸 폭만큼 가로줄
TAP_W = 0.12                      # rad/s, 12-20 저녁: 마저 돌기는 이것보다 느리게 요청 → 브리지 톡톡 (브리지 바닥선 0.13 rad/s 아래, v5.2)
COAST_FILE = Path.home() / "scr_logs" / "turn_coast.json"
ICP_ALONG_TOL = 0.01      # m, 직진 앞뒤가 이보다 틀리면 마저. 옆 밀림은 직진으로 못 고침 → 보고만
ICP_FIXES = 2             # 마저 움직이기 최대 횟수
ICP_SETTLE = 0.3          # s, 멈춘 뒤 이만큼 지나서 찍힌 스캔부터 "후"
ICP_SCANS = 3             # "전"·"후" 장면 = 스캔 이만큼 중앙값
ICP_REUSE = (0.005, math.radians(0.3))   # 직전 "후" 장면 뒤로 odom 이 이만큼도 안 움직였으면 그걸 "전" 으로 다시 씀 (안 기다림)
TOF_MIN_PTS = 2           # 점 이만큼 이상 (ToF 노드가 이미 2 장 연속 확인)
K_TURN = 1.5             # turn: 남은 각도(rad) × 이것 = 회전 속도 (rad/s), TURN_W_MIN~MAX 로 자름
CANCEL_WAIT = 15.0       # s, Nav2 에 취소를 보냈는데 답이 없으면 우리가 끝냄
LASER_YAW, LASER_X = math.pi, 0.078   # URDF: 라이다 0° = 로봇 뒤, 차체 중심 앞 7.8 cm
LOOK_HALF = math.radians(20)          # straight 앞 장애물: 가는 쪽 ±20°
# 12-20 실물: Nav2 운전 중 충돌 감시 TofStop 이 전진을 막아도 Nav2 는 모르고 계속 앞으로 → 진척 30 s 초과로 실패 (판마다 30 s 씩 서 있음).
#   → TofStop 으로 TOFSTOP_REPLAN 넘게 서 있으면 같은 목표를 다시 보냄 = 경로를 새로 짬 (ToF 점은 이미 비용지도에 찍혀 있음).
#   TOFSTOP_TRIES 번 해도 막히면 blocked_tof 로 끝냄 (부른 쪽이 정함).
TOFSTOP_REPLAN = 1.0       # s
TOFSTOP_TRIES = 2
REPLAN_JUMP = 0.20                    # m, nav2: 남은 길이 이만큼 넘게 늘면 Nav2 가 길을 새로 짠 것 (12-15 실물: 의자 우회 중 no_progress)
MISALIGN_MAX = math.radians(15)       # straight: 목표 방향과 지금 방향이 이만큼 넘게 다르면 거절 (misaligned) → 부르는 쪽이 넓은 곳에서 turn
                                      #   (12-08 Jasper: 초정밀. 가짜 로봇에서 15° 출발 → 도착 옆 0.5 cm, 몸 모서리 최대 2.7 cm)

# 12-29 탈출 (Jasper): 걸리면 어떤 이동이든 여기서 스스로 빠져나온 뒤 끝냄. 집 나오기·들어가기만 뺌 (Stop.escape = False)
ESC_FRONT, ESC_BACK = 0.20, 0.17      # m, 밀고 빼기 전·중에 몸 중심에서 이 안에 라이다 점이 있으면 안 감 (몸 앞뒤 0.13~0.14)
ESC_LOOK = 0.15                       # m, 밀기 시작 전에 비용지도로 미리 보는 거리
ESC_RESUME = 3                        # nav2: 앞으로 넘어갔으면 같은 목표를 이어서 감, 한 목표에 이 횟수까지

PLACES = Path(__file__).resolve().parents[2] / "config" / "places.yaml"


@dataclass
class Stop:
    tol: float = 0.03            # m, straight 도착 기준 (nav2 는 Nav2 설정의 도착 기준을 씀)
    yaw_tol: float = 0.05        # rad, turn 도착 기준
    timeout: float = 120.0       # s
    no_progress: float = 45.0    # s, 이 시간 동안
    progress_m: float = 0.05     # m, 이만큼도 못 다가가면 no_progress (turn 은 rad 로 봄)
    front: float = 0.0           # m, straight: 가는 쪽 이 거리 안에 점이 있으면 blocked (0 = 안 봄)
    tof: bool = True             # straight(앞으로)·turn 중 ToF 가 몸 지나갈 자리에 점을 보면 blocked_tof (12-17)
    icp: bool = True             # straight·turn 끝에 ICP 로 실제 움직임을 재고 남은 만큼 마저 (12-17)
    tilt: bool = True            # 12-20 밤: 올라타면 (기울기 ≥ SLOPE_DEG) 멈추고 tilt. 집 나오기·들어가기 (발닦개) 는 끔
    escape: bool = True          # 12-29: 걸리면 탈출 (escape.py). 집 나오기·들어가기는 끔 (집 통로에서 밀고 비틀면 안 됨)


@dataclass
class Result:
    ok: bool
    reason: str
    to: "Pose2D"
    how: str
    elapsed: float = 0.0
    left: float = -1.0           # 남은 거리 m (turn 은 rad)
    end: "Pose2D" = None         # 끝난 자리 (모르면 None)
    icp: object = None           # icp.Match: 출발 장면 대비 실제 움직임 (몸 기준). None = 안 잼
    residual: tuple = None       # (앞뒤 m, 옆 m, 회전 rad): 명령한 상대 움직임 − ICP 가 잰 움직임. 마저 움직인 뒤 값
    fixes: int = 0               # 마저 움직인 횟수

    def __str__(self):
        text = f"{self.how} → {self.reason} ({self.elapsed:.1f} s, 남은 {self.left:.2f})"
        if self.icp is not None:
            if self.icp.ok and self.residual is not None:
                r = self.residual
                text += (f" | ICP 남은 차이 앞뒤 {r[0] * 100:+.1f} cm 옆 {r[1] * 100:+.1f} cm 회전 {math.degrees(r[2]):+.2f}°"
                         f" (마저 {self.fixes}번{', 모름: ' + '/'.join(self.icp.weak) if self.icp.weak else ''})")
            else:
                text += " | ICP 못 믿음"
        if self.end is None:
            return text
        text += f" | 끝 ({self.end.x:+.3f}, {self.end.y:+.3f}, {math.degrees(self.end.yaw):+.1f}°)"
        dx = self.end.x - self.to.x
        dy = self.end.y - self.to.y
        if self.to.yaw is None:                    # 목표에 방향이 없으면 거리만
            return text + f" · 목표까지 {math.hypot(dx, dy) * 100:.1f} cm"
        ux, uy = math.cos(self.to.yaw), math.sin(self.to.yaw)   # 목표 방향 단위벡터
        fwd = dx * ux + dy * uy                    # 목표 방향으로 지나쳤나(+) 못 미쳤나(−)
        side = -dx * uy + dy * ux                  # 목표 방향 기준 왼쪽(+) / 오른쪽(−) 밀림
        turn = math.degrees(wrap(self.end.yaw - self.to.yaw))
        return text + f" · 목표 기준 앞뒤 {fwd * 100:+.1f} cm, 옆 {side * 100:+.1f} cm, 방향 {turn:+.1f}°"


@dataclass
class Job:
    """지금 하는 이동 하나 (self.job). go() 가 만들고 finish() 가 None 으로 돌려놓음"""
    to: "Pose2D"                 # 목표 자세 (yaw None = 방향 상관없음) — resolve 결과
    how: str                     # nav2 / straight / turn
    stop: Stop                   # 언제 그만
    done: object                 # 끝나면 부를 함수 (Result 를 받음). 없으면 None
    t0: float                    # 시작 시각 s
    start: "Pose2D"              # 출발 자세
    name: str = None             # 이름으로 불렀으면 "home" 등, 좌표면 None
    best: float = None           # 지금까지 가장 작았던 남은 거리 (progress 가 갱신)
    best_t: float = 0.0          # 그 시각 → no_progress 판단
    line: float = None           # straight: 따라갈 직선의 방향 (rad). 목표에 yaw 가 있으면 그것, 없으면 출발 방향
    handle: object = None        # nav2: Nav2 목표 손잡이 (받아지면 채움, 취소할 때 씀)
    cancel: str = None           # 취소 이유 (cancel() 이 채움)
    cancel_t: float = 0.0        # 취소 보낸 시각
    escapes: int = 0             # 12-29: 이 이동에서 탈출한 횟수
    replans: int = 0             # 12-20 nav2: TofStop 때문에 목표를 다시 보낸 횟수
    # 12-17 ICP 검사 (straight / turn)
    before: object = None        # "전" 장면 (몸 좌표 점). None 이고 icp 면 pre 단계에서 모음
    o0: tuple = None             # 출발 때 odom 자세 (ICP 출발점 = odom 이 말한 움직임)
    cmd: tuple = None            # 명령한 상대 움직임 (앞, 옆, 회전) — 출발 자세 기준
    pre_since: float = None      # "전" 장면 기다리는 중 (시각)
    verify_since: float = None   # 멈추고 "후" 장면 기다리는 중 (시각)
    end_reason: str = None       # 움직임이 끝난 이유 (검사 뒤 보고할 것)
    end_left: float = -1.0
    fixes: int = 0
    tol: float = None            # 마저 움직일 때의 도착 기준 (turn rad / straight m). None = stop 값
    m: object = None             # 마지막 ICP 결과
    move_t0: float = None        # 실제로 움직이기 시작한 시각 (자이로 배우기에 보낼 회전 시간)
    stop_yaw: float = None       # 12-20 turn: 멈추라 한 순간의 odom 방향 (관성 재기)
    seg_yaw: float = None        # 12-20 turn: 이번 회전 조각을 시작한 odom 방향
    seg_sign: float = None       # 12-20 저녁 turn: 이번 조각 시작 때 남은 각도 부호 (바뀌면 = 넘어감 → 멈춤)
    seg_err: float = None        # 12-20 turn: 그때 남은 각도

@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float = None     # rad. 목표에선 None = 방향 상관없음


def wrap(a):
    """각도를 −π ~ +π 로 (359° 와 −1° 를 같은 걸로)"""
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    """v 를 lo ~ hi 안으로 자름"""
    return max(lo, min(hi, v))


def load_places(name, path=PLACES):
    """config/places.yaml 의 한 묶음 → {"home": (x, y, yaw_rad)}. yaml 의 yaw 는 도(°)"""
    if not name:
        return {}
    data = yaml.safe_load(Path(path).read_text())
    places = {}
    for place_name, v in data[name].items():          # v = [x, y] 또는 [x, y, yaw_deg]
        yaw = math.radians(float(v[2])) if len(v) > 2 else None
        places[place_name] = Pose2D(float(v[0]), float(v[1]), yaw)
    return places


def safe(fn):
    """콜백용 안전벨트. rclpy 는 콜백에서 예외가 나면 spin 까지 올라가 노드 전체가 죽는다 (= 바퀴는 마지막 명령 그대로).
    그래서: 어디서 무슨 값으로 터졌는지 로그 (traceback) → 바퀴 세움 → Nav2 목표도 취소 → 지금 이동을 "error" 로 끝냄.
    버그를 고치는 게 아니라 버그가 터졌을 때 "반드시 끝난다" 약속을 지키고 고칠 단서를 남기는 것."""
    @functools.wraps(fn)
    def run(self, *a, **k):
        try:
            return fn(self, *a, **k)
        except Exception:
            self.node.get_logger().error(f"[go] {fn.__name__} 에서 예외 → 바퀴 세움\n{traceback.format_exc()}")
            try:
                self.drive(0.0, 0.0)
                self.esc.abort()
                j = self.job
                if j is not None:
                    if j.how == "nav2" and j.handle:
                        j.handle.cancel_goal_async()       # Nav2 도 바퀴를 굴리고 있으니 같이 세움
                    self.finish("error", -1.0)
            except Exception:
                self.node.get_logger().error(f"[go] 정리 중 또 예외\n{traceback.format_exc()}")
    return run


class Mover:
    """아무 노드에나 붙여 쓰는 이동 담당. 바퀴는 한 번에 하나의 이동만 (busy)."""

    def __init__(self, node, places=None):
        self.node = node
        self.places = places or {}
        self.halted = False                  # 사람이 멈췄나. 다시 움직이게 하려면 False 로
        self.job = None                      # 지금 이동: Job (위 @dataclass). 없으면 None
        self.scan = None
        self.ahead_pt = (math.nan, math.nan)
        self.cm_stop_since = None                            # 12-20: 충돌 감시가 TofStop 으로 세우기 시작한 시각
        if CollisionMonitorState is not None:
            node.create_subscription(CollisionMonitorState, "collision_monitor_state", self.on_cm_state, 10)
        self.grav, self.grav_ref, self.bump_pts, self.last_v = deque(), None, [], 0.0   # 12-20 밤 기울기 지킴이
        self.imu_t, self.gbias, self.gtilt, self.tilt_note_t = None, [0.0, 0.0], [0.0, 0.0], 0.0
        node.create_subscription(Imu, "imu", self.on_imu, 50)
        self.bump_pub = node.create_publisher(PointCloud2, "/bump/cloud", 1)
        node.create_timer(1.0, self.publish_bump)            # 전역 costmap 이 지도 커질 때 층을 새로 만들면 자국이 사라짐 → 1 s 마다 다시
        self.tf = Buffer() # save tf topics during for few secs.
        self.pose_err = ""
        self.tf_listener = TransformListener(self.tf, node)
        self.nav = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.cmd_pub = node.create_publisher(TwistStamped, "cmd_vel", 10)
        self.scans = deque(maxlen=8)                         # 최근 스캔 (ICP 장면용)
        self.last_after = None                               # (odom 자세, 장면) — 직전 검사의 "후" (다음 "전" 으로 다시 씀)
        node.create_subscription(LaserScan, "scan", self.on_scan, 5)
        self.turn_pub = node.create_publisher(String, "gyro/turn_check", 10)   # 회전마다 odom vs ICP → gyro_learner (두 번째 선생님)
        self.coast, self.coast_spread = COAST0, COAST_SPREAD0                # 12-20 회전 관성 (배움, 파일에 남김)
        try:
            c = json.loads(COAST_FILE.read_text())
            self.coast, self.coast_spread = float(c["coast"]), float(c["spread"])
        except Exception:
            pass
        self.tof_pts, self.tof_t = [], -1e9                 # ToF 장애물 점 (몸 기준 x, y), 받은 시각
        node.create_subscription(PointCloud2, "tof/points", self.on_tof, 5)
        # 12-29 탈출
        self.watch, self.esc = escape.StuckWatch(), escape.Escape(EscapeEnv(self))
        self.cmd_now = (0.0, 0.0, -1e9)                     # 바퀴로 가는 명령 (Nav2 것도 우리 것도) v, w, 받은 시각
        self.motor = (None, -1e9)                           # 양쪽 PWM 중 큰 것, 시각
        self.wheel_far, self.wheel_xy, self.wheel_t = 0.0, None, -1e9   # 바퀴가 말하는 이동 거리 (쌓음)
        self.tilt_now = (None, -1e9)                        # 출발 전보다 기운 각 °, 시각 (자이로가 조용할 때만 갱신)
        self.path_ok = None                                 # step 이 채움: (sign, m) → 비용지도로 막혔으면 이유 글
        self.stuck_at, self.stuck_sign, self.after_esc = None, 1.0, None
        self.esc_pub = node.create_publisher(Float32MultiArray, "escape/drive", 10)
        node.create_subscription(TwistStamped, "cmd_vel", self.on_cmd, 20)
        node.create_subscription(Float32MultiArray, "motor_out", self.on_motor, 20)
        node.create_subscription(Odometry, "wheel_odom", self.on_wheel, 20)
        node.create_timer(0.1, self.tick)

    # ------------------------------------------------------------------ 바깥에서 쓰는 것
    def pose(self): # for getting robot pose in map frame
        """지도 위 로봇 (x, y, yaw). 모르면 None"""
        try:
            t = self.tf.lookup_transform("map", "base_footprint", Time()) # map에서 보면 base_footprint는 Time() 시점에 어디에 있나. Time(): 가장 최근 값(TF의 경우 관례)
            # map: 원점 = SLAM 시작 자리, base_footprint: 로봇 몸 기준점 => 바퀴 사이 바닥 한 가운데.
        except Exception as e: # exceptions when TF never arrived (just started, SLAM not up). bridge dead → no exception, returns the last (stale) pose
            self.pose_err = str(e).splitlines()[0][:160]   # 12-20 저녁: no_pose 로 판이 끝난 이유를 남김 (3 판 연속, 원인 미상)
            return None # can return reason for no_pose
            
        q = t.transform.rotation # quaternion: qx, qy, qz, qw
        siny = 2 * (q.w * q.z + q.x * q.y)          # 바닥 로봇이면 x = y = 0 → 2·w·z
        cosy = 1 - 2 * (q.y * q.y + q.z * q.z)      #                         → 1 − 2·z²
        yaw = math.atan2(siny, cosy) # formulation to convert quaternion to yaw
        return Pose2D(t.transform.translation.x, t.transform.translation.y, yaw)

    # the main function for moving the robot to a target location
    def go(self, to, how="nav2", stop=None, done=None):
        # 27-01-02 (리뷰): 늘 복사본을 씀. 예전엔 스캔이 한 번 늦으면 j.stop.icp = False 가 NEAR_STOP 같은 공용 설정까지 바꿔서, 그 뒤 모든 이동이 ICP 확인 없이 감
        stop = replace(stop) if stop else Stop() # specific stop conditions or default Stop()
        target = self.resolve(to) # target location with to, to: string or tuple

        # 27-01-02 (리뷰): 사람이 멈춤 (cancel("canceled")) → 이어서 부르는 이동도 전부 거절. 예전엔 "돌기 취소 → 그다음 직진" 이 시작됨
        if self.halted:
            return self.report(done, Result(False, "canceled", target, how))

        # exception: if already moving, return busy result
        if self.job:
            return self.report(done, Result(False, "busy", target, how)) 

        pose = self.pose() # get the current pose of the robot in map frame (x, y, yaw)
        # exception: if pose is None, return no_pose result
        if pose is None:
            return self.report(done, Result(False, "no_pose", target, how))

        now = self.clock() # current time in seconds
        
        # define the job (Job dataclass) with all necessary information for the movement
        self.job = Job(to=target, how=how, stop=stop, done=done, t0=now, start=pose,
                       name=to if isinstance(to, str) else None, best_t=now)

        # logging
        self.say(f"go {to if isinstance(to, str) else ''}({target.x:.2f}, {target.y:.2f}) ({how}) 시작")

        # when nav2(mppi) drives
        if how == "nav2": 
            self.start_nav2(pose)
        # when drives just straight in the current direction
        elif how == "straight":
            if target.yaw is not None:
                # exception: too far off from the target direction → refuse; the caller turns first where it is safe to turn
                if abs(wrap(target.yaw - pose.yaw)) > MISALIGN_MAX:
                    return self.finish("misaligned", abs(wrap(target.yaw - pose.yaw)))
                self.job.line = target.yaw
            else:
                self.job.line = pose.yaw # save the current yaw to job.line for straight driving
        # when turns to a specific yaw
        elif how == "turn":
            # when yaw is None
            if target.yaw is None: 
                return self.finish("rejected", -1.0) # failed to turn because no yaw is provided
        # when failed with other reasons
        else:
            return self.finish("rejected", -1.0)
        if stop.icp:
            self.icp_setup(self.job, pose)
        return True

    def icp_setup(self, j, pose):
        """지도 위 목표 → 출발 자세 기준 상대 명령. "전" 장면: 직전 "후" 를 다시 쓰거나 (안 움직였으면), 새로 모음"""
        yaw = j.to.yaw if j.to.yaw is not None else (j.line if j.line is not None else pose.yaw)
        dx, dy = j.to.x - pose.x, j.to.y - pose.y
        c, s = math.cos(-pose.yaw), math.sin(-pose.yaw)
        if j.how == "turn":
            j.cmd = (0.0, 0.0, wrap(j.to.yaw - pose.yaw))
        else:
            j.cmd = (c * dx - s * dy, s * dx + c * dy, wrap(yaw - pose.yaw))
        j.o0 = self.odom_pose()
        if j.o0 is None:
            return
        j.move_t0 = self.clock()
        if self.last_after is not None:
            o, P = self.last_after
            if (math.hypot(j.o0[0] - o[0], j.o0[1] - o[1]) < ICP_REUSE[0] and abs(wrap(j.o0[2] - o[2])) < ICP_REUSE[1]):
                j.before = P
                return
        j.pre_since = self.clock()                              # tick 이 장면을 모을 때까지 안 움직임 (~0.3 s)

    def on_cm_state(self, m):
        stop = m.action_type == 1 and m.polygon_name == "TofStop"   # 1 = STOP
        if not stop:
            self.cm_stop_since = None
        elif self.cm_stop_since is None:
            self.cm_stop_since = self.clock()

    # when canceling the current movement, either by user or by watchdog
    def cancel(self, reason="canceled"):
        if reason == "canceled":
            self.halted = True
        j = self.job

        # exception: if no job, return
        if not j:
            return

        if self.esc.active:                                 # 12-29: 탈출 중에 그만 (Ctrl+C 등) → 바퀴부터 0
            self.esc.abort()
            return self.finish_now(reason, -1.0)

        # when job is nav2, save reason and time, and cancel the goal
        #   27-01-02 (리뷰): 아직 수락 전이면 (handle 없음) 바로 끝내지 않고 기다림 → 수락되는 순간 on_nav_accepted 가 취소.
        #   예전엔 여기서 끝내 버려서, 늦게 수락된 목표를 아무도 취소하지 않고 Nav2 혼자 운전
        if j.how == "nav2":
            j.cancel, j.cancel_t = reason, self.clock()
            if j.handle: # handle mean, nav2 goal is accepted or not
                j.handle.cancel_goal_async()            # 답(on_nav_result)이 오면 끝냄
        else:
            self.finish(reason, -1.0)

    # ------------------------------------------------------------------ 12-20 밤: 기울기 지킴이 (턱에 올라타면 멈춤 + 표시)
    @safe
    def on_imu(self, m):
        """위스커 캡슐 그대로 (11-07·08, whisker.py check_lift·check_slope):
          흔들림은 빨리 왔다 돌아가고, 올라선 건 기운 채 남는다 → 흔들리는 동안(자이로 앞뒤·좌우가 조용하지 않음)엔 판정 안 함.
          흔들림 동안 자이로로 실제로 몸이 기운 각을 쌓고 (가속도계와 달리 우리 가속에 안 속음), 잦아들면 가속도(중력 방향)로 자세를 봄.
          올라탐 = 가속도 자세가 출발 전보다 SLOPE_DEG 이상 기움 **그리고** 자이로로 쌓은 실제 기울기도 LIFT_DEG 이상.
          12-20 밤 1220n: 가속도만 봤더니 출발 0.5 s 의 밀기(가속)에 4.7°·5.1° 고스트 2번 → 자이로 확인을 붙임"""
        st = m.header.stamp
        t = st.sec + st.nanosec * 1e-9 if st.sec else self.clock()     # 위스커 교훈: IMU 찍힌 시각으로 (처리 시각이면 dt ≈ 0)
        dt = 0.05 if self.imu_t is None else min(0.2, max(0.0, t - self.imu_t))
        self.imu_t = t
        a, g = m.linear_acceleration, m.angular_velocity
        gx, gy = math.degrees(g.x) - self.gbias[0], math.degrees(g.y) - self.gbias[1]
        self.grav.append((t, a.x, a.y, a.z, math.hypot(gx, gy)))
        while self.grav and t - self.grav[0][0] > SLOPE_WIN:
            self.grav.popleft()
        full = len(self.grav) >= 5 and t - self.grav[0][0] >= 0.8 * SLOPE_WIN
        quiet = full and sum(x[4] for x in self.grav) / len(self.grav) < SLOPE_QUIET
        j = self.job
        if not quiet:                                            # 흔들리는 중: 실제 기운 각만 쌓음
            self.gtilt[0] += gx * dt
            self.gtilt[1] += gy * dt
            return
        arr = np.array([x[1:4] for x in self.grav])
        v = np.median(arr, axis=0)                               # 축마다 가운데 값 (튄 샘플 하나에 안 끌려감)
        v = v / max(float(np.linalg.norm(v)), 1e-6)
        if j is None:                                            # 서 있음 = 출발 전 자세 (매번 새로) + 자이로 영점 + 쌓은 기울기 0
            self.grav_ref = v
            self.gbias = [0.9 * b + 0.1 * (b + d) for b, d in zip(self.gbias, (gx, gy))]
            self.gtilt = [0.0, 0.0]
            return
        if self.grav_ref is None:
            return
        tilt = math.degrees(math.acos(float(np.clip(np.dot(v, self.grav_ref), -1.0, 1.0))))
        self.tilt_now = (tilt, self.clock())                     # 12-29: 탈출이 봄 (문턱인지, 다 내려왔는지)
        if not j.stop.tilt or j.cancel or j.verify_since is not None or self.esc.active:
            return
        lift = math.hypot(*self.gtilt)
        if tilt < SLOPE_DEG / 2:
            self.gtilt = [0.0, 0.0]                              # 자세가 바닥으로 돌아옴 → 흔들림 동안 쌓인 건 다 되돌아온 것 (자이로 잡음 안 쌓이게)
        if tilt < SLOPE_DEG:
            return
        if lift < LIFT_DEG:
            if self.clock() - self.tilt_note_t > 2.0:
                self.tilt_note_t = self.clock()
                self.say(f"가속도 기울기 {tilt:.1f}° 지만 자이로로 실제 기운 건 {lift:.1f}° → 우리 가속 (무시)")
            return
        sign = -1.0 if (j.how == "straight" and self.last_v < 0) else 1.0   # Nav2 는 앞으로만
        self.say(f"올라탐: 자세 {tilt:.1f}° · 자이로로 기운 각 {lift:.1f}° ({j.how}) → 멈춤, {'뒤' if sign < 0 else '앞'} 자리를 '못 감' 으로 표시")
        self.mark_bump(sign)
        self.drive(0.0, 0.0)
        self.gtilt = [0.0, 0.0]
        if j.how == "nav2":
            self.cancel("tilt")
        else:
            self.finish_now("tilt", -1.0)

    def mark_bump(self, sign, p=None):
        p = p or self.pose()
        if p is None:
            return
        c, s = math.cos(p.yaw), math.sin(p.yaw)
        cx, cy = p.x + sign * BUMP_AHEAD * c, p.y + sign * BUMP_AHEAD * s
        k = int(round(BUMP_HALF / BUMP_STEP))
        for i in range(-k, k + 1):
            o = i * BUMP_STEP
            self.bump_pts.append((cx - o * s, cy + o * c))
        self.publish_bump()

    def publish_bump(self):
        if not self.bump_pts:
            return
        m = PointCloud2()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = "map"
        m.height, m.width = 1, len(self.bump_pts)
        m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
        m.is_bigendian, m.point_step, m.is_dense = False, 12, True
        m.row_step = 12 * len(self.bump_pts)
        m.data = b"".join(struct.pack("<fff", float(x), float(y), 0.1) for x, y in self.bump_pts)
        self.bump_pub.publish(m)

    # ------------------------------------------------------------------ 도구

    # for exception for busy
    @property
    def busy(self):
        return self.job is not None

    # for logging
    def say(self, text):
        self.node.get_logger().info(f"[go] {text}")
        
    # for calculating the current time in seconds    
    def clock(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    # for resolving the target location from a string or tuple
    def resolve(self, to):
        """이름 → 장소표 좌표. 좌표는 (x, y) 또는 (x, y, yaw)"""

        # when string
        if isinstance(to, str):
            # exception: if the place not defined
            if to not in self.places:
                raise KeyError(f"장소표에 없음: {to} (있는 것: {', '.join(self.places) or '없음'})")
            return self.places[to]
        
        # when Pose2D
        if isinstance(to, Pose2D):
            return to

        # when tuple
        yaw = None
        if len(to) > 2 and to[2] is not None:
            yaw = float(to[2])
        return Pose2D(float(to[0]), float(to[1]), yaw)

    # for drive, publish cmd_vel linear and angular velocity to the robot
    def drive(self, v, w):
        m = TwistStamped()
        m.header.frame_id = "base_link"
        m.header.stamp = self.node.get_clock().now().to_msg()

        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.cmd_pub.publish(m)
        if v != 0.0:
            self.last_v = float(v)

    # for reporting
    def report(self, done, result):
        self.say(str(result))
        if done:
            done(result)
        return False

    # ------------------------------------------------------------------ 12-29 탈출 (escape.py 에 몸을 빌려줌)
    def on_cmd(self, m):
        self.cmd_now = (m.twist.linear.x, m.twist.angular.z, self.clock())

    def on_motor(self, m):
        if len(m.data) >= 2:
            self.motor = (max(abs(m.data[0]), abs(m.data[1])), self.clock())

    def on_wheel(self, m):
        p = m.pose.pose.position
        if self.wheel_xy is not None:
            d = math.hypot(p.x - self.wheel_xy[0], p.y - self.wheel_xy[1])
            if d < 0.2:                                          # 브리지가 다시 켜지면 0 으로 튐 → 안 셈
                self.wheel_far += d
        self.wheel_xy, self.wheel_t = (p.x, p.y), self.clock()

    def watch_stuck(self, j):
        """명령한 만큼 라이다로 안 움직이면 True (이미 처리 시작함)"""
        if not j.stop.escape or j.cancel or j.verify_since is not None or j.pre_since is not None:
            self.watch.reset()
            return False
        now = self.clock()
        v, w, t = self.cmd_now
        if now - t > escape.CMD_FRESH:
            v = w = 0.0
        why = self.watch.feed(now, v, w, self.odom_pose())
        if why is None:
            return False
        self.watch.reset()
        self.stuck_sign = -1.0 if v < -0.01 else 1.0
        self.say(f"걸림: {why} ({j.how}) → 탈출")
        if j.how == "nav2":
            self.cancel("stuck")                                 # Nav2 가 바퀴를 놓은 뒤 (on_nav_result) 시작
        else:
            self.drive(0.0, 0.0)
            self.finish_now("stuck", -1.0)
        return True

    def start_escape(self, reason, left):
        """finish_now 가 부름: 끝내기 전에 먼저 빠져나옴. 이동(job)은 살아 있음 = 그동안 busy"""
        self.stuck_at = self.pose()
        self.after_esc = (reason, left)
        self.watch.reset()
        self.job.escapes += 1
        self.job.verify_since = self.job.pre_since = None
        self.drive(0.0, 0.0)
        self.esc.start(self.clock(), back_first=reason == "tilt")

    def tick_escape(self, j):
        out = self.esc.tick(self.clock())
        if out is None:
            return
        reason, left = self.after_esc
        took = self.clock() - self.esc.t0
        if out == "back" and reason != "tilt" and self.stuck_at is not None:
            self.mark_bump(self.stuck_sign, self.stuck_at)       # 못 넘고 되돌아 나온 자리 = 못 감 (tilt 는 이미 표시함)
        self.say(f"탈출 성공 ({'넘어감' if out == 'fwd' else '되돌아 나옴'}) {took:.1f} s")
        if out == "fwd" and j.how == "nav2" and j.escapes <= ESC_RESUME:
            pose = self.pose()
            if pose is not None:                                 # 넘었으면 가던 길을 이어서 감. 표시 안 함 (지나갈 수 있는 자리)
                self.say(f"가던 목표로 계속 ({j.escapes}/{ESC_RESUME})")
                j.cancel, j.handle, j.best, j.best_t, j.replans = None, None, None, self.clock(), 0
                self.cm_stop_since = None
                return self.start_nav2(pose)
        self.finish_now(reason, left, escaped=True)

    # finish the current job and report the result
    def finish(self, reason, left):
        j = self.job
        if (j is not None and j.how in ("straight", "turn") and j.stop.icp and j.before is not None
                and j.verify_since is None and reason in ("arrived", "blocked", "blocked_tof")):
            self.drive(0.0, 0.0)                                # 12-17: 멈추고 ICP 로 실제 움직임 재기 (tick_verify)
            j.end_reason, j.end_left, j.verify_since = reason, left, self.clock()
            return False
        return self.finish_now(reason, left)

    def finish_now(self, reason, left, escaped=False):
        if reason in ("stuck", "tilt") and self.job is not None and self.job.stop.escape and not escaped:
            return self.start_escape(reason, left)               # 12-29: 걸린 채로 끝내지 않음
        j, self.job = self.job, None # j = the current job, self.job = None (finish and initialize)

        # if straight or turning, send velocity zero to stop
        if j.how in ("straight", "turn"):
            self.drive(0.0, 0.0)
        ok = reason == "arrived"
        elapsed = self.clock() - j.t0
        end = self.pose()                          # 끝난 자리 → 결과 줄에 같이 찍음 (tf2_echo 안 봐도 되게)
        res = None
        if j.m is not None and j.m.ok and j.cmd is not None:
            res = (j.cmd[0] - j.m.dx, j.cmd[1] - j.m.dy, wrap(j.cmd[2] - j.m.dth))
        return self.report(j.done, Result(ok, reason, j.to, j.how, elapsed, left, end, j.m, res, j.fixes))


    def on_scan(self, m):
        self.scan = m
        self.scans.append(m)

    def odom_pose(self):
        try:
            t = self.tf.lookup_transform("odom", "base_footprint", Time())
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def scene(self, since):
        """since 뒤에 찍힌 스캔 ICP_SCANS 장 → 몸 좌표 점. 아직 모자라면 None"""
        ss = [m for m in self.scans if Time.from_msg(m.header.stamp).nanoseconds * 1e-9 > since]
        if len(ss) < ICP_SCANS:
            return None
        ss = ss[-ICP_SCANS:]
        r = icp.median_ranges([m.ranges for m in ss])
        return icp.to_body(r, ss[0].angle_min, ss[0].angle_increment, LASER_X, LASER_YAW)

    def on_tof(self, m):
        try:
            from sensor_msgs_py import point_cloud2
            self.tof_pts = [(p[0] + TOF_X, p[1]) for p in point_cloud2.read_points_list(m, field_names=("x", "y"))]
            self.tof_t = self.clock()
        except Exception:
            pass

    def tof_hits(self, how):
        """몸이 지나갈 자리의 ToF 점 수. straight = 앞면 앞 TOF_STOP_D 띠 (몸 폭), turn = 모서리 원 TOF_TURN_R 안"""
        if self.clock() - self.tof_t > TOF_FRESH:
            return 0
        if how == "straight":
            return sum(1 for x, y in self.tof_pts if BODY_FRONT < x < BODY_FRONT + TOF_STOP_D and abs(y) < BODY_HALF_W)
        return sum(1 for x, y in self.tof_pts if math.hypot(x, y) < TOF_TURN_R)

    def nearest_ahead(self, sign): # for avoiding conflict by checking the nearest LiDAR point in front of the robot
        """가는 쪽(앞 sign=+1 / 뒤 −1) ±20° 안 가장 가까운 LiDAR 점까지 거리 (몸 중심 기준, m). 스캔 없으면 inf"""
        m = self.scan # m: LaserScan

        # exception: if no scan, return infinity
        if m is None:
            return math.inf

        heading = 0.0 if sign > 0 else math.pi # front: 0, back: pi(180°)
        best = math.inf # init with inf and keep discounting
        self.ahead_pt = (math.nan, math.nan)                     # 12-20: 가장 가까운 점 (몸 기준) — 막혔을 때 기록용

        for i, r in enumerate(m.ranges): # index, r: range

            # exception: pass if r doesn't make sense (not in range_min and range_max)
            if not (m.range_min < r < m.range_max):
                continue

            # revising with info of NERI's body & LiDAR position, calculating the angle and x, y coordinates of the point  
            angle_laser = m.angle_min + i * m.angle_increment   # 라이다 기준 각도
            angle_body = angle_laser + LASER_YAW                  # 몸 기준 각도 (라이다가 거꾸로 달림)
            px = r * math.cos(angle_body) + LASER_X               # 몸 중심 기준 점 x (라이다가 7.8 cm 앞)
            py = r * math.sin(angle_body)                         # 몸 중심 기준 점 y

            bearing = math.atan2(py, px)                          # 몸 중심에서 그 점을 보는 각도
            off = abs(wrap(bearing - heading))                    # 가는 쪽에서 벗어난 각도
            if off < LOOK_HALF and math.hypot(px, py) < best:
                best = math.hypot(px, py)
                self.ahead_pt = (px, py)
        return best

    # ------------------------------------------------------------------ nav2
    def start_nav2(self, pose):
        # init
        j = self.job
        tx, ty, tyaw = j.to.x, j.to.y, j.to.yaw
        yaw = tyaw if tyaw is not None else math.atan2(ty - pose.y, tx - pose.x)   # 방향이 없으면 가는 쪽을 봄

        # pose
        ps = PoseStamped()
        ps.header.frame_id = "map" # id: map
        ps.header.stamp = self.node.get_clock().now().to_msg() # time: stamp
        ps.pose.position.x, ps.pose.position.y = float(tx), float(ty) # position: x, y
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2) # orientation: quaternion (z, w) for yaw

        # goal
        goal = NavigateToPose.Goal()
        goal.pose = ps

        # exception: if nav2 server is not available, return rejected result
        if not self.nav.wait_for_server(timeout_sec=2.0):
            return self.finish("rejected", -1.0)

        # future: send goal to nav2 server asynchronously, with feedback and result callbacks    
        fut = self.nav.send_goal_async(goal, feedback_callback=lambda fb: self.on_nav_feedback(fb, j)) # on_nav_feedback below
        fut.add_done_callback(lambda f: self.on_nav_accepted(f, j))

    @safe
    def on_nav_feedback(self, fb, j):
        d = float(fb.feedback.distance_remaining) # distance remaining which is following to the goal
        if self.job is j and d > 0.0:
            self.progress(j, d)
        # 12-20 밤 (Jasper): Nav2 가 막히면 알리지 않고 자기 복구 (제자리 회전·기다리기·뒤 안 보는 후진, 최대 6 번) 로 오래 섬.
        #   → 복구를 한 번이라도 시작하면 바로 취소 → step 이 받아 "비싼 자리면 빼기 → 다음 목표"
        if self.job is j and not j.cancel and int(getattr(fb.feedback, "number_of_recoveries", 0)) > 0:
            self.say(f"Nav2 복구 시작 (막힘, 남은 {d:.2f} m) → 취소하고 step 에 넘김")
            self.cancel("nav2_stuck")
        # no exception but ok, errors gonna be caught in upper safe() wrapper

    @safe
    def on_nav_accepted(self, fut, j):
        h = fut.result()

        # exception: if the job is not the current job → nobody owns this goal any more, cancel it
        if self.job is not j:
            if h.accepted:
                h.cancel_goal_async()
            return
        
        # exception: if the goal is not accepted by nav2, return rejected result
        if not h.accepted:
            return self.finish(j.cancel or "rejected", -1.0)

        j.handle = h # handler

        # exception: if the job is canceled, cancel the goal asynchronously
        if j.cancel:
            h.cancel_goal_async()

        # get result    
        h.get_result_async().add_done_callback(lambda f: self.on_nav_result(f, j))

    @safe
    def on_nav_result(self, fut, j):
        # exception: if the job is not the current job, return
        if self.job is not j:
            return     
                                
        status = fut.result().status # 4 SUCCEEDED, 5 CANCELED, 6 ABORTED

        left = j.best if j.best is not None else -1.0 # distance left

        # 12-20: TofStop 으로 다시 보내기 → 끝내지 않고 같은 목표를 새로 보냄 (경로 다시 짜기)
        if j.cancel == "replan":
            j.cancel, j.handle, j.best, j.best_t = None, None, None, self.clock()
            self.cm_stop_since = None
            pose = self.pose()
            if pose is None:
                return self.finish("no_pose", left)
            return self.start_nav2(pose)

        # exception: if the job is canceled, return finish with cancel reason and left distance
        if j.cancel:
            return self.finish(j.cancel, left)

        # finish with arrived if status is 4, no_path if status is 6, and canceled for other statuses, with left distance    
        if status == 4:
            self.finish("arrived", 0.0)
        elif status == 6:
            self.finish("no_path", left)
        else:
            self.finish("canceled", left)

    # ------------------------------------------------------------------ 진척·시간 (모든 how 공통)
    def progress(self, j, left): # did progress or not
        need = j.stop.progress_m if j.how != "turn" else 0.05   # 이만큼은 줄어야 진척으로 침 (m, turn 은 rad)
        first = j.best is None
        # 12-15: Nav2 가 길을 새로 짜면 (의자를 확신하고 돌아가는 길) 남은 길이 확 늘어남 → 예전 최고 기록을 못 깨서 잘 가는데도 no_progress.
        #   남은 길이 REPLAN_JUMP 넘게 늘면 = 새 길 → 기록을 지금 값으로 새로 시작 (nav2 만. straight·turn 은 남은 양이 늘 일이 없음)
        replanned = (not first) and j.how == "nav2" and left > j.best + REPLAN_JUMP
        if replanned:
            self.node.get_logger().info(f"[go] 새 길: 남은 길 {j.best:.2f} → {left:.2f} m, 진척 기록 다시 시작")
            j.best, j.best_t = left, self.clock()
            return
        improved = (not first) and left < j.best - need
        if first or improved: # best None: first record, left < j.best - 기준: 지금까지 최고 기록보다 기준만큼 더 가까워졌을 때
            # reason of 0.05: robot can be shaked or twisted a bit anyway
            # 0.05 gonna be revised with param later
            j.best, j.best_t = left, self.clock() # record the new one and time 

    def watchdog(self, j, left):
        """시간 제한·진척 없음 → 이유. 괜찮으면 None"""
        now, s = self.clock(), j.stop
        if now - j.t0 > s.timeout:
            return "timeout"
        if now - j.best_t > s.no_progress:
            return "no_progress"
        return None

    # ------------------------------------------------------------------ ticks for every 0.1 s
    @safe
    def tick(self): 
        j = self.job # init

        # exception
        if not j: 
            return

        # 12-29: 탈출 중이면 그것만. 아니면 걸렸는지부터
        if self.esc.active:
            return self.tick_escape(j)
        if self.watch_stuck(j):
            return

        # 12-17 ICP: 움직이기 전 "전" 장면 모으기 / 멈춘 뒤 "후" 장면으로 재기
        if j.pre_since is not None:
            P = self.scene(j.pre_since)
            if P is None:
                if self.clock() - j.pre_since > 2.0:            # 스캔이 안 옴 → ICP 없이 그냥 감
                    j.pre_since, j.stop.icp = None, False
                return
            j.before, j.pre_since, j.o0 = P, None, self.odom_pose()
            j.move_t0 = self.clock()
        if j.verify_since is not None:
            return self.tick_verify(j)
        
        # driver: nav2
        if j.how == "nav2":
            # exception
            if j.cancel:
                if self.clock() - j.cancel_t > CANCEL_WAIT:
                    self.finish(j.cancel, j.best or -1.0)   # Nav2 가 취소에 답을 안 함
                return

            # 12-20: TofStop 으로 서 있으면 목표 다시 보내기 (길 새로 짜기), 여러 번 해도 막히면 blocked_tof
            if j.handle and self.cm_stop_since is not None and self.clock() - self.cm_stop_since > TOFSTOP_REPLAN:
                if j.replans < TOFSTOP_TRIES:
                    j.replans += 1
                    self.say(f"ToF 정지 {self.clock() - self.cm_stop_since:.1f} s → 같은 목표 다시 보냄 (길 새로 짜기, {j.replans}/{TOFSTOP_TRIES})")
                    self.cancel("replan")
                else:
                    self.cancel("blocked_tof")
                return

            # 12-20 밤 (Jasper): Nav2 운전엔 시간 제한·"남은 거리 안 줄어듦" 없음. 기어가는 로봇이라 오래 걸릴 수 있고, 못 가는 건
            #   no_path (Nav2 가 길을 못 짬) 로만 판단. 끼임은 Nav2 자기 진척 확인(20 s 에 3 cm·11°) → 복구 시작 → 아래 on_nav_feedback 이 넘김
            return

        # pose: straight / turn    
        pose = self.pose()
        # exception
        if pose is None:
            self.drive(0.0, 0.0)
            return self.finish("no_pose", -1.0)

        # driver: straight
        if j.how == "straight":
            self.tick_straight(j, pose)
        # driver: turn    
        else:
            self.tick_turn(j, pose)

    # helping methods for straight and turn driving
    def tick_straight(self, j, pose):
        """목표 점을 지나는 직선 (방향 = 목표 yaw, 없으면 출발 방향) 을 따라 목표 점의 "그 직선 위 위치"까지 앞/뒤로.
        옆으로 밀리면 되돌리고, 방향이 틀어지면 되돌린다 (좁은 틈에서 몸이 꺾이면 끼니까)."""
        tx, ty = j.to.x, j.to.y

        h = j.line
        ux, uy = math.cos(h), math.sin(h) # 직선 방향 단위벡터

        to_x, to_y = tx - pose.x, ty - pose.y        # 로봇 → 목표 화살표
        along = to_x * ux + to_y * uy                 # 직선 따라 남은 거리 (+ 앞, − 뒤)  = 화살표의 직선 방향 성분
        side = to_x * uy - to_y * ux                  # 직선에서 왼쪽으로 밀린 거리       = 화살표의 직선 수직 성분

        self.progress(j, abs(along))

        # within tolerance, finish with arrived
        if abs(along) < (j.tol if j.tol is not None else j.stop.tol):
            return self.finish("arrived", abs(along))

        sign = 1.0 if along > 0 else -1.0
        if j.stop.front > 0 and self.nearest_ahead(sign) < j.stop.front:
            px, py = self.ahead_pt                                                   # 12-20: 집 앞 정지 원인 보기 (무엇이 막았나)
            self.say(f"앞 막힘: 몸 기준 점 ({px:+.3f}, {py:+.3f}) m · 중심에서 {math.hypot(px, py) * 100:.1f} cm (기준 {j.stop.front * 100:.0f} cm)")
            return self.finish("blocked", abs(along))
        if j.stop.tof and sign > 0 and self.tof_hits("straight") >= TOF_MIN_PTS:     # 뒤는 ToF 가 못 봄
            return self.finish("blocked_tof", abs(along))

        why = self.watchdog(j, abs(along))
        if why:
            return self.finish(why, abs(along))

        # handling
        heading_err = wrap(h - pose.yaw)              # 선보다 얼마나 비스듬한가 (+ = 선이 왼쪽)
        # wrap(h - pose.yaw): heading error
        fix_heading = K_YAW * heading_err             # 비스듬함 되돌리기
        fix_side = -K_SIDE * side * sign              # 옆 밀림 되돌리기 (후진이면 부호가 뒤집힘)
        w = fix_heading + fix_side # means handle
        w = clamp(w, -TURN_W_MAX, TURN_W_MAX)
        self.drive(sign * STRAIGHT_V, w)

    def tick_verify(self, j):
        """멈춘 뒤 ICP_SETTLE 지나 찍힌 스캔으로 "후" 장면 → 실제 움직임 → 남은 만큼 마저 (최대 ICP_FIXES) 또는 보고"""
        P = self.scene(j.verify_since + ICP_SETTLE)
        if P is None:
            if self.clock() - j.verify_since > 3.0:
                return self.finish_now(j.end_reason, j.end_left)
            return
        o = self.odom_pose()
        if o is None or j.o0 is None:
            return self.finish_now(j.end_reason, j.end_left)
        dx, dy = o[0] - j.o0[0], o[1] - j.o0[1]
        c, s = math.cos(-j.o0[2]), math.sin(-j.o0[2])
        guess = (c * dx - s * dy, s * dx + c * dy, wrap(o[2] - j.o0[2]))   # odom 이 말한 움직임 = ICP 출발점
        m = icp.match(j.before, P, guess)
        j.m = m
        self.last_after = (o, P)
        if j.how == "turn" and j.fixes == 0 and m.ok and "회전" not in m.weak and j.move_t0 is not None:   # 첫 회전만 (마저 돌기는 짧아 잡음)
            self.turn_pub.publish(String(data=json.dumps({"odom": guess[2], "icp": m.dth,
                                                          "dur": j.verify_since - j.move_t0})))
        if not m.ok or j.end_reason != "arrived" or j.fixes >= ICP_FIXES:
            return self.finish_now(j.end_reason, j.end_left)
        pose = self.pose()
        if pose is None:
            return self.finish_now(j.end_reason, j.end_left)
        if j.how == "turn":
            left = wrap(j.cmd[2] - m.dth)
            self.learn_coast(j, m)
            # 몸이 해낼 수 있는 가장 작은 회전 = 관성 (출발하자마자 멈춰도 그만큼 돎) · 매번 들쭉날쭉한 양의 두 배 → 그보다 작은 차이는 안 쫓음
            fix_min = max(TURN_FIX_MIN, self.coast, 2.0 * self.coast_spread,
                          j.tol if j.tol is not None else j.stop.yaw_tol)   # 12-20 저녁: 허용값 (TURN_STOP 5°) 안이면 안 쫓음
            if abs(left) <= fix_min or "회전" in m.weak:
                return self.finish_now("arrived", abs(left))
            self.say(f"ICP: {math.degrees(m.dth):+.2f}° 돌았음 (명령 {math.degrees(j.cmd[2]):+.2f}°) → {math.degrees(left):+.2f}° 마저 "
                     f"(기준 {math.degrees(fix_min):.1f}°)")
            j.to = Pose2D(j.to.x, j.to.y, wrap(pose.yaw + left))
            j.tol = None
        else:
            ang = wrap(j.line - (j.start.yaw if j.start else pose.yaw)) if j.line is not None else 0.0
            u = (math.cos(ang), math.sin(ang))                   # 직선 방향 (출발 몸 기준)
            left = (j.cmd[0] - m.dx) * u[0] + (j.cmd[1] - m.dy) * u[1]
            if abs(left) <= ICP_ALONG_TOL or "앞뒤" in m.weak:
                return self.finish_now("arrived", abs(left))
            self.say(f"ICP: 직선으로 {(m.dx * u[0] + m.dy * u[1]) * 100:+.1f} cm 감 → {left * 100:+.1f} cm 마저")
            j.to = Pose2D(pose.x + left * math.cos(j.line), pose.y + left * math.sin(j.line), j.to.yaw)
            j.tol = ICP_ALONG_TOL                                 # 0.07 m/s × 0.1 s 틱 = 7 mm 씩
        j.fixes += 1
        j.verify_since, j.best, j.best_t = None, None, self.clock()
        j.seg_yaw = j.stop_yaw = j.seg_sign = None               # 새 회전 조각

    def learn_coast(self, j, m):
        """멈추라 한 뒤 더 돈 양 = ICP 로 잰 최종 회전 − 멈추라 한 순간 odom 회전 (12-20). 충분히 속도가 붙은 조각만 배움"""
        if (not m.ok or "회전" in m.weak or j.stop_yaw is None or j.seg_yaw is None or j.o0 is None
                or j.end_reason != "arrived"):
            return
        seg = wrap(j.stop_yaw - j.seg_yaw)                   # 이번 조각에서 멈추라 할 때까지 돈 양 (odom)
        if abs(seg) < 2 * self.coast or abs(seg) < math.radians(10):
            return                                           # 속도가 덜 붙음 → 관성이 다름
        d = 1.0 if seg > 0 else -1.0
        obs = d * wrap(m.dth - wrap(j.stop_yaw - j.o0[2]))   # 멈추라 한 뒤 실제로 더 돈 양 (+ = 더 돎)
        if not 0.0 <= obs < COAST_MAX:                       # 12-20 저녁: 덜 돈 것 (음수) = 끌림, 관성 아님 → 안 배움 (1220h: -3.5° → 관성 0)
            return
        old = self.coast
        self.coast_spread += COAST_GAIN * (abs(obs - self.coast) - self.coast_spread)
        self.coast = min(COAST_MAX, max(0.0, self.coast + COAST_GAIN * (obs - self.coast)))
        self.say(f"회전 관성: 이번 {math.degrees(obs):+.2f}° → 배운 값 {math.degrees(old):.2f} → {math.degrees(self.coast):.2f}° "
                 f"(들쭉날쭉 {math.degrees(self.coast_spread):.2f}°)")
        try:
            COAST_FILE.parent.mkdir(parents=True, exist_ok=True)
            COAST_FILE.write_text(json.dumps({"coast": self.coast, "spread": self.coast_spread}))
        except Exception:
            pass

    def tick_turn(self, j, pose):
        err = wrap(j.to.yaw - pose.yaw)
        self.progress(j, abs(err))
        if j.stop.icp and j.before is not None:                  # 12-20: 일정 속도 + 관성만큼 일찍 멈춤 (ICP 가 끝에서 확인)
            o = self.odom_pose()
            if j.seg_yaw is None and o is not None:
                j.seg_yaw, j.seg_err = o[2], abs(err)
            if j.seg_sign is None:
                j.seg_sign = 1.0 if err > 0 else -1.0
            # 12-20 저녁: 관성이 0 으로 배워지면 "남은 각도 ≤ 0" 이라 영영 안 멈추고 좌우로 흔듦 (1220h 집 앞 20 s).
            #   → 목표를 넘어가면 (남은 각도 부호가 바뀌면) 바로 멈춤. 남은 건 끝의 ICP 가 마저 (톡톡)
            crossed = (1.0 if err > 0 else -1.0) != j.seg_sign
            if abs(err) <= self.coast or crossed:
                j.stop_yaw = o[2] if o is not None else None
                return self.finish("arrived", abs(err))
            why = self.watchdog(j, abs(err))
            if why:
                return self.finish(why, abs(err))
            if j.stop.tof and self.tof_hits("turn") >= TOF_MIN_PTS:
                return self.finish("blocked_tof", abs(err))
            w = TURN_W if j.fixes == 0 else min(TAP_W, K_TURN * abs(err))   # 12-20 저녁: 마저 돌기 = 톡톡 (몇 도를 0.35 로 쫓으면 넘침)
            self.drive(0.0, (1.0 if err > 0 else -1.0) * w)
            return
        if abs(err) < (j.tol if j.tol is not None else j.stop.yaw_tol):
            return self.finish("arrived", abs(err))
        why = self.watchdog(j, abs(err))
        if why:
            return self.finish(why, abs(err))
        if j.stop.tof and self.tof_hits("turn") >= TOF_MIN_PTS:
            return self.finish("blocked_tof", abs(err))
        speed = clamp(K_TURN * abs(err), TURN_W_MIN, TURN_W_MAX)   # 많이 남으면 빠르게, 거의 다 오면 느리게
        direction = 1.0 if err > 0 else -1.0                        # + = 왼쪽(반시계)
        self.drive(0.0, direction * speed)


class EscapeEnv:
    """escape.Escape 에 센서·바퀴를 이어 줌 (12-29)"""

    def __init__(self, mv):
        self.mv = mv

    def pose(self):
        return self.mv.odom_pose()

    def wheel(self):
        return self.mv.wheel_far if self.mv.clock() - self.mv.wheel_t < 0.5 else None

    def force(self):
        f, t = self.mv.motor
        return f if self.mv.clock() - t < 0.5 else None

    def tilt(self):
        a, t = self.mv.tilt_now
        return a if self.mv.clock() - t < 1.0 else None

    def front_clear(self, sign):
        """막혔으면 이유 글, 비었으면 None. 앞 = 라이다·ToF(낭떠러지 포함), 뒤 = 라이다만. 출발 전엔 비용지도도 (낭떠러지·가구 자국)"""
        mv = self.mv
        if mv.scan is None or mv.clock() - Time.from_msg(mv.scan.header.stamp).nanoseconds * 1e-9 > 1.0:
            return "라이다 끊김"
        d = mv.nearest_ahead(sign)
        if d < (ESC_FRONT if sign > 0 else ESC_BACK):
            return f"{'앞' if sign > 0 else '뒤'} {d * 100:.0f} cm 에 라이다 점"
        if sign > 0 and mv.tof_hits("straight") >= TOF_MIN_PTS:
            return "앞에 ToF 점"
        if mv.esc.move is None and mv.path_ok is not None:
            return mv.path_ok(sign, ESC_LOOK)
        return None

    def push(self, speed, cap):
        self.mv.esc_pub.publish(Float32MultiArray(data=[float(speed), float(cap)]))

    def twist(self, sign):
        self.mv.drive(0.0, sign * TURN_W)

    def stop(self):
        self.push(0.0, 0.0)
        self.mv.drive(0.0, 0.0)

    def say(self, text):
        self.mv.say(text)


# ---------------------------------------------------------------------- 혼자 실행: 여러 걸음 차례대로
def parse_step(s):
    """"home:straight" / "0.3,0:nav2" / "0.3,0,90" → (to, how)"""
    to, _, how = s.partition(":") # no use ':'
    how = how or "nav2" # if string doesn't have ':', how = nav2
    if to[0].isdigit() or to[0] in "-.": # location or coordinates
        v = [float(x) for x in to.split(",")] # make list
        to = Pose2D(v[0], v[1], math.radians(v[2]) if len(v) > 2 else None) # degree to radians
    return to, how


def main():
    ap = argparse.ArgumentParser(description="go() 시험: 걸음들을 차례대로, 실패하면 멈춤")
    ap.add_argument("steps", nargs="+", help="자리[:how] 또는 x,y[,yaw_deg][:how]  (how = nav2 / straight / turn)")
    ap.add_argument("--set", default="", help="config/places.yaml 의 장소 묶음 이름")
    ap.add_argument("--sim", action="store_true", help="시뮬 시계(/clock)를 따름")
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO) #init  (Ctrl+C 를 우리가 잡아야 ROS 가 살아 있는 채로 Nav2 취소를 보낼 수 있음)
    node = Node("mover", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)] if a.sim else []) # make node

    mv = Mover(node, load_places(a.set)) # make move instance
    steps = [parse_step(s) for s in a.steps]
    state = {"i": 0, "waiting": True, "done": False} # memos

    def next_step(result=None):
        if result is not None and not result.ok:
            node.get_logger().warn(f"[go] {state['i']}번째에서 멈춤: {result.reason}")
            state["done"] = True
            return
        if state["i"] >= len(steps):
            node.get_logger().info("[go] 전부 끝")
            state["done"] = True
            return
        to, how = steps[state["i"]]
        state["i"] += 1
        mv.go(to, how, done=next_step) # move self and call next_step when done like chains

    def kick(): # kick to start when clock & TF ready
        if state["waiting"] and mv.clock() > 0 and mv.pose() is not None:
            state["waiting"] = False
            next_step()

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
            for _ in range(20):                             # cancel() 은 요청을 줄에 세우기만 함 → spin 해야 실제로 나감.
                rclpy.spin_once(node, timeout_sec=0.1)      #   Nav2 답이 와서 끝날 때까지 (최대 2 s) 돌리고 나서 노드를 없앰
                if not mv.busy:
                    break
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
