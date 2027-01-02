#!/usr/bin/env python3
"""nbv — "어디 서면 회색이 제일 많이 보이나" 판단 모음 (ROS 없음, numpy 만). step ①②④ 의 두뇌. (12-10)

  분신을 세운다:   candidates()  아는 빈칸 중 서도 되는 자리 (25 cm 격자) × 걸어가는 길
  분신의 보고:     gain()        가상 광선 → 보이는 회색 넓이 + 제일 잘 보이는 방향 (뒤 사각지대 빼고)
  고르기:          utility(), pick()   보고 × (1 − 깎기)^거리, 문턱·걸음 대비 수확·서 봤던 자리 거르기
  배우기:          Memory        보일 줄 알았는데 안 보인 칸 → 서로 다른 자리 2번 → 볼 수 없는 칸

쓰는 곳: nodes/navigation/step.py (진짜 로봇·시뮬), tools/lab/nbv_lab.py (가상 탐색 시험대). 둘 다 이 파일을 불러씀
  → 시험대에서 고친 게 그대로 step 에 들어감. 고도화는 여기서.
지도 칸 값: −1 회색(모름) / 0 빈칸 / 100 벽. info = {"res", "ox", "oy"} (map_saver / OccupancyGrid 와 같은 뜻)
"""
import heapq
import math
from dataclasses import dataclass

import numpy as np

UNKNOWN, FREE, OCC = -1, 0, 100

@dataclass
class P:
    """파라미터 (나중에 config 로 모을 것들). 단위: m, rad, 비율"""
    ray_range: float = 5.0               # 이득 셀 때 가상 광선 길이 (낙관 정도). 5 vs 8 비교
    sensor_range: float = 12.0           # 정답 지도에 쏠 때 (진짜 라이다 C1 사양)
    blind: float = math.radians(50)      # 뒤 사각지대 (팬틸트 머리). 실물 스캔으로 다시 잴 것
    n_beams: int = 360                   # 이득 셀 때 광선 수 (1°)
    n_yaws: int = 16                     # 자리마다 시험해 볼 방향 수 (22.5°)
    cand_step: float = 0.25              # 후보 격자 간격
    clearance: float = 0.20              # 후보·길: 벽에서 이만큼 떨어진 칸만 (12-17: 비용지도 부풀리기 0.20 과 같게, 몸 외접원 0.177~0.191)
    discount: float = 0.45               # 1 m 갈 때마다 이득을 이만큼 덜 쳐줌 (높을수록 가까운 데부터 차근차근)
    min_gain: float = 0.10               # m², 이보다 적게 보이면 후보 탈락. 전부 탈락 = 탐색 끝
    unknown_depth: float = 0.5           # 분신의 광선이 회색 안으로 이만큼까지만 셈 (그 너머는 숨은 벽 가능성). None = ray_range 까지
                                         #   12-10: None → 0.5. 첫 발자국 보고 1.39 → 1.02 (실제 1.07) = 허풍 줄임
    min_rate: float = 0.1                # m²/m, 분신의 보고 ÷ 걸어가는 길 이 미만이면 안 감 (걸음 대비 수확). 0 = 안 봄
                                         #   12-10: 끝 무렵 헛걸음 (2.9 m 걸어가서 0.02 m²) 잡기. 0.3 m 안은 안 봄
    unseen_tries: int = 2                # 서로 다른 자리 이만큼에서 "보일 줄 알았는데 안 보인" 칸 = 볼 수 없는 칸 (안 셈)
    no_revisit: float = 0.15             # 이미 서 봤던 자리 이 거리 안은 후보에서 뺌 (같은 자리에서 다시 봐도 새로 보이는 건 없음)
    min_dist: float = 0.0                # m, 걸어가는 길이 이보다 짧은 분신은 안 고름. 시험대(순간이동) 0,
                                         #   step 은 0.30 (12-10: Nav2 도착 기준 0.20 m → 25 cm 앞을 고르니 8 cm 가고 "도착")
    turn_cost: bool = True               # 걸어가는 길에 "도는 데 걸리는 시간"도 더함 (12-11: 도착해서 뒤돌기 115° 4.4 s)
    v: float = 0.08                      # m/s, 직진 속도 (실물 Nav2 vx). 시뮬은 v·w 둘 다 2배라 비율 같음
    w: float = 0.25                      # rad/s, 제자리 회전 속도 (실물 Nav2 wz)
                                         #   도는 시간을 같은 시간 동안 걸을 수 있는 길로 바꿈: 회전각 × v/w (0.32 m/rad → 90° ≈ 0.50 m)



def cast_rays(grid, info, x, y, n_beams, max_range, stop_at_unknown=False):
    """(x, y) 에서 사방으로 광선. 반환: 광선마다 지나간 칸 (rows, cols) 과 "보이나" 표시. 모양 = (n_beams, n_steps)
    광선은 벽(OCC) 칸에서 멈춤 (그 벽 칸까지는 보임). 지도 밖 = 벽처럼 멈춤.
    stop_at_unknown=True: 모르는 칸에서도 멈춤 (정답 지도에서 '정답도 모르는 곳'은 벽처럼 다루려고)"""
    res, ox, oy = info["res"], info["ox"], info["oy"]
    h, w = grid.shape
    ang = np.linspace(0.0, 2 * math.pi, n_beams, endpoint=False)
    dist = np.arange(1, int(max_range / (res / 2)) + 1) * (res / 2)          # 반 칸마다 한 점
    px = x + np.cos(ang)[:, None] * dist[None, :]
    py = y + np.sin(ang)[:, None] * dist[None, :]
    cols = np.floor((px - ox) / res).astype(int)
    rows = np.floor((py - oy) / res).astype(int)
    inside = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
    vals = np.full(rows.shape, OCC, dtype=np.int16)                           # 지도 밖 = 벽
    vals[inside] = grid[rows[inside], cols[inside]]
    stop = vals == OCC
    if stop_at_unknown:
        stop |= vals == UNKNOWN
    blocked_before = np.zeros_like(stop)                                      # 이 점 "앞에" 막힌 게 있었나
    blocked_before[:, 1:] = np.maximum.accumulate(stop, axis=1)[:, :-1]
    visible = ~blocked_before & inside
    return ang, rows, cols, vals, visible


def gain(known, info, x, y, p, unseeable=None):
    """(x, y) 에 서면 모르는 칸이 얼마나 보이나 (m²) + 그때 바라볼 방향 + 그 칸들 (번호 = 행 × 폭 + 열).
    unseeable: 볼 수 없다고 판정된 칸 (True) → 안 셈. 광선은 그대로 지나감 (벽은 아니니까)
    방향마다 뒤 사각지대(p.blind)를 빼고, 보이는 모르는 칸을 셈 (같은 칸은 한 번만). 제일 많이 보이는 방향을 고름.
    ← 고도화 아이디어: unknown_depth (모르는 칸 너머 벽 가능성), 먼 칸은 덜 쳐주기, 경계 근처만 쳐주기, 사각지대 실측"""
    ang, rows, cols, vals, visible = cast_rays(known, info, x, y, p.n_beams, p.ray_range)
    unk = visible & (vals == UNKNOWN)
    if unseeable is not None:                                                 # 볼 수 없는 칸은 안 셈
        inside = (rows >= 0) & (rows < known.shape[0]) & (cols >= 0) & (cols < known.shape[1])
        skip = np.zeros_like(unk)
        skip[inside] = unseeable[rows[inside], cols[inside]]
        unk &= ~skip
    if p.unknown_depth is not None:                                          # 모르는 칸을 일정 거리까지만 셈
        step = info["res"] / 2
        unk &= np.cumsum(vals == UNKNOWN, axis=1) * step <= p.unknown_depth
    w = known.shape[1]
    ids_per_beam = [np.unique(rows[b][unk[b]] * w + cols[b][unk[b]]) for b in range(len(ang))]
    cell = info["res"] ** 2
    best_g, best_yaw, best_ids = 0.0, 0.0, np.zeros(0, dtype=int)
    for yaw in np.linspace(0.0, 2 * math.pi, p.n_yaws, endpoint=False):
        back = yaw + math.pi
        off = np.abs(np.arctan2(np.sin(ang - back), np.cos(ang - back)))     # 각 광선이 "바로 뒤"에서 벗어난 각
        use = [ids_per_beam[b] for b in np.nonzero(off >= p.blind / 2)[0] if len(ids_per_beam[b])]
        ids = np.unique(np.concatenate(use)) if use else np.zeros(0, dtype=int)
        g = len(ids) * cell
        if g > best_g:
            best_g, best_yaw, best_ids = g, float(yaw), ids
    return best_g, best_yaw, best_ids



class Memory:
    """배우기 (12-10 덤: 예측 vs 실제). 칸마다 "보일 거라 셌는데 가서 봐도 회색" 횟수를 지도 좌표로 기억.
    서로 다른 자리 p.unseen_tries 번 실패 = 볼 수 없는 칸 (가구 속, 턱 너머, 라이다 높이 아래 …) → gain 에서 안 셈.
    한 번만으로 정하지 않는 이유: 새로 알게 된 벽에 이번에만 가렸을 수 있음.
    지도 좌표로 기억하는 이유: SLAM 지도는 넓어질 때마다 크기·원점이 바뀜 → 칸 번호가 바뀌어도 같은 칸을 찾게.
    ← 고도화 아이디어: "다른 각도"에서 봤을 때만 세기, 새로 생긴 벽에 가린 건 안 세기, 시간 지나면 잊기"""

    def __init__(self, p):
        self.p = p
        self.misses = {}                       # (kx, ky) → 실패 횟수. kx = round(칸 중심 x / res)

    @staticmethod
    def _key(x, y, res):
        return (int(round(x / res)), int(round(y / res)))

    def unseeable(self, grid, info):
        """지금 지도 칸 모양에 맞춘 '볼 수 없는 칸' 표시 (True)"""
        res, ox, oy = info["res"], info["ox"], info["oy"]
        h, w = grid.shape
        mask = np.zeros((h, w), dtype=bool)
        for (kx, ky), n in self.misses.items():
            if n < self.p.unseen_tries:
                continue
            c, r = int((kx * res - ox) / res), int((ky * res - oy) / res)
            if 0 <= r < h and 0 <= c < w:
                mask[r, c] = True
        return mask

    def learn(self, predicted_ids, info_then, w_then, known_now, info_now):
        """predicted_ids: 예측할 때 센 칸 번호 (그때 지도 기준: 행 × 폭 + 열). known_now: 다 보고 난 뒤 지도.
        아직 회색인 칸에 실패 1. 반환 = 이번에 새로 '볼 수 없음'이 된 칸 수"""
        res = info_then["res"]
        rows, cols = np.divmod(np.asarray(predicted_ids, dtype=int), w_then)
        xs = info_then["ox"] + (cols + 0.5) * res
        ys = info_then["oy"] + (rows + 0.5) * res
        h, w = known_now.shape
        c2 = np.floor((xs - info_now["ox"]) / info_now["res"]).astype(int)
        r2 = np.floor((ys - info_now["oy"]) / info_now["res"]).astype(int)
        ok = (r2 >= 0) & (r2 < h) & (c2 >= 0) & (c2 < w)
        still = np.zeros(len(xs), dtype=bool)
        still[ok] = known_now[r2[ok], c2[ok]] == UNKNOWN
        new = 0
        for x, y in zip(xs[still], ys[still]):
            k = self._key(x, y, res)
            n = self.misses.get(k, 0) + 1
            self.misses[k] = n
            new += n == self.p.unseen_tries
        return new

def paint_scan(grid, info, x, y, yaw, ranges, angle_min, angle_inc, range_min, range_max,
               laser_x=0.078, laser_yaw=math.pi, max_mark=5.0):
    """진짜 라이다 스캔 한 장을 지도(grid, 제자리 수정)에 그림. 반환 = 새로 알게 된 칸 수.
    맞은 광선: 지나간 회색 칸 → 빈칸, 맞은 칸 → 벽 (회색일 때만 바꿈 — SLAM 이 이미 아는 칸은 SLAM 을 믿음).
    안 맞은 광선 (inf·범위 밖): 아무것도 안 함 (유리·뒤 사각지대일 수 있어서 '뚫렸다'고 안 침).
    (x, y, yaw) = 로봇 자세. 라이다는 몸 앞 laser_x, laser_yaw 돌려 달림 (NERI: 0.078 m, 180°).
    12-10: step ④ 를 SLAM 기다리지 않고 하려고 (SLAM 은 15~50 cm 움직여야 넣고, /map 은 5 s 마다) — 시험대 reveal 과 같은 일을 진짜 스캔으로"""
    r = np.asarray(ranges, dtype=float)
    ok = np.isfinite(r) & (r > range_min) & (r < range_max)
    if not ok.any():
        return 0
    ang = angle_min + np.arange(len(r)) * angle_inc + laser_yaw + yaw          # 지도 기준 광선 방향
    lx, ly = x + laser_x * math.cos(yaw), y + laser_x * math.sin(yaw)          # 라이다 자리
    res, ox, oy = info["res"], info["ox"], info["oy"]
    h, w = grid.shape
    before = int((grid != UNKNOWN).sum())
    step = res / 2
    for a, d in zip(ang[ok], r[ok]):
        reach = min(d, max_mark)
        hit = d <= max_mark
        ec = int(np.floor((lx + np.cos(a) * d - ox) / res))                    # 맞은 끝 칸
        er = int(np.floor((ly + np.sin(a) * d - oy) / res))
        t = np.arange(step, reach, step)
        cols = np.floor((lx + np.cos(a) * t - ox) / res).astype(int)
        rows = np.floor((ly + np.sin(a) * t - oy) / res).astype(int)
        inb = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
        if hit:
            inb &= ~((rows == er) & (cols == ec))                              # 끝 칸은 빈칸으로 칠하지 않음
        rr, cc = rows[inb], cols[inb]
        free = grid[rr, cc] == UNKNOWN
        grid[rr[free], cc[free]] = FREE
        if hit and 0 <= er < h and 0 <= ec < w and grid[er, ec] == UNKNOWN:
            grid[er, ec] = OCC
    return int((grid != UNKNOWN).sum()) - before


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def turn_need(x0, y0, yaw0, x, y, yaw):
    """총 회전각 (rad) = 지금 → 가는 방향 + 가는 방향 → 도착 뒤 고른 방향. yaw0 None 이면 0 (모름)
    가는 방향 = 직선 방향으로 어림 (Nav2 길은 휘지만 첫 회전은 대략 이쪽). 아주 가까우면 제자리에서 고른 방향으로만"""
    if yaw0 is None:
        return 0.0
    if math.hypot(x - x0, y - y0) < 0.05:
        return abs(wrap(yaw - yaw0))
    b = math.atan2(y - y0, x - x0)
    return abs(wrap(b - yaw0)) + abs(wrap(yaw - b))


class Tries:
    """12-16 못 갔을 때 벌점 = "거기 갈 수 있을 확률" 어림 (휴리스틱 숫자표 대신 기대값: 점수 = 보고 × 깎기 × 확률).
    지역 (반지름 radius) 마다 성공 s · 실패 f 를 셈:
      한 번도 안 가 봄 → 1 / 실패만 1번 → 1/2 / 실패만 2번 이상 → 0 (이 지역 포기) / 성공이 있으면 (s+1)/(s+f+1)
      실패 순간 ToF 가 앞에 장애물을 확신 (hard) → 0 (진짜 막힘, 한 번에 확정 — 일부러 확인하러 안 감)
    0 이 아니면 다시 고를 수 있지만 거리 깎기 때문에 근처에 왔을 때만 골라짐 (일부러 찾아가지 않음)"""

    def __init__(self, radius=0.30):
        self.radius = radius
        self.items = []                          # [{"x","y","s","f","hard","why","ev"}]  ev = 실패한 사건 번호들, f = 그 수
        self.n_ev = 0

    def _near(self, x, y):
        return [t for t in self.items if math.hypot(t["x"] - x, t["y"] - y) <= self.radius]

    def record(self, x, y, ok, why="", hard=False, event=None):
        """event = 사건 번호 (step 은 걸음 번호). 27-01-02 (리뷰): 한 번 못 간 걸 목표 자리와 멈춘 자리에 따로 적으면서, 둘이 가까우면
        실패 2번으로 세어 한 번에 포기했음 → 같은 사건은 어느 지역에서 봐도 1번. 안 주면 매번 새 사건"""
        near = self._near(x, y)
        t = near[0] if near else None
        if t is None:
            t = {"x": x, "y": y, "s": 0, "f": 0, "hard": False, "why": "", "ev": set()}
            self.items.append(t)
        if ok:
            t["s"] += 1
        else:
            if event is None:
                self.n_ev += 1
                event = ("auto", self.n_ev)
            t["ev"].add(event)
            t["f"] = len(t["ev"])
            t["why"] = why
            t["hard"] = t["hard"] or hard
        return t

    def chance(self, x, y):
        near = self._near(x, y)
        if not near:
            return 1.0
        if any(t["hard"] for t in near):
            return 0.0
        s = sum(t["s"] for t in near)
        f = len(set().union(*(t["ev"] for t in near)))
        if s == 0:
            return 1.0 if f == 0 else (0.5 if f == 1 else 0.0)
        return (s + 1) / (s + f + 1)

    def summary(self):
        gone = [t for t in self.items if t["hard"] or (t["s"] == 0 and t["f"] >= 2)]
        return (f"못 가는 곳 {len(gone)}곳" + ("" if not gone else " — " + ", ".join(
            f"({t['x']:+.2f}, {t['y']:+.2f}) {t['why']}{' ToF' if t['hard'] else ''}" for t in gone)))


def utility(g, d, p, rot=0.0):
    """이득 × (1 − discount)^(거리 + 회전을 길로 바꾼 것). 예: discount 0.45, 2 m 떨어진 4 m² → 4 × 0.55² = 1.21
    회전 비용 (12-11): 90° 돌기 = 0.5 m 더 걷기 (p.v / p.w). p.turn_cost False 면 거리만"""
    eq = d + (rot * p.v / p.w if p.turn_cost else 0.0)
    return g * (1.0 - p.discount) ** eq


def pick(cands, p, visited=()):
    """후보 [{"x","y","yaw","gain","dist","util","ids"}] 중 하나. 없으면 None = 탐색 끝
    빼는 것: 문턱 미만, 이미 서 봤던 자리 (p.no_revisit 안), 걸음 대비 수확 < p.min_rate, 길 < p.min_dist
    ← 고도화 아이디어: 같은 점수면 회전 적은 쪽, 경계 근처 우대, 왔다 갔다 줄이기"""
    ok = [c for c in cands if c["gain"] >= p.min_gain
          and not any(math.hypot(c["x"] - v[0], c["y"] - v[1]) < p.no_revisit for v in visited)
          and (c["dist"] < 0.3 or c["gain"] / c["dist"] >= p.min_rate)          # 걸음 대비 수확 (가까운 데는 안 봄)
          and c["dist"] >= p.min_dist]                                             # 너무 가까우면 운전사가 안 움직임
    return max(ok, key=lambda c: c["util"]) if ok else None

def to_cell(info, x, y):
    return int((y - info["oy"]) / info["res"]), int((x - info["ox"]) / info["res"])


def to_xy(info, r, c):
    return info["ox"] + (c + 0.5) * info["res"], info["oy"] + (r + 0.5) * info["res"]


def safe_cells(known, info, p):
    """서 있어도 되는 칸: 아는 빈칸이고, 아는 벽에서 p.clearance 넘게 떨어짐 (모르는 칸은 벽으로 안 봄 — Nav2 처럼)"""
    k = int(math.ceil(p.clearance / info["res"]))
    occ = known == OCC
    near = np.zeros_like(occ)
    h, w = occ.shape
    pad = np.pad(occ, k)
    for dr in range(-k, k + 1):
        for dc in range(-k, k + 1):
            if dr * dr + dc * dc <= k * k:
                near |= pad[k + dr:k + dr + h, k + dc:k + dc + w]
    return (known == FREE) & ~near


def path_dist(safe, start):
    """로봇 칸에서 갈 수 있는 칸까지 길 거리 (칸 단위, 8방향, 대각선 √2). 못 가면 inf"""
    h, w = safe.shape
    dist = np.full((h, w), np.inf)
    r0, c0 = start
    if not (0 <= r0 < h and 0 <= c0 < w):
        return dist
    dist[r0, c0] = 0.0
    q = [(0.0, r0, c0)]
    steps = [(dr, dc, math.hypot(dr, dc)) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
    while q:
        d, r, c = heapq.heappop(q)
        if d > dist[r, c]:
            continue
        for dr, dc, s in steps:
            r2, c2 = r + dr, c + dc
            if 0 <= r2 < h and 0 <= c2 < w and (safe[r2, c2] or (r2, c2) == (r0, c0)) and d + s < dist[r2, c2]:
                dist[r2, c2] = d + s
                heapq.heappush(q, (d + s, r2, c2))
    return dist



def candidates(known, info, robot, p, unseeable=None, allowed=None, yaw=None):
    """분신 세우기: 서도 되는 칸(safe) 중 로봇에서 갈 수 있는 칸, p.cand_step 격자. allowed: 추가로 허락된 칸 (예: Nav2 비용지도 < 99)
    yaw: 로봇의 지금 방향 (회전 비용용. None 이면 회전 안 셈)"""
    safe = safe_cells(known, info, p)
    if allowed is not None:
        safe &= allowed
    rc = to_cell(info, *robot)
    dist = path_dist(safe, rc) * info["res"]
    k = max(1, int(round(p.cand_step / info["res"])))
    out = []
    for r in range(0, known.shape[0], k):
        for c in range(0, known.shape[1], k):
            if not safe[r, c] or not np.isfinite(dist[r, c]):
                continue
            x, y = to_xy(info, r, c)
            g, cyaw, ids = gain(known, info, x, y, p, unseeable)
            d = float(dist[r, c])
            rot = turn_need(robot[0], robot[1], yaw, x, y, cyaw)
            out.append({"x": x, "y": y, "yaw": cyaw, "gain": g, "dist": d, "turn": rot, "util": utility(g, d, p, rot), "ids": ids})
    return out


