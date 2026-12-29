"""height_map_core — ToF 가 본 것을 높이까지 기억하는 지도, 계산 부분 (ROS 없음). 12-29 Jasper 와 설계.

  왜: 비용지도의 ToF 층은 ① SLAM 지도가 커질 때 통째로 비워지고 ② 떠 있는 침대 밑으로 바닥이 보이면 지워지고
      ③ 높이를 버림 → 점이 뭉친 휴지처럼 보이고 침대를 자꾸 잊음 (new_1228b: 27 분에 지도가 한 줄 커지자 ToF 만 본 칸 165 → 23).
  무엇을: 5 cm 칸마다 기억
      낮은 것 (2~12 cm, 바닥에 놓임)  보면 점수 +, 그 자리 바닥이 보이면 −0.5
      뜬 판   (12~50 cm)              높이 4 cm 칸별 점수. 바닥이 보여도 안 지움 (침대 밑 바닥은 원래 보임).
                                       그 높이를 빛이 그냥 지나가면 −0.5 (규칙 4: 다시 봤는데 없으면 지운다)
      바닥    본 횟수
  50 cm: ToF 는 1 m 앞에서 높이 ~45 cm 까지 봄 → "ToF 가 뭔가 봤으면 못 들어감, 안 보이면 (책상 상판) 들어감" (Jasper 12-29)
  확인 (new_1228b 녹화): 침대 21 cm 판, 누운 청소기, 다용도실 문턱, 의자, 이불, 변기, 신발장·신발 → Jasper 가 전부 맞다고 함.

  한계: SLAM 이 지도를 크게 고치면 이미 적은 칸은 안 따라감 (규칙 2, 아직). 얇은 발닦개 (~1 cm 아래) 는 ToF 가 못 봄.
"""
import math

import numpy as np

RES = 0.05                         # m, 칸 (SLAM 지도와 같음)
HALF_SIZE = 20.0                   # m, 집(원점) 둘레 ±20 m 를 처음부터 다 잡아 둠 → 지도가 커져도 다시 안 만듦
LOW_MIN, LOW_MAX = 0.02, 0.12      # m, 바닥에 놓인 것
HANG_MAX = 0.50                    # m, 이 위는 안 막음
BAND = 0.04                        # m, 뜬 판 높이 칸
N_BAND = int(math.ceil((HANG_MAX - LOW_MAX) / BAND - 1e-9))
MAX_RANGE = 1.0                    # m, 이보다 먼 점은 칸이 굵어서 안 씀
FLOOR_TOL = 0.05                   # m, 바닥 줄: 평소와 이만큼 안이면 바닥, 이보다 가까우면 낮은 것
LOW_FROM_FLOOR_ROW = 0.04          # m, 바닥 줄이 본 낮은 것의 높이 (정확히 모름)
SCORE_CAP = 60.0                   # 점수 상한 (오래 본 것도 치우면 곧 잊게)
LOW_ON, HANG_ON = 9.0, 6.0         # 이 점수부터 "있음"
FRAME_CAP = 3.0                    # 한 장이 칸 하나에 줄 수 있는 점수 상한 → 낮은 것 3 장, 뜬 판 2 장은 봐야 적힘 (한 장 튐 방지)
SEEN_GONE = 0.5                    # 다시 봤는데 없을 때 빼는 점수
HANG_MIN_CELLS, LOW_MIN_CELLS = 8, 5     # 이보다 작은 덩어리는 튄 것으로 보고 안 냄
FILL_R = 2.3                       # 칸, 뜬 판 사이 틈 메우기 반지름 (~10 cm. 몸 24 cm 라 이 틈은 어차피 못 지나감)
SPREAD = (-0.045, 0.0, 0.045)      # rad, ToF 칸 폭 (5.6°) 을 3 점으로


def dilate(mask, offsets):
    out = np.zeros_like(mask)
    h, w = mask.shape
    for dr, dc in offsets:
        r0, r1, c0, c1 = max(dr, 0), min(h + dr, h), max(dc, 0), min(w + dc, w)
        out[r0:r1, c0:c1] |= mask[r0 - dr:r1 - dr, c0 - dc:c1 - dc]
    return out


DISK = [(r, c) for r in range(-2, 3) for c in range(-2, 3) if math.hypot(r, c) <= FILL_R]


def close_gaps(mask):
    """불렸다가 다시 줄임 = 틈 메우기 (바깥 테두리는 그대로)"""
    return ~dilate(~dilate(mask, DISK), DISK)


def drop_small(mask, min_cells):
    """붙어 있는 칸이 min_cells 보다 적은 덩어리를 뺌 (8 방향)"""
    left = {tuple(p) for p in np.argwhere(mask)}
    out = np.zeros_like(mask)
    while left:
        start = left.pop()
        group, todo = [start], [start]
        while todo:
            r, c = todo.pop()
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    n = (r + dr, c + dc)
                    if n in left:
                        left.remove(n)
                        group.append(n)
                        todo.append(n)
        if len(group) >= min_cells:
            rr, cc = zip(*group)
            out[rr, cc] = True
    return out


class HeightMap:
    def __init__(self, sensor_x, sensor_z, floor_base):
        """floor_base: 8×8 빈 바닥 거리 m (바닥 칸 아니면 nan) = tof_floor.json"""
        self.sensor_x, self.sensor_z = sensor_x, sensor_z
        self.base = np.asarray(floor_base, float)
        self.is_floor = ~np.isnan(self.base)
        step = math.radians(45.0) / 8
        self.row_tan = np.tan((3.5 - np.arange(8)) * step)[:, None] * np.ones((1, 8))
        self.col_ang = np.ones((8, 1)) * ((3.5 - np.arange(8)) * step)[None, :]
        self.n = int(round(2 * HALF_SIZE / RES))
        self.low = np.zeros((self.n, self.n), np.float32)
        self.floor = np.zeros((self.n, self.n), np.uint16)
        self.hang = np.zeros((N_BAND, self.n, self.n), np.float32)
        self.frames = 0

    # ---------------------------------------------------------------- 자리
    def to_map(self, dist, ang, pose):
        """센서 앞 거리·좌우 각 → 지도 칸 (줄, 열)"""
        x = self.sensor_x + dist
        y = dist * np.tan(ang)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        mx = pose[0] + c * x - s * y
        my = pose[1] + s * x + c * y
        row = np.floor((my + HALF_SIZE) / RES).astype(int)
        col = np.floor((mx + HALF_SIZE) / RES).astype(int)
        return np.clip(row, 0, self.n - 1), np.clip(col, 0, self.n - 1)

    # ---------------------------------------------------------------- 한 장 넣기
    def add(self, grid, pose, known_wall=None):
        """grid: 8×8 거리 m (못 믿는 칸 nan), pose: 찍힌 순간의 (x, y, yaw) 지도 기준,
        known_wall: 8×8 bool, 라이다가 이미 아는 벽인 칸 (없으면 전부 아님)"""
        self.frames += 1
        valid = ~np.isnan(grid)
        g = np.where(valid, grid, 0.0)
        height = self.sensor_z + g * self.row_tan
        wall = np.zeros((8, 8), bool) if known_wall is None else known_wall

        floor_ok = self.is_floor & valid & (np.abs(g - np.nan_to_num(self.base)) < FLOOR_TOL)
        floor_near = self.is_floor & valid & (g < np.nan_to_num(self.base) - FLOOR_TOL) & ~wall
        body = ~self.is_floor & valid & (g < MAX_RANGE) & (height >= LOW_MIN) & (height < HANG_MAX) & ~wall
        low = floor_near | (body & (height < LOW_MAX))
        hang = body & (height >= LOW_MAX)

        self.pass_through(g, valid, pose)                     # 먼저 빼고, 그다음 더함 (방금 본 것이 이김)
        self.see_floor(g[floor_ok], self.col_ang[floor_ok], pose)
        band = np.clip(((height[hang] - LOW_MAX) / BAND).astype(int), 0, N_BAND - 1)
        self.put(self.low, g[low], self.col_ang[low], pose)
        self.put(self.hang, g[hang], self.col_ang[hang], pose, band)

    def put(self, score, dist, ang, pose, band=None):
        """점들을 칸 점수로. 한 장이 칸 하나에 FRAME_CAP 까지만"""
        if len(dist) == 0:
            return
        cells = []
        for spread in SPREAD:
            r, c = self.to_map(dist, ang + spread, pose)
            cells.append(np.column_stack([r, c] if band is None else [band, r, c]))
        cell, count = np.unique(np.concatenate(cells), axis=0, return_counts=True)
        at = tuple(cell.T)
        score[at] = np.minimum(score[at] + np.minimum(count, FRAME_CAP), SCORE_CAP)

    def see_floor(self, dist, ang, pose):
        """바닥에 닿은 빛은 닿기 직전 구간도 바닥 3 cm 위까지 훑고 감 → 그 구간에 낮은 것이 없음"""
        if len(dist) == 0:
            return
        cells = []
        for part in np.arange(0.65, 1.001, 0.07):             # 끝의 35 % 구간: 빛 높이 = 센서 높이 × (1 − part) < 3 cm
            for spread in SPREAD:
                cells.append(np.column_stack(self.to_map(dist * part, ang + spread, pose)))
        cell = np.unique(np.concatenate(cells), axis=0)
        at = tuple(cell.T)
        self.low[at] = np.maximum(self.low[at] - SEEN_GONE, 0.0)
        self.floor[at] = np.minimum(self.floor[at] + 1, 60000)

    def pass_through(self, g, valid, pose):
        """위를 보는 줄: 빛이 어느 높이를 막힘없이 지나갔으면 그 자리 그 높이엔 판이 없음.
        끝 15 cm, 그리고 끝점 높이와 8 cm 안은 뺌 (비스듬히 닿는 판을 스스로 지우지 않게)"""
        up = valid & ~self.is_floor & (self.row_tan > 0)
        if not up.any():
            return
        dist, tan, ang = g[up], self.row_tan[up], self.col_ang[up]
        for x in np.arange(0.20, MAX_RANGE, RES):
            z = self.sensor_z + x * tan
            z_end = self.sensor_z + dist * tan
            ok = (x < dist - 0.15) & (z_end - z > 0.08) & (z >= LOW_MAX) & (z < HANG_MAX)
            if not ok.any():
                continue
            for spread in SPREAD:
                r, c = self.to_map(np.full(ok.sum(), x), ang[ok] + spread, pose)
                for dz in (-BAND / 2, BAND / 2):              # 높이 칸 경계에 걸친 판도 같이
                    band = np.clip(((z[ok] + dz - LOW_MAX) / BAND).astype(int), 0, N_BAND - 1)
                    self.hang[band, r, c] = np.maximum(self.hang[band, r, c] - SEEN_GONE, 0.0)

    # ---------------------------------------------------------------- 꺼내기
    def build(self):
        """→ (낮은 것 bool, 뜬 판 bool, 뜬 판 높이 m, 바닥 bool, 왼쪽 아래 칸 (줄, 열)). 쓰인 부분만 잘라서"""
        total = self.hang.sum(axis=0)
        used = np.argwhere((total > 0) | (self.low > 0) | (self.floor > 0))
        if len(used) == 0:
            empty = np.zeros((1, 1), bool)
            return empty, empty, np.full((1, 1), np.nan), empty, (0, 0)
        r0, c0 = np.maximum(used.min(axis=0) - 5, 0)
        r1, c1 = np.minimum(used.max(axis=0) + 6, self.n)
        total, hang = total[r0:r1, c0:c1], self.hang[:, r0:r1, c0:c1]

        low_mask = drop_small(self.low[r0:r1, c0:c1] >= LOW_ON, LOW_MIN_CELLS)
        raw = total >= HANG_ON
        filled = np.zeros_like(raw)
        centers = LOW_MAX + (np.arange(N_BAND) + 0.5) * BAND
        cum = np.cumsum(hang, axis=0)
        with np.errstate(invalid="ignore"):
            bottom = centers[np.argmax(cum >= 0.2 * np.maximum(total, 1e-6), axis=0)]    # 낮은 쪽 20 % = 판 밑면
        height = np.where(raw, bottom, np.nan)
        for k in range(N_BAND - 1):                           # 높이가 비슷한 것끼리만 이음 (침대와 옆 상자가 한 덩어리 안 되게)
            group = raw & (bottom > centers[k] - 1e-6) & (bottom < centers[min(k + 2, N_BAND - 1)] + 1e-6)
            if group.sum() < 2:
                continue
            joined = close_gaps(group)
            new = joined & ~filled & ~raw
            height[new] = np.median(bottom[group]) if group.any() else np.nan
            filled |= joined
        filled = drop_small(filled | raw, HANG_MIN_CELLS)
        return low_mask, filled, height, self.floor[r0:r1, c0:c1] > 3, (int(r0), int(c0))

    @staticmethod
    def cell_xy(rows, cols, corner):
        return ((np.asarray(cols) + corner[1] + 0.5) * RES - HALF_SIZE, (np.asarray(rows) + corner[0] + 0.5) * RES - HALF_SIZE)
