"""icp — 스캔끼리 맞춰서 "방금 몸이 실제로 얼마나 움직였나" 재기 (12-17, Jasper 와). ROS 없음 → 시험대에서 바로 씀.

  왜 (Jasper 12-17): SLAM 은 느리고 가끔만 맞춤. "한 동작이 맞았나" 는 지도 없이, 움직이기 직전 스캔과 직후 스캔을
      서로 대보면 바로 앎 (그 순간 주변의 가장 정확한 정답 = 라이다). 동작마다 이걸로 재서 남은 만큼 마저 움직이면
      한 동작의 오차가 ICP 정밀도 (회전 0.3°, 위치 1 cm 안팎) 까지 내려감.
  방법: 점-선 ICP (PLICP, 2D 라이다 표준) — 지금 점을 전 스캔의 "벽 선" 에 붙임. 점-점보다 빨리·정확히 수렴하고 벽 위에서 안 미끄러짐.
      GICP 는 3D 에서 이득이 크고 집 안 2D 벽에선 차이가 작아 안 씀 (입출력 같게 → 나중에 바꿔 끼울 수 있음).
      출발점 실수에 강하게: odom 이 말한 움직임 근처 몇 각도에서 출발해 보고 (multi-start) 가장 잘 맞은 것.
  정밀하게 하는 장치: 멈춘 상태 여러 장 중앙값 (잡음·지나가는 다리) / 몸 좌표로 바꿔서 맞춤 (라이다는 7.8 cm 앞·뒤집힘) /
      짝 거리 점점 좁히기 + 나쁜 짝 20 % 버리기 / 방향별 불확실성 (통로면 "앞뒤는 모름").
  속도 (12-20 Pi 실측 0.8~1.5 s → 고침): 법선을 반복문 대신 누적합으로 한 번에 / 가까운 점은 KD-tree (scipy 없으면 예전 방식) /
      출발점은 odom 하나부터, 못 믿을 때만 나머지 각도 (odom 은 회전 1~2° 틀림 → 대부분 한 번에 끝).

  좌표: before = 움직이기 전 몸, after = 움직인 뒤 몸. 답 (dx, dy, dth) = before 에서 본 after 몸 자세
        (+x 앞, +y 왼쪽, +th 반시계). = mover 가 명령한 상대 움직임과 같은 꼴.
"""
import math
from dataclasses import dataclass, field

import numpy as np

try:
    from scipy.spatial import cKDTree
except ImportError:                                   # 없으면 예전 덩어리 계산
    cKDTree = None

MAX_RANGE = 8.0          # m, 이보다 먼 점은 안 씀 (멀수록 점 간격이 벌어져 선이 부정확)
MIN_RANGE = 0.15         # m, 몸·케이블
NORMAL_SPAN = 0.05       # m, 선 맞출 때 양쪽으로 이만큼 길이의 이웃
NORMAL_GAP = 0.06        # m, 이웃끼리 이보다 멀면 같은 벽이 아님
KMAX = 60                # 한쪽 이웃 최대 개수 (몸 가까이 점 간격 ~2 mm × 60 = 12 cm > NORMAL_SPAN)
D_SCHEDULE = (0.20, 0.10, 0.05, 0.03, 0.02)   # m, 반복마다 짝으로 받을 최대 거리 (점점 좁힘)
TRIM = 0.2               # 남은 오차가 큰 짝 이만큼 버림 (움직인 물체·새로 보인 곳)
STARTS_DEG = (0.0, -4.0, 4.0, -8.0, 8.0)      # odom 출발점 둘레 회전 출발점들
MIN_INLIER = 0.25        # 짝 지어진 점 비율 (벽 선이 확실한 점만 짝이 되므로 절반 아래가 보통)
MIN_PAIRS = 60           # 짝 개수
MAX_RMS = 0.03           # m, 남은 점-선 거리가 이보다 크면 못 믿음
DEGEN = 0.02             # 방향별 정보량 (작은/큰) 비율이 이보다 작으면 그 방향은 "모름"


@dataclass
class Match:
    dx: float = 0.0
    dy: float = 0.0
    dth: float = 0.0
    std: tuple = (math.inf, math.inf, math.inf)   # m, m, rad (1σ)
    rms: float = math.inf                          # m, 남은 점-선 거리
    inlier: float = 0.0                            # 짝 지어진 점 비율 (모름 방향은 odom 출발점 값 그대로 → 그 축은 믿지 말 것)
    weak: list = field(default_factory=list)       # 모르는 방향 ["앞뒤"/"옆"/...]
    ok: bool = False

    def line(self):
        s = self.std
        w = f" · 모름: {', '.join(self.weak)}" if self.weak else ""
        return (f"앞 {self.dx * 100:+.1f} cm 옆 {self.dy * 100:+.1f} cm 회전 {math.degrees(self.dth):+.2f}° "
                f"(±{s[0] * 100:.1f} cm ±{s[1] * 100:.1f} cm ±{math.degrees(s[2]):.2f}°) · 남은 {self.rms * 100:.1f} cm · 짝 {self.inlier * 100:.0f}%{w}")


# ---------------------------------------------------------------- 스캔 → 몸 좌표 점
def median_ranges(scans):
    """같은 모양 스캔 여러 장 (ranges 배열 목록) → 빔마다 중앙값 (반 넘게 유효할 때만, 아니면 nan)"""
    R = np.array([np.asarray(r, float) for r in scans])
    R[~np.isfinite(R)] = np.nan
    ok = np.sum(np.isfinite(R), axis=0) > len(scans) // 2
    out = np.full(R.shape[1], np.nan)
    if ok.any():
        out[ok] = np.nanmedian(R[:, ok], axis=0)
    return out


def to_body(ranges, angle_min, angle_inc, laser_x, laser_yaw, rmin=MIN_RANGE, rmax=MAX_RANGE):
    """스캔 순서를 지킨 몸 좌표 점 N×2 (nan 줄은 빠짐 — 순서는 유지, 선 맞출 때 간격으로 끊김을 앎)"""
    r = np.asarray(ranges, float)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > rmin) & (r < rmax)
    lx, ly = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
    c, s = math.cos(laser_yaw), math.sin(laser_yaw)
    return np.column_stack([laser_x + c * lx - s * ly, s * lx + c * ly])


def normals(P):
    """점마다 이웃으로 짧은 선을 맞춘 법선 (N×2) 과 쓸 수 있나 (N,).
    이웃은 "번호 몇 개" 가 아니라 "양쪽으로 NORMAL_SPAN 길이" 만큼 (12-17 시험: 몸 가까이선 점 간격 2~3 mm < 잡음 1 cm →
    번호 ±2 로는 벽 방향이 엉망 → 통로에서 앞뒤를 모르는데 "확실" 이라고 틀린 답). 이웃 사이가 NORMAL_GAP 넘게 벌어지면 끊긴 벽.
    12-20: 같은 규칙을 모든 점 한꺼번에 (k 칸씩 넓힘) + 누적합으로 공분산을 한 번에 (예전 점마다 반복문 → Pi 에서 느림)"""
    n = len(P)
    N = np.zeros((n, 2))
    ok = np.zeros(n, bool)
    if n < 4:
        return N, ok
    step = np.r_[np.hypot(*np.diff(P, axis=0).T), np.inf]         # i → i+1 간격
    idx = np.arange(n)
    lo, hi = idx.copy(), idx.copy()
    go_lo, go_hi = np.ones(n, bool), np.ones(n, bool)
    for k in range(1, KMAX + 1):                                   # 예전 while 을 "k 칸 떨어진 점" 으로 모든 점 한꺼번에
        j = idx - k
        can = go_lo & (j >= 0)
        jj = np.maximum(j, 0)
        can &= (step[jj] < NORMAL_GAP) & (np.hypot(*(P[jj] - P).T) < NORMAL_SPAN)
        lo[can], go_lo = j[can], can
        j = idx + k
        can = go_hi & (j < n)
        jj = np.minimum(j, n - 1)
        can &= (step[np.minimum(j - 1, n - 1)] < NORMAL_GAP) & (np.hypot(*(P[jj] - P).T) < NORMAL_SPAN)
        hi[can], go_hi = j[can], can
        if not (go_lo.any() or go_hi.any()):
            break
    cnt = hi - lo + 1
    ext = np.hypot(*(P[hi] - P[lo]).T)
    cs = lambda v: np.r_[0.0, np.cumsum(v)]                        # noqa: E731
    x, y = P[:, 0], P[:, 1]
    Sx, Sy, Sxx, Syy, Sxy = cs(x), cs(y), cs(x * x), cs(y * y), cs(x * y)
    m = np.maximum(cnt, 1)
    sx, sy = Sx[hi + 1] - Sx[lo], Sy[hi + 1] - Sy[lo]
    a = (Sxx[hi + 1] - Sxx[lo]) / m - (sx / m) ** 2
    c = (Syy[hi + 1] - Syy[lo]) / m - (sy / m) ** 2
    b = (Sxy[hi + 1] - Sxy[lo]) / m - (sx / m) * (sy / m)
    tr, dif = (a + c) / 2, np.sqrt(((a - c) / 2) ** 2 + b * b)
    w1, w0 = tr + dif, tr - dif                                    # 큰·작은 고윳값
    th = 0.5 * np.arctan2(2 * b, a - c)                            # 선 방향
    good = (cnt >= 4) & (ext >= NORMAL_SPAN) & (w1 > 1e-8) & (np.maximum(w0, 0) <= 0.05 * w1)
    N[good] = np.column_stack([-np.sin(th[good]), np.cos(th[good])])
    ok[good] = True
    return N, ok


# ---------------------------------------------------------------- 점-선 ICP
def _nearest(A, B):
    """A 의 각 점에 가장 가까운 B 의 번호와 거리 (덩어리로 나눠 메모리 아낌)"""
    idx = np.empty(len(A), int)
    dist = np.empty(len(A))
    for s in range(0, len(A), 256):
        D = ((A[s:s + 256, None, :] - B[None, :, :]) ** 2).sum(-1)
        j = D.argmin(1)
        idx[s:s + 256], dist[s:s + 256] = j, np.sqrt(D[np.arange(len(j)), j])
    return idx, dist


def _plicp(cur, Q, Nr, tree, x0, iters=30):
    """cur (after 몸) → before 의 선 점 Q (법선 Nr) 으로 보내는 자세 x = (tx, ty, th). 반환: x, J, r (마지막 짝들)"""
    x = np.array(x0, float)
    J = r = None
    for k in range(iters):
        c, s = math.cos(x[2]), math.sin(x[2])
        Pw = cur @ np.array([[c, s], [-s, c]]) + x[:2]
        if tree is not None:
            d, j = tree.query(Pw, distance_upper_bound=D_SCHEDULE[0])
            j = np.minimum(j, len(Q) - 1)                          # 못 찾음 = len(Q), 거리 inf → 아래에서 안 씀
        else:
            j, d = _nearest(Pw, Q)
        dmax = D_SCHEDULE[min(k, len(D_SCHEDULE) - 1)]
        use = d < dmax
        if use.sum() < 20:
            return x, None, None
        n = Nr[j[use]]
        e = Pw[use] - Q[j[use]]
        r = (n * e).sum(1)
        keep = np.abs(r) <= np.quantile(np.abs(r), 1 - TRIM)
        n, r, p = n[keep], r[keep], cur[use][keep]
        dRp = np.column_stack([-s * p[:, 0] - c * p[:, 1], c * p[:, 0] - s * p[:, 1]])
        J = np.column_stack([n[:, 0], n[:, 1], (n * dRp).sum(1)])
        H = J.T @ J
        try:
            step = -np.linalg.solve(H + 1e-9 * np.eye(3), J.T @ r)
        except np.linalg.LinAlgError:
            return x, None, None
        x += step
        if k >= len(D_SCHEDULE) and abs(step[2]) < 1e-5 and np.hypot(*step[:2]) < 1e-5:
            break
    return x, J, r


def match(before, after, guess=(0.0, 0.0, 0.0), n_cur=None, min_inlier=MIN_INLIER, starts=STARTS_DEG):
    """before, after: 몸 좌표 점 (스캔 순서). guess: odom 이 말한 움직임 (dx, dy, dth). → Match"""
    if len(before) < 30 or len(after) < 30:
        return Match()
    rn, rok = normals(before)
    if rok.sum() < 30:
        return Match()
    Q, Nr = before[rok], rn[rok]
    tree = cKDTree(Q) if cKDTree is not None else None
    best = None
    for off in starts:                                   # 첫 번째 = odom 그대로. 믿을 만하면 거기서 끝 (12-20 속도)
        x0 = (guess[0], guess[1], guess[2] + math.radians(off))
        x, J, r = _plicp(after, Q, Nr, tree, x0)
        if J is None:
            continue
        rms = float(np.sqrt(np.mean(r ** 2)))
        inl = len(r) / len(after)
        if best is None or (inl > min_inlier and rms < best[1]) or best[2] <= min_inlier < inl:
            best = (x, rms, inl, J, r)
        if off == 0.0 and inl > min_inlier and len(r) >= MIN_PAIRS and rms < MAX_RMS / 2:
            break
    if best is None:
        return Match()
    x, rms, inl, J, r = best
    H = J.T @ J
    sig2 = float((r ** 2).sum() / max(1, len(r) - 3))
    try:
        cov = sig2 * np.linalg.inv(H)
        std = tuple(float(math.sqrt(max(0.0, v))) for v in np.diag(cov))
    except np.linalg.LinAlgError:
        std = (math.inf,) * 3
    weak = []
    w, v = np.linalg.eigh(J[:, :2].T @ J[:, :2])            # 벽 방향들만으로 본 위치 정보 (통로면 한 방향이 0 에 가까움)
    if w[1] > 0 and w[0] / w[1] < DEGEN:                 # 위치 정보가 한 방향으로만 있음 (통로)
        ax = v[:, 0]
        weak.append("앞뒤" if abs(ax[0]) > abs(ax[1]) else "옆")
    if H[2, 2] < 1e-6:
        weak.append("회전")
    th = math.atan2(math.sin(x[2]), math.cos(x[2]))
    return Match(float(x[0]), float(x[1]), th, std, rms, inl, weak, inl > min_inlier and len(r) >= MIN_PAIRS and rms < MAX_RMS)
