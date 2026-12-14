#!/usr/bin/env python3
"""nbv_lab — "어디 서면 제일 많이 보이나" 시험대. ROS 없이, 저장된 지도 위에서 가상 탐색을 돌리고 그림으로 본다. (12-10)

생각 (Jasper 12-10): 경계는 "후보 목록" 정도로만 믿고, 진짜 판단은 관찰점 평가로.
  후보 자리마다 가상 라이다를 쏴서 "모르는 칸이 몇 개 보이나"(정보 이득)를 세고, 거리로 깎아서 제일 좋은 자리로 간다.

가상 탐색 (한 발자국 = 한 그림):
  정답 지도(다 그려진 방)를 숨겨두고, 로봇은 처음에 아무것도 모름 → 출발 자리에서 한 번 쏴서 보이는 만큼만 앎
  → 아는 지도로 후보마다 이득 계산 → 제일 좋은 자리로 순간이동 → 정답 지도에 쏴서 새로 알게 됨 → 반복
  가는 길에 보는 것, 미끄러짐, SLAM 오차는 없음 (v0). "판단"만 따로 떼어 보는 것.

  [VM/Mac] python3 tools/lab/nbv_lab.py                       # 기본: room_1127 정답 지도, (0,0) 출발, 8 발자국
  [VM/Mac] python3 tools/lab/nbv_lab.py --discount 0.3 0.45 0.6 --steps 6   # 깎는 비율 세 개 비교
  그림: logs/lab/nbv/<이름>_d45_s01.png …  (logs/ 는 커밋 안 됨 — 집 지도)

판단 (분신 세우기·보고·고르기·배우기) 은 nodes/navigation/nbv.py 에 있음 (12-10 옮김) — 고도화는 거기서.
  같은 파일을 step.py 가 불러 쓰므로, 여기서 숫자·그림으로 확인한 게 그대로 시뮬·실물에 들어감.
이 파일에 남은 것 = 시험대: 정답 지도 읽기 · 정답 지도에 쏴서 알게 하기 · 그림 · 가상 탐색 돌리기
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "nodes" / "navigation"))
from nbv import FREE, OCC, UNKNOWN, Memory, P, candidates, cast_rays, pick  # noqa: E402


def load_map(yaml_path):
    """map_saver 의 yaml + pgm → grid (−1 모름 / 0 빈칸 / 100 벽), info. 행 0 = 지도 아래쪽 (ROS 와 같게)"""
    from PIL import Image
    yaml_path = Path(yaml_path)
    meta = {}
    for line in yaml_path.read_text().splitlines():
        if ":" in line:
            k, v = line.split(":", 1)
            meta[k.strip()] = v.strip()
    origin = [float(t) for t in meta["origin"].strip("[]").split(",")]
    img = np.array(Image.open(yaml_path.parent / meta["image"]).convert("L"), dtype=np.float32)
    occ = (255.0 - img) / 255.0
    if meta.get("negate", "0") == "1":
        occ = 1.0 - occ
    grid = np.full(img.shape, UNKNOWN, dtype=np.int16)
    grid[occ > float(meta["occupied_thresh"])] = OCC
    grid[occ < float(meta["free_thresh"])] = FREE
    grid = grid[::-1].copy()
    return grid, {"res": float(meta["resolution"]), "ox": origin[0], "oy": origin[1]}


def frontier_cells(known):
    """아는 빈칸 중 모르는 칸과 맞닿은 칸 (그림·남은 경계 확인용. 고르는 데는 안 씀)"""
    unk = np.pad(known == UNKNOWN, 1)
    touch = unk[:-2, 1:-1] | unk[2:, 1:-1] | unk[1:-1, :-2] | unk[1:-1, 2:]
    return (known == FREE) & touch


def reveal(known, truth, info, x, y, yaw, p):
    """정답 지도에 진짜 라이다를 쏴서 보이는 칸을 known 에 채움. 반환 = 새로 알게 된 넓이 (m²)"""
    ang, rows, cols, vals, visible = cast_rays(truth, info, x, y, 720, p.sensor_range, stop_at_unknown=True)
    back = yaw + math.pi
    off = np.abs(np.arctan2(np.sin(ang - back), np.cos(ang - back)))
    visible &= (off >= p.blind / 2)[:, None]
    visible &= vals != UNKNOWN
    r, c = rows[visible], cols[visible]
    before = (known != UNKNOWN).sum()
    known[r, c] = truth[r, c]
    return float((known != UNKNOWN).sum() - before) * info["res"] ** 2


def draw(path_png, known, truth, info, cands, chosen, trail, title, p, unseeable=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Wedge
    h, w = known.shape
    ext = [info["ox"], info["ox"] + w * info["res"], info["oy"], info["oy"] + h * info["res"]]
    img = np.full((h, w, 3), 0.75)
    img[known == FREE] = 1.0
    img[known == OCC] = 0.1
    ghost = (known == UNKNOWN) & (truth == OCC)                              # 정답 벽 (로봇은 아직 모름) — 옅게
    img[ghost] = 0.62
    img[frontier_cells(known)] = (0.55, 0.75, 0.95)
    if unseeable is not None:
        img[unseeable & (known == UNKNOWN)] = (0.95, 0.70, 0.70)            # 볼 수 없다고 판정된 칸 — 분홍
    fig, ax = plt.subplots(figsize=(7, 7), dpi=110)
    ax.imshow(img, origin="lower", extent=ext, interpolation="nearest")
    passed = [c for c in cands if c["gain"] >= p.min_gain]
    failed = [c for c in cands if c["gain"] < p.min_gain]
    if failed:
        ax.scatter([c["x"] for c in failed], [c["y"] for c in failed], marker="x", s=12, c="0.55", linewidths=0.7)
    if passed:
        u = np.array([c["util"] for c in passed])
        sc = ax.scatter([c["x"] for c in passed], [c["y"] for c in passed], c=u, cmap="viridis", s=28,
                        edgecolors="k", linewidths=0.3)
        fig.colorbar(sc, ax=ax, fraction=0.035, pad=0.02, label="score = gain x (1 - discount)^dist")
    if len(trail) > 1:
        ax.plot([t[0] for t in trail], [t[1] for t in trail], "-o", c="#D85A30", ms=3, lw=1.2)
    rx, ry = trail[-1][:2]
    ax.plot(rx, ry, "s", c="#D85A30", ms=8)
    if chosen:
        cx, cy, yaw = chosen["x"], chosen["y"], chosen["yaw"]
        ax.plot(cx, cy, "*", c="#E24B4A", ms=18, mec="k", mew=0.6)
        ax.annotate("", xy=(cx + 0.3 * math.cos(yaw), cy + 0.3 * math.sin(yaw)), xytext=(cx, cy),
                    arrowprops=dict(arrowstyle="->", color="#E24B4A", lw=1.8))
        back = math.degrees(yaw + math.pi)
        ax.add_patch(Wedge((cx, cy), 0.35, back - math.degrees(p.blind) / 2, back + math.degrees(p.blind) / 2,
                           color="#E24B4A", alpha=0.18))
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.text(0.01, 0.01, "gray=unknown  pink=unseeable  blue=frontier  x=excluded  star=pick  wedge=blind  dim=true wall",
            transform=ax.transAxes, fontsize=7, color="0.3")
    fig.tight_layout()
    fig.savefig(path_png)
    plt.close(fig)


def run(truth, info, start, p, steps, out_dir, name):
    known = np.full_like(truth, UNKNOWN)
    mem = Memory(p)                                                           # 배우기: 보일 줄 알았는데 안 보인 칸
    truth_known = float((truth != UNKNOWN).sum()) * info["res"] ** 2
    trail = [(start[0], start[1], 0.0)]
    new = reveal(known, truth, info, start[0], start[1], 0.0, p)
    print(f"\n== {name}  (회전 비용 {'켬' if p.turn_cost else '끔'}, 깎기 {p.discount:.0%}, 광선 {p.ray_range} m, 회색 {p.unknown_depth} m 까지, 사각 {math.degrees(p.blind):.0f}°, "
          f"문턱 {p.min_gain} m², 걸음 대비 {p.min_rate} m²/m)")
    print(f"  출발 ({start[0]:+.2f}, {start[1]:+.2f}) 한 번 보고 {new:.2f} m² 앎")
    print(f"  {'#':>2} {'자리':>16} {'방향':>5} {'거리':>5} {'회전':>5} {'예측':>6} {'실제':>6} {'아는넓이':>8} {'못봄+':>6}  후보(통과/전체)")
    total = 0.0
    total_rot = 0.0
    for s in range(1, steps + 1):
        unseeable = mem.unseeable(known, info)
        cands = candidates(known, info, trail[-1][:2], p, unseeable, yaw=trail[-1][2])
        chosen = pick(cands, p, trail)
        for c in cands:                                                       # 그림에서 x 로 보이게 (문턱 미만 + 서 봤던 자리)
            if c is not chosen and any(math.hypot(c["x"] - v[0], c["y"] - v[1]) < p.no_revisit for v in trail):
                c["gain"] = min(c["gain"], 0.0)
        n_pass = sum(c["gain"] >= p.min_gain for c in cands)
        if chosen is None:
            pct = (known != UNKNOWN).sum() * info["res"] ** 2 / truth_known
            draw(out_dir / f"{name}_s{s:02d}_end.png", known, truth, info, cands, None, trail,
                 f"{name} #{s}: END - no spot with gain >= {p.min_gain} m2 - known {pct:.0%}", p, unseeable)
            print(f"  {s:>2} 끝: 문턱 넘는 후보 없음 (후보 {len(cands)}개). 총 이동 {total:.2f} m · 총 회전 {math.degrees(total_rot):.0f}° "
                  f"· 걸린 시간(어림) {total / p.v + total_rot / p.w:.0f} s")
            return
        draw(out_dir / f"{name}_s{s:02d}.png", known, truth, info, cands, chosen, trail,
             f"{name} #{s}: pick ({chosen['x']:+.2f}, {chosen['y']:+.2f}) {math.degrees(chosen['yaw']):.0f} deg - "
             f"pred gain {chosen['gain']:.2f} m2 - dist {chosen['dist']:.2f} m", p, unseeable)
        actual = reveal(known, truth, info, chosen["x"], chosen["y"], chosen["yaw"], p)
        new_unseen = mem.learn(chosen["ids"], info, known.shape[1], known, info)
        total += chosen["dist"]
        total_rot += chosen["turn"]
        trail.append((chosen["x"], chosen["y"], chosen["yaw"]))
        pct = (known != UNKNOWN).sum() * info["res"] ** 2 / truth_known
        print(f"  {s:>2} ({chosen['x']:+.2f}, {chosen['y']:+.2f}) {math.degrees(chosen['yaw']):5.0f}° "
              f"{chosen['dist']:5.2f} {math.degrees(chosen['turn']):4.0f}° {chosen['gain']:6.2f} {actual:6.2f} {pct:8.0%} {new_unseen * info['res'] ** 2:6.2f}  {n_pass}/{len(cands)}")
    print(f"  ({steps} 발자국에서 멈춤. 총 이동 {total:.2f} m · 총 회전 {math.degrees(total_rot):.0f}°)")


def main():
    ap = argparse.ArgumentParser(description="NBV 시험대: 정답 지도 위 가상 탐색 → 발자국마다 그림")
    ap.add_argument("--map", default=str(REPO / "logs/run_1127/room_20261127_0247.yaml"), help="정답 지도 yaml (다 그려진 방)")
    ap.add_argument("--start", nargs=2, type=float, default=[0.0, 0.0], metavar=("X", "Y"))
    ap.add_argument("--steps", type=int, default=8)
    ap.add_argument("--discount", nargs="+", type=float, default=[0.45], help="여러 개 주면 각각 돌림 (예: 0.3 0.45 0.6)")
    ap.add_argument("--range", type=float, default=5.0, help="이득 셀 때 광선 길이 m")
    ap.add_argument("--blind", type=float, default=50.0, help="뒤 사각지대 °")
    ap.add_argument("--min-gain", type=float, default=0.10)
    ap.add_argument("--depth", type=float, default=0.5, help="회색 안으로 몇 m 까지 셀지. 0 = 끝까지 (예전 방식)")
    ap.add_argument("--min-rate", type=float, default=0.1, help="걸음 대비 수확 m²/m 하한. 0 = 안 봄")
    ap.add_argument("--turn", nargs="+", type=int, default=[1], help="회전 비용 1 켬 / 0 끔. 0 1 주면 둘 다 돌림")
    ap.add_argument("--out", default=str(REPO / "logs/lab/nbv"))
    a = ap.parse_args()
    truth, info = load_map(a.map)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    stem = Path(a.map).stem
    for d in a.discount:
        for t in a.turn:
            p = P(discount=d, ray_range=a.range, blind=math.radians(a.blind), min_gain=a.min_gain,
                  unknown_depth=a.depth or None, min_rate=a.min_rate, turn_cost=bool(t))
            run(truth, info, tuple(a.start), p, a.steps, out, f"{stem}_d{round(d * 100)}_t{t}")
    print(f"\n그림: {out}/")


if __name__ == "__main__":
    main()
