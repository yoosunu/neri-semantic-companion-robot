#!/usr/bin/env python3
"""wiggle_lab — 몸 검사(①) 시험대. 저장된 방 지도 위에서 "어디서 몸이 들어가나"를 그림으로. ROS 없음. (12-12)

두 가지 보기:
  전체 (기본)  방 전체를 10 cm 간격으로 찍고, 점마다 색:
                초록  = 돌아도 됨 (모서리 원이 들어감) → 여기서 각도 맞추기 가능
                노랑  = 방향 맞추면 여유 ≥ 3 cm (여기선 못 돎, 정렬해서 지나가야 함)  ← costmap 동그라미가 못 보던 곳
                주황  = 방향 맞춰도 여유 0~3 cm (애매 = 천천히 시도)
                (점 없음) = 어떤 방향도 겹침
  한 자리      --at X Y : 그 자리에서 방향별 여유 표 + 몸 네모 그림 (제일 좋은 방향 / 제일 나쁜 방향)
                + ② 들어가는 법: 각도 맞출 자리(원) → 직선 → 목표, 직선 위 몸 분신 5 cm 마다 (제일 좁은 분신은 진하게)

  [VM/Mac] python3 tools/lab/wiggle_lab.py
  [VM/Mac] python3 tools/lab/wiggle_lab.py --at 1.7 -0.3
  그림: logs/lab/wiggle/  (logs/ 는 커밋 안 됨 — 집 지도)
판단은 nodes/navigation/wiggle.py 에 있음.
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "nodes" / "navigation"))
sys.path.insert(0, str(REPO / "tools" / "lab"))
from nbv_lab import load_map  # noqa: E402
from wiggle import FREE, OCC, UNKNOWN, Body, best_yaw, body_clear, circle_clear, entries  # noqa: E402

OK_MARGIN = 0.03        # 이 이상이면 "들어감", 0~이것은 "애매" (12-12 잠정)


def base_image(grid):
    img = np.full(grid.shape + (3,), 0.75)
    img[grid == FREE] = 1.0
    img[grid == OCC] = 0.1
    return img


def extent(grid, info):
    h, w = grid.shape
    return [info["ox"], info["ox"] + w * info["res"], info["oy"], info["oy"] + h * info["res"]]


def rect_xy(x, y, yaw, b):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(b.front, b.half_w), (b.front, -b.half_w), (-b.back, -b.half_w), (-b.back, b.half_w), (b.front, b.half_w)]
    return [x + c * px - s * py for px, py in pts], [y + s * px + c * py for px, py in pts]


def overview(grid, info, body, step, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    res = info["res"]
    k = max(1, int(round(step / res)))
    groups = {"turn": [], "align": [], "tight": []}
    for r in range(0, grid.shape[0], k):
        for c in range(0, grid.shape[1], k):
            if grid[r, c] != FREE:
                continue
            x = info["ox"] + (c + 0.5) * res
            y = info["oy"] + (r + 0.5) * res
            if circle_clear(grid, info, x, y, body) >= 0:
                groups["turn"].append((x, y, None))
                continue
            a, cl, _ = best_yaw(grid, info, x, y, body)
            if cl >= OK_MARGIN:
                groups["align"].append((x, y, a))
            elif cl >= 0:
                groups["tight"].append((x, y, a))
    fig, ax = plt.subplots(figsize=(7, 7), dpi=110)
    ax.imshow(base_image(grid), origin="lower", extent=extent(grid, info), interpolation="nearest")
    style = {"turn": ("#3B9C4A", "can turn here"), "align": ("#E8B923", f"align to pass (>= {OK_MARGIN * 100:.0f} cm)"),
             "tight": ("#E07020", f"tight (0-{OK_MARGIN * 100:.0f} cm)")}
    for key, pts in groups.items():
        if not pts:
            continue
        col, lab = style[key]
        ax.scatter([p[0] for p in pts], [p[1] for p in pts], s=10, c=col, label=f"{lab}: {len(pts)}")
        if key != "turn":                                     # 방향 맞춰야 하는 곳은 그 방향을 짧은 선으로
            for x, y, a in pts:
                ax.plot([x - 0.04 * math.cos(a), x + 0.04 * math.cos(a)],
                        [y - 0.04 * math.sin(a), y + 0.04 * math.sin(a)], c="k", lw=0.6)
    ax.legend(loc="upper right", fontsize=7)
    ax.set_title(f"body check: {body.front + body.back:.2f} x {2 * body.half_w:.2f} m, unknown = wall", fontsize=10)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)
    n = {k: len(v) for k, v in groups.items()}
    print(f"점 {step * 100:.0f} cm 간격 · 돌기 가능 {n['turn']} · 정렬하면 지나감 {n['align']} · 애매 {n['tight']}")
    return groups


def one_spot(grid, info, body, x, y, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    a, cl, table = best_yaw(grid, info, x, y, body, n=36)
    worst = min(table, key=lambda t: t[1])
    print(f"자리 ({x:+.2f}, {y:+.2f}) · 돌기 여유 {circle_clear(grid, info, x, y, body) * 100:+.1f} cm")
    print("  방향   여유")
    for yaw, c in table[::3]:
        print(f"  {math.degrees(yaw):4.0f}°  {c * 100:+5.1f} cm")
    print(f"  제일 좋음 {math.degrees(a):.0f}° {cl * 100:+.1f} cm · 제일 나쁨 {math.degrees(worst[0]):.0f}° {worst[1] * 100:+.1f} cm")
    fig, ax = plt.subplots(figsize=(6, 6), dpi=110)
    ax.imshow(base_image(grid), origin="lower", extent=extent(grid, info), interpolation="nearest")
    for yaw, col, lab in ((a, "#3B9C4A", f"best {math.degrees(a):.0f} deg {cl * 100:+.1f} cm"),
                          (worst[0], "#E24B4A", f"worst {math.degrees(worst[0]):.0f} deg {worst[1] * 100:+.1f} cm")):
        rx, ry = rect_xy(x, y, yaw, body)
        ax.plot(rx, ry, c=col, lw=1.5, label=lab)
        _, near = body_clear(grid, info, x, y, yaw, body)
        if near:
            ax.plot(*near, "x", c=col, ms=8)
    t = np.linspace(0, 2 * math.pi, 60)
    ax.plot(x + body.radius * np.cos(t), y + body.radius * np.sin(t), ":", c="0.4", lw=0.8, label="turn circle")
    es = entries(grid, info, x, y, body)
    print(f"  ② 들어가는 법 {len(es)}개 (방향 5° 간격, 각도 맞출 자리는 1 m 안)")
    for e in es[:5]:
        print(f"     {math.degrees(e['yaw']):4.0f}°  각도 맞출 자리 ({e['turn_at'][0]:+.2f}, {e['turn_at'][1]:+.2f})  직선 {e['len']:.2f} m  "
              f"제일 좁은 곳 {e['clear'] * 100:+.1f} cm @ ({e['where'][0]:+.2f}, {e['where'][1]:+.2f})")
    lo, hi = [x - 0.6, y - 0.6], [x + 0.6, y + 0.6]
    if es:
        e = es[0]
        tx, ty = e["turn_at"]
        ax.plot(tx + body.radius * np.cos(t), ty + body.radius * np.sin(t), "-", c="#3B7BD8", lw=1.0,
                label=f"align spot ({tx:+.2f}, {ty:+.2f})")
        k = max(1, int(round(e["len"] / 0.05)))
        for i in range(k + 1):
            px, py = tx + (x - tx) * i / k, ty + (y - ty) * i / k
            rx, ry = rect_xy(px, py, e["yaw"], body)
            ax.plot(rx, ry, c="#3B7BD8", lw=0.5, alpha=0.5)
        rx, ry = rect_xy(*e["where"], e["yaw"], body)
        ax.plot(rx, ry, c="#1B3B88", lw=1.4, label=f"entry {math.degrees(e['yaw']):.0f} deg, tightest {e['clear'] * 100:+.1f} cm")
        ax.annotate("", xy=(x, y), xytext=(tx, ty), arrowprops=dict(arrowstyle="->", color="#1B3B88", lw=1.2))
        lo = [min(lo[0], tx - 0.4), min(lo[1], ty - 0.4)]
        hi = [max(hi[0], tx + 0.4), max(hi[1], ty + 0.4)]
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.legend(loc="upper right", fontsize=7)
    ax.set_title(f"spot ({x:+.2f}, {y:+.2f})", fontsize=10)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description="몸 검사 시험대")
    ap.add_argument("--map", default=str(REPO / "logs/run_1127/room_20261127_0247.yaml"))
    ap.add_argument("--at", nargs=2, type=float, metavar=("X", "Y"), help="한 자리만 자세히")
    ap.add_argument("--step", type=float, default=0.10, help="전체 보기 점 간격 m")
    ap.add_argument("--out", default=str(REPO / "logs/lab/wiggle"))
    a = ap.parse_args()
    grid, info = load_map(a.map)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    body = Body()
    stem = Path(a.map).stem
    if a.at:
        one_spot(grid, info, body, a.at[0], a.at[1], out / f"{stem}_at_{a.at[0]:+.2f}_{a.at[1]:+.2f}.png")
    else:
        overview(grid, info, body, a.step, out / f"{stem}_overview.png")
    print(f"그림: {out}/")


if __name__ == "__main__":
    main()
