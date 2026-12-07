#!/usr/bin/env python3
"""room_from_logs.py — 주행 로그에서 '그때 방' (지도 + 가구 + 이름표) 을 다시 만든다 (12-07).

왜: 11-25~27 RViz 화면 (가구 사각형·의자·이름표) 은 실시간 토픽이라 저장된 적이 없음.
    남은 건 SLAM 지도 (pgm/yaml) + floor_hazard / world_model / glance 로그 글자뿐 → 그걸 다시 읽어서 한 장의 json 으로.
이 json 하나를 RViz 다시 띄우기 · Gazebo 월드 만들기 · 포트폴리오 그림에 같이 씀 (형식: schema neri.room/1, 아래 to_json).

ROS 없이 돎 (numpy, matplotlib 만). 로그 파일은 읽기만 함.

쓰는 법 (레포 루트에서):
  python3 tools/sim/room_from_logs.py logs/run_1127 --map logs/run_1127/room_20261127_0247.yaml -o logs/run_1127/room.json --png logs/run_1127/room.png
  python3 tools/sim/room_from_logs.py logs/run_1127 --timeline            # 가구 사건만 시간순으로
  python3 tools/sim/room_from_logs.py logs/run_1127 --at 1795715100 ...   # 그 시각까지의 상태

주의:
  - 좌표는 **그 주행의 map** (slam_toolbox 는 켤 때마다 원점이 그 자리) → 같은 주행의 지도랑만 겹쳐야 맞음.
    폴더에 hazard 로그가 여러 개면 (켰다 껐다) --hazard 로 하나 고르기. 기본 = 가장 늦게 시작한 것 + 같은 시각대 world 로그.
  - 다리형 (침대) = 로그의 '꼭짓점' 4 개 그대로. 의자 = '1차/2차 중심 + 크기' 원 + 로그의 x/y 범위 상자.
  - 의자 이동·삭제는 로그 사건으로 다시 재생 (world_model 맡음 → 번호 묶기, 옮김 반영 → 밀기, 지움 → 빼기).
    '옛 자리 지움' 은 어느 의자인지 로그에 없어서 다음 관측과 가장 가까운 의자를 뺌 (추정, notes 에 남김).
  - 이름표 (glance) 는 odom 좌표 후보점 → map 과 몇 cm~수십 cm 어긋날 수 있음 (frame "odom~map").
  - 높이는 로그에 없음 → HEIGHT_GUESS (Gazebo 용 가정값, json 에 guess 로 표시).
"""
import argparse, glob, json, math, os, re, sys

TS = re.compile(r"\[(\d{9,}\.\d+)\]")
NUM = r"[-+]?\d+(?:\.\d+)?"
PAIR = rf"\(\s*({NUM}),\s*({NUM})\)"

# Gazebo 용 높이 가정 (m). 실측 생기면 고치기. frame_low = 프레임 아래 (LiDAR 17.5 cm 위로 뜬 부분)
HEIGHT_GUESS = {
    "bed":   {"top": 0.45, "frame_low": 0.20, "leg_d": 0.06},
    "couch": {"top": 0.80, "frame_low": 0.10, "leg_d": 0.05},
    "chair": {"top": 0.85, "seat": 0.45, "col_d": 0.06},
}
MATCH_CHAIR = 0.6      # 같은 의자로 볼 거리 (m)
MATCH_LEGGED = 1.0     # 같은 다리형 가구로 볼 중심 거리 (m)


def ts(line):
    m = TS.search(line)
    return float(m.group(1)) if m else None


def first_ts(path):
    with open(path, errors="replace") as f:
        for line in f:
            t = ts(line)
            if t:
                return t
    return None


def last_ts(path):
    t0 = None
    with open(path, errors="replace") as f:
        for line in f:
            t = ts(line)
            if t:
                t0 = t
    return t0


def pick_logs(folder, hazard=None, world=None, inspect=None):
    """폴더에서 hazard / world / glance 로그 고르기. 기본 = 가장 늦게 시작한 hazard + 그 시간대와 겹치는 것."""
    def cands(pats):
        """앞 패턴 (*.log, 전체 기록) 이 있으면 그것만, 없으면 pane_*.txt (tmux 화면 복사, 잘렸을 수 있음)."""
        for p in pats:
            out = sorted(glob.glob(os.path.join(folder, p)))
            if out:
                return out
        return []
    hz = [hazard] if hazard else [p for p in cands(["hazard_*.log", "pane_hazard.txt"]) if first_ts(p)]
    if not hz:
        sys.exit(f"hazard 로그 없음: {folder}")
    hz.sort(key=first_ts)
    h = hz[-1]
    t0, t1 = first_ts(h), last_ts(h)

    def overlap(p):
        a, b = first_ts(p), last_ts(p)
        return a is not None and b is not None and a <= t1 and b >= t0
    w = world or next((p for p in sorted(cands(["world_*.log", "pane_world.txt"]), key=lambda p: first_ts(p) or 0, reverse=True)
                       if overlap(p)), None)
    g = inspect or next((p for p in cands(["inspect_*.log", "glance_*.log", "pane_inspect.txt"]) if overlap(p)), None)
    return h, w, g, (t0, t1)


def read_events(paths, t_from=None, t_to=None):
    """여러 로그 줄을 시각순으로 합침 (같은 줄 두 번 = pane 과 log 겹침 → 하나만)."""
    seen, ev = set(), []
    for src, p in paths:
        if not p:
            continue
        with open(p, errors="replace") as f:
            for line in f:
                t = ts(line)
                if t is None:
                    continue
                if (t_from and t < t_from - 1) or (t_to and t > t_to):
                    continue
                key = (t, line.strip()[-80:])
                if key in seen:
                    continue
                seen.add(key)
                ev.append((t, src, line.rstrip("\n")))
    ev.sort(key=lambda e: e[0])
    return ev


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class Room:
    def __init__(self):
        self.items = []        # 지금 있는 가구 dict
        self.removed = []      # 뺀 가구 (언제, 왜)
        self.labels = {}       # 이름 → [점들]
        self.floor = []        # 바닥형 표시 (발닦개 등)
        self.notes = []
        self.timeline = []
        self.n = {}
        self.pending_old = {}  # glance 번호 → '옛 자리 지움' 대기
        self.glance_pt = {}    # glance 번호 → 후보점 (odom)

    def new_id(self, kind):
        self.n[kind] = self.n.get(kind, 0) + 1
        return f"{kind}-{self.n[kind]}"

    def log(self, t, msg):
        self.timeline.append((t, msg))

    def chairs(self):
        return [it for it in self.items if it["shape"] == "round"]

    def remove(self, it, t, why):
        if it in self.items:
            self.items.remove(it)
            self.removed.append({"id": it["id"], "kind": it["kind"], "t": t, "why": why,
                                 "center": it.get("center")})
            self.log(t, f"- {it['id']} 뺌 ({why})")

    # ---- floor_hazard ----
    def on_floor(self, t, line):
        """12-07 바닥형 (발닦개·러그·슬리퍼…) 표시: 모양 꼭짓점은 로그에 없음 → 중심 + 넓이만. 0.5 m 안이면 같은 물건 (이름이 doormat/rug 로 바뀌어도)."""
        m = re.search(rf"HAZARD #(\d+) ([a-z][a-z ]*?) ([0-9.]+) (통째|잘림) → 표시 \(([^)]*)\) 중심 {PAIR} 넓이 ({NUM}) m²", line)
        if not m:
            return False
        name, conf, full = m.group(2).strip(), float(m.group(3)), m.group(4) == "통째"
        c, area = (float(m.group(6)), float(m.group(7))), float(m.group(8))
        it = next((x for x in self.floor if dist(x["center"], c) < 0.5), None)
        if it is None:
            it = {"names": {}, "pts": [], "area_full": 0.0, "area_cut": 0.0, "first_seen": t}
            self.floor.append(it)
            self.log(t, f"+ 바닥 {name} 중심 ({c[0]:+.2f}, {c[1]:+.2f}) 넓이 {area:.2f} m²")
        it["names"][name] = it["names"].get(name, 0) + 1
        it["pts"].append(c)
        it["center"] = [round(sorted(p[0] for p in it["pts"])[len(it["pts"]) // 2], 3),
                        round(sorted(p[1] for p in it["pts"])[len(it["pts"]) // 2], 3)]     # 중간값 (잘린 장면에 덜 흔들림)
        key = "area_full" if full else "area_cut"
        it[key] = max(it[key], area)
        it["last_seen"], it["conf"] = t, max(it.get("conf", 0), conf)
        return True

    def on_hazard(self, t, line):
        if self.on_floor(t, line):
            return
        m = re.search(r"FURN #(\d+) ([a-z][a-z ]*?) ([0-9.]+) (새 가구|같은 가구)", line)
        if m:
            jid, kind = int(m.group(1)), m.group(2).strip()
            if "꼭짓점" in line:
                self.legged(t, jid, kind, line)
            else:
                c = re.search(rf"(\d)차 중심 {PAIR} 크기 ({NUM}) \| x ({NUM})~({NUM}) y ({NUM})~({NUM})", line)
                if c:
                    self.chair(t, jid, kind, line, c)
            return
        m = re.search(r"FURN #(\d+) 옛 자리 지움: (.*?) →", line)
        if m:
            names = [s.split()[0] for s in m.group(2).split(",")]
            self.pending_old[int(m.group(1))] = (t, names)
            return
        m = re.search(rf"FURN #(\d+) ([a-z ]+?) [0-9.]+ 새 의자 안 남김 \| 1차 실패: .*?{PAIR}", line)
        if m:
            self.resolve_old(int(m.group(1)), t, (float(m.group(3)), float(m.group(4))), keep=None)
            return
        m = re.search(r"FURN #(\d+) ", line)
        if m and int(m.group(1)) in self.pending_old and "skip" in line:
            self.resolve_old(int(m.group(1)), t, None, keep=None)
            return
        m = re.search(rf"FURN ([a-z ]+?) 옮김 반영: world_model #(\d+) ({NUM}) m {PAIR}", line)
        if m:
            it = self.by_wm(int(m.group(2)))
            dx, dy = float(m.group(4)), float(m.group(5))
            if it:
                self.shift(it, dx, dy)
                self.log(t, f"~ {it['id']} 밀림 ({dx:+.2f}, {dy:+.2f}) [world_model #{m.group(2)}]")
            else:
                self.notes.append(f"{t:.1f}: 옮김 반영 world_model #{m.group(2)} — 묶인 가구 없음")
            return
        m = re.search(r"FURN ([a-z ]+?) 지움: world_model #(\d+)", line)
        if m:
            it = self.by_wm(int(m.group(2)))
            if it:
                self.remove(it, t, f"LiDAR 빈자리 (world_model #{m.group(2)} missing)")
            return
        m = re.search(r"FURN ([a-z ]+?) 옮겨짐 \(world_model #(\d+) ({NUM}) m, 회전 ({NUM})°\)", line)
        if m:
            it = self.by_wm(int(m.group(2)))
            if it:
                it.setdefault("moved_logged", []).append({"t": t, "dist": float(m.group(3)), "turn": float(m.group(4))})

    def legged(self, t, jid, kind, line):
        k = re.search(r"꼭짓점 (\[\[.*?\]\])", line)
        corners = json.loads(k.group(1))
        cen = [sum(p[0] for p in corners) / 4, sum(p[1] for p in corners) / 4]
        legs = [[float(a), float(b), int(n)] for a, b, n in re.findall(rf"{PAIR}x(\d+)", line.split("| 길이")[0])]
        dims = re.search(rf"길이 ({NUM}) 깊이 ({NUM})", line)
        it = next((x for x in self.items if x["kind"] == kind and x["shape"] == "legged" and dist(x["center"], cen) < MATCH_LEGGED), None)
        if it is None:
            it = {"id": self.new_id(kind), "kind": kind, "shape": "legged", "first_seen": t, "seen": 0}
            self.items.append(it)
            self.log(t, f"+ {it['id']} 처음 (꼭짓점 {corners})")
        it.update(corners=corners, center=[round(cen[0], 3), round(cen[1], 3)], legs=legs, last_seen=t,
                  conf=float(re.search(rf"{kind} ({NUM})", line).group(1)))
        if dims:
            it["length"], it["depth"] = float(dims.group(1)), float(dims.group(2))
        it["seen"] += 1
        it["depth_assumed"] = "깊이: 가정" in line
        self.resolve_old(jid, t, cen, keep=it)

    def chair(self, t, jid, kind, line, c):
        cen = (float(c.group(2)), float(c.group(3)))
        r = float(c.group(4))
        x0, x1, y0, y1 = (float(c.group(i)) for i in range(5, 9))
        it = next((x for x in self.chairs() if x["kind"] == kind and dist(x["center"], cen) < MATCH_CHAIR), None)
        self.resolve_old(jid, t, cen, keep=it)
        if it is None:
            it = {"id": self.new_id(kind), "kind": kind, "shape": "round", "first_seen": t, "seen": 0}
            self.items.append(it)
            self.log(t, f"+ {it['id']} 처음 중심 ({cen[0]:+.2f}, {cen[1]:+.2f}) 크기 {r:.2f}")
        it.update(center=[cen[0], cen[1]], radius=r, method=int(c.group(1)), last_seen=t,
                  corners=[[x0, y0], [x1, y0], [x1, y1], [x0, y1]],
                  conf=float(re.search(rf"{kind} ({NUM})", line).group(1)))
        it["seen"] += 1

    def resolve_old(self, jid, t, near, keep):
        """'옛 자리 지움' 은 어느 가구인지 안 적혀 있음 → 다음 관측 자리에서 가장 가까운 (다른) 같은 종류를 뺌."""
        if jid not in self.pending_old:
            return
        t0, names = self.pending_old.pop(jid)
        for nm in names:
            pool = [x for x in self.items if x["kind"] == nm and x is not keep]
            if not pool:
                continue
            it = min(pool, key=lambda x: dist(x["center"], near)) if near else min(pool, key=lambda x: x["last_seen"])
            self.remove(it, t0, "floor_hazard 옛 자리 지움 (어느 것인지 추정)")
            self.notes.append(f"{t0:.1f}: '옛 자리 지움 {nm}' → {it['id']} 로 추정")

    def by_wm(self, k):
        return next((x for x in self.items if x.get("wm") == k), None)

    def shift(self, it, dx, dy):
        it["center"] = [round(it["center"][0] + dx, 3), round(it["center"][1] + dy, 3)]
        it["corners"] = [[round(p[0] + dx, 3), round(p[1] + dy, 3)] for p in it["corners"]]

    # ---- world_model ----
    def on_world(self, t, line):
        m = re.search(r"OBJ #(\d+) ([a-z ]+?) 맡음: 닻 \d+ 개 (\[\[.*?\]\])", line)
        if m:
            k, kind, anchors = int(m.group(1)), m.group(2), json.loads(m.group(3))
            pool = [x for x in self.items if x["kind"] == kind]
            if pool:
                d = lambda x: min(dist(x["center"], a) for a in anchors)
                it = min(pool, key=d)
                if "wm" in it and d(it) > MATCH_CHAIR:  # 이미 다른 번호에 묶였고 멀면 안 묶음
                    return
                it["wm"] = k                            # world_model 이 같은 가구를 새 번호로 다시 맡으면 새 번호로
                it["anchors"] = anchors
                self.log(t, f"= {it['id']} ↔ world_model #{k}")
            return
        m = re.search(r"OBJ #(\d+) ([a-z ]+?) 옮겨짐 ({NUM}) m, 회전 ({NUM})° \((\[.*?\]) → (\[.*?\]), map\)", line)
        if m:
            it = self.by_wm(int(m.group(1)))
            if it and it["shape"] == "legged":     # 다리형: floor_hazard 는 기록만 → 꼭짓점은 다음 관측에서 갱신
                it.setdefault("moved_logged", []).append({"t": t, "dist": float(m.group(3)), "turn": float(m.group(4))})
            return
        m = re.search(r"OBJ 요약: \d+ 개 \[(.*?)\]", line)
        if m:
            self.wm_summary = (t, m.group(1))

    # ---- glance (이름표) ----
    def on_glance(self, t, line):
        m = re.search(rf"GLANCE #(\d+) 요청: 후보 \d+ cm {PAIR}", line)
        if m:
            self.glance_pt[int(m.group(1))] = (float(m.group(2)), float(m.group(3)))
            return
        m = re.search(r"GLANCE #(\d+) → ([a-z][a-z ]*?) ([0-9.]+) \(", line)
        if m and int(m.group(1)) in self.glance_pt and float(m.group(3)) >= 0.4:
            self.labels.setdefault(m.group(2).strip(), []).append(self.glance_pt[int(m.group(1))])


def map_info(yaml_path):
    if not yaml_path:
        return None
    d = {}
    for line in open(yaml_path):
        if ":" in line:
            k, v = line.split(":", 1)
            d[k.strip()] = v.strip()
    origin = json.loads(d["origin"])
    return {"yaml": yaml_path, "image": os.path.join(os.path.dirname(yaml_path), d["image"]),
            "resolution": float(d["resolution"]), "origin": origin}


def to_json(room, logs, span, at, mp):
    labels = []
    for nm, pts in sorted(room.labels.items()):
        groups = []                                   # 1 m 안이면 같은 물건
        for p in pts:
            g = next((g for g in groups if dist(g[0], p) < 1.0), None)
            (g.append(p) if g else groups.append([p]))
        for g in groups:
            labels.append({"name": nm, "xy": [round(sum(p[0] for p in g) / len(g), 2), round(sum(p[1] for p in g) / len(g), 2)],
                           "n": len(g), "frame": "odom~map"})
    furn = []
    for it in room.items:
        o = {k: v for k, v in it.items() if k not in ("moved_logged",)}
        o["moved_logged"] = len(it.get("moved_logged", []))
        o["height_guess"] = HEIGHT_GUESS.get(it["kind"])
        furn.append(o)
    floor, nk = [], {}
    for it in room.floor:
        name = max(it["names"], key=it["names"].get)
        nk[name] = nk.get(name, 0) + 1
        area = it["area_full"] or it["area_cut"]          # 통째로 본 넓이 우선 (잘린 장면은 작게 나옴)
        side = round(math.sqrt(area), 2)
        cx, cy = it["center"]
        floor.append({"id": f"{name}-{nk[name]}", "kind": name, "names": it["names"], "center": it["center"],
                      "area": area, "area_from": "full" if it["area_full"] else "cut",
                      "corners_guess": [[round(cx - side / 2, 3), round(cy - side / 2, 3)], [round(cx + side / 2, 3), round(cy - side / 2, 3)],
                                        [round(cx + side / 2, 3), round(cy + side / 2, 3)], [round(cx - side / 2, 3), round(cy + side / 2, 3)]],
                      "conf": it["conf"], "seen": len(it["pts"]), "first_seen": it["first_seen"], "last_seen": it["last_seen"],
                      "height_guess": 0.01})
    return {
        "schema": "neri.room/1",
        "frame": "map",
        "source": {"hazard": logs[0], "world": logs[1], "glance": logs[2], "log_span": span, "at": at},
        "map": mp,
        "furniture": furn,
        "removed": room.removed,
        "floor_hazards": floor,     # 12-07: 모양은 넓이로 만든 정사각형 추정 (방향 모름)
        "labels": labels,
        "world_model_last": getattr(room, "wm_summary", None),
        "notes": room.notes,
    }


def draw(js, out):
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Circle
    fig, ax = plt.subplots(figsize=(7, 7), dpi=130)
    mp = js["map"]
    if mp and os.path.exists(mp["image"]):
        from PIL import Image
        img = np.array(Image.open(mp["image"]))
        res, (ox, oy, _) = mp["resolution"], mp["origin"]
        h, w = img.shape[:2]
        ax.imshow(img, cmap="gray", vmin=0, vmax=255, origin="upper",
                  extent=[ox, ox + w * res, oy, oy + h * res], interpolation="nearest")
    col = {"bed": "#d9534f", "chair": "#f0ad4e", "couch": "#9b59b6"}
    for it in js["furniture"]:
        c = col.get(it["kind"], "#5bc0de")
        ax.add_patch(Polygon(it["corners"], closed=True, fc=c, ec=c, alpha=0.35, lw=1.5))
        if it["shape"] == "round":
            ax.add_patch(Circle(it["center"], it["radius"], fill=False, ec=c, lw=1.5, ls="--"))
        for lg in it.get("legs", []):
            ax.plot(lg[0], lg[1], "o", color="k", ms=4)
        ax.text(it["center"][0], it["center"][1], f"{it['id']}\n{it['conf']:.2f}", ha="center", va="center", fontsize=8)
    for fl in js["floor_hazards"]:
        ax.add_patch(Polygon(fl["corners_guess"], closed=True, fc="#2a9d8f", ec="#2a9d8f", alpha=0.35, lw=1.2, ls=":"))
        ax.plot(*fl["center"], "s", color="#2a9d8f", ms=4)
        ax.text(fl["center"][0], fl["center"][1] - 0.12, f"{fl['id']} {fl['area']:.2f}m2", fontsize=7, ha="center", color="#1d6f65")
    for r in js["removed"]:
        if r.get("center"):
            ax.plot(*r["center"], "x", color="gray", ms=7)
    for lb in js["labels"]:
        ax.plot(*lb["xy"], "^", color="#2a9d8f", ms=6)
        ax.text(lb["xy"][0], lb["xy"][1] + 0.06, lb["name"], fontsize=7, color="#2a9d8f", ha="center")
    ax.plot(0, 0, "+", color="b", ms=10)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x (m, map)")
    ax.set_ylabel("y (m, map)")
    # 글꼴에 한글이 없을 수 있어서 그림 글자는 영어로
    ax.set_title(f"{os.path.basename(js['source']['hazard'])} @ {js['source']['at']:.0f}  (x = removed, ^ = label, odom~map)", fontsize=8)
    fig.tight_layout()
    fig.savefig(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", help="주행 로그 폴더 (예: logs/run_1127)")
    ap.add_argument("--hazard"), ap.add_argument("--world"), ap.add_argument("--inspect")
    ap.add_argument("--map", help="같은 주행의 지도 yaml")
    ap.add_argument("--at", type=float, help="이 시각 (epoch) 까지의 상태. 기본 = 로그 끝")
    ap.add_argument("-o", "--out", help="json 저장 경로")
    ap.add_argument("--png", help="지도 + 가구 그림")
    ap.add_argument("--timeline", action="store_true", help="가구 사건 시간순 출력")
    a = ap.parse_args()

    import warnings
    warnings.filterwarnings("ignore", message="Glyph")
    h, w, g, span = pick_logs(a.folder, a.hazard, a.world, a.inspect)
    at = a.at or span[1]
    room = Room()
    for t, src, line in read_events([("h", h), ("w", w), ("g", g)], span[0], at):
        {"h": room.on_hazard, "w": room.on_world, "g": room.on_glance}[src](t, line)
    js = to_json(room, (h, w, g), span, at, map_info(a.map))

    print(f"로그: hazard={h}\n      world={w}\n      glance={g}\n시간: {span[0]:.0f} ~ {span[1]:.0f} (상태 시각 {at:.0f})")
    for it in js["furniture"]:
        where = (f"꼭짓점 {it['corners']}" if it["shape"] == "legged" else f"중심 ({it['center'][0]:+.2f}, {it['center'][1]:+.2f}) 크기 {it['radius']:.2f}")
        print(f"  {it['id']:8s} {it['kind']:6s} {it['conf']:.2f} 본 횟수 {it['seen']:3d} | {where}" + (f" | world_model #{it['wm']}" if "wm" in it else ""))
    for fl in js["floor_hazards"]:
        print(f"  {fl['id']:10s} 바닥 {fl['names']} | 중심 ({fl['center'][0]:+.2f}, {fl['center'][1]:+.2f}) 넓이 {fl['area']:.2f} m² ({fl['area_from']}) 본 횟수 {fl['seen']}")
    print(f"  뺀 것 {len(js['removed'])} 개, 이름표 {len(js['labels'])} 개, 추정 메모 {len(js['notes'])} 개")
    if js["world_model_last"]:
        print(f"  world_model 마지막 요약 ({js['world_model_last'][0]:.0f}): {js['world_model_last'][1]}")
    if a.timeline:
        for t, msg in room.timeline:
            print(f"    {t:.1f} {msg}")
    if a.out:
        with open(a.out, "w") as f:
            json.dump(js, f, ensure_ascii=False, indent=1)
        print(f"json → {a.out}")
    if a.png:
        draw(js, a.png)
        print(f"png  → {a.png}")


if __name__ == "__main__":
    main()
