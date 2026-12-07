#!/usr/bin/env python3
"""탐색 한 판 요약 (12-07) — scr_explore 로그 → 시간표·사다리·포기·시간 배분 + (선택) 지도 겹친 그림

    python3 tools/sim/explore_report.py                         # logs/ros 에서 가장 최근 탐색기 로그
    python3 tools/sim/explore_report.py <로그> --map logs/sim/sim_room_….yaml --truth logs/maps/room_….yaml \\
            --room "Claude outputs/room_1127/room_at_1150.json" --png out.png
    python3 tools/sim/explore_report.py --list                  # logs/ros 의 탐색기 로그 목록

ROS 없이 돎 (numpy, PIL). 로그 줄의 시각 = 벽시계, 탐색기 '끝 — m분 s초' = 탐색기 시계 (시뮬이면 시뮬 시간).
지도 그림: 흑백 = 그 판에서 그린 지도, 주황 테두리 = 정답(실물) 벽, 번호 = 목표 순서 (원 = 1단계 관찰점, 네모 = 2단계, 삼각 = 더듬기),
           빨간 X = 포기 + 이유, 초록 = 시작.
"""
import argparse
import glob
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
SETTLE_S = 7.0                      # scr_explore SETTLE_S (도착 후 지도 기다림)

LINE = re.compile(r"\[(INFO|WARN|ERROR)\] \[(\d+\.\d+)\] \[scr_explore\]: EXPLORE (.*)")
NUM = r"(-?\d+\.\d+)"


def find_logs():
    out = []
    for p in glob.glob(os.path.join(REPO, "logs", "ros", "*.log")) + glob.glob(os.path.join(REPO, "logs", "sim", "*.log")):
        try:
            if "[scr_explore]: EXPLORE" in open(p, encoding="utf-8", errors="replace").read(4000):
                out.append(p)
        except OSError:
            pass
    return sorted(out, key=os.path.getmtime)


def parse(path):
    ev = []
    for raw in open(path, encoding="utf-8", errors="replace"):
        m = LINE.search(raw)
        if m:
            ev.append((float(m.group(2)), m.group(1), m.group(3).strip()))
    return ev


NEAR = 0.3      # m: 이 안이면 같은 경계 (탐색기 near(…, 0.3) 과 같음 — 지도가 갱신되면 경계 중심이 조금씩 옮겨감)


def ladder_of(r, fx, fy, t):
    """같은 경계(NEAR 안, 아직 결과 없는 것 우선)를 찾거나 새로 만듦"""
    best = None
    for L in r["ladder"]:
        d = ((L["f"][0] - fx) ** 2 + (L["f"][1] - fy) ** 2) ** 0.5
        if d < NEAR and (best is None or (L["result"] is None, -d) > (best[0]["result"] is None, -best[1])):
            best = (L, d)
    if best:
        best[0]["f"] = (fx, fy)            # 최신 위치로
        return best[0]
    L = {"f": (fx, fy), "f0": (fx, fy), "stages": [], "t_first": t, "result": None}
    r["ladder"].append(L)
    return L


def analyze(ev):
    r = {"goals": [], "giveups": [], "owner": [], "waits": 0, "stalls": [], "end": None, "map_name": None,
         "ladder": [], "warn": 0, "errors": 0, "crawls": []}
    t0 = ev[0][0] if ev else 0
    for t, lvl, s in ev:
        if lvl == "WARN":
            r["warn"] += 1
        if lvl == "ERROR" or s.startswith("오류"):
            r["errors"] += 1
        m = re.match(rf"목표 경계 \({NUM}, {NUM}\) ← (관찰점|직접) \({NUM}, {NUM}\) — 거리 {NUM} m", s)
        if m:
            fx, fy, kind, vx, vy, d = float(m[1]), float(m[2]), m[3], float(m[4]), float(m[5]), float(m[6])
            stage = 1 if kind == "관찰점" else 2
            r["goals"].append({"t": t - t0, "stage": stage, "f": (fx, fy), "v": (vx, vy), "d": d})
            ladder_of(r, fx, fy, t - t0)["stages"].append(stage)
            continue
        m = re.match(rf"더듬기 시작: 경계 \({NUM}, {NUM}\)", s)
        if m:
            fx, fy = float(m[1]), float(m[2])
            r["crawls"].append({"t": t - t0, "f": (fx, fy)})
            ladder_of(r, fx, fy, t - t0)["stages"].append(3)
            continue
        m = re.match(rf"포기 \(([^,)]+)(?:, [^)]*)?\) @\({NUM}, {NUM}\)", s)
        if m:
            reason, fx, fy = m[1], float(m[2]), float(m[3])
            r["giveups"].append({"t": t - t0, "reason": reason, "f": (fx, fy)})
            L = ladder_of(r, fx, fy, t - t0)
            L["result"], L["t_end"] = reason, t - t0
            continue
        m = re.match(r"바퀴 주인: (\S+) → (\S+)", s)
        if m:
            r["owner"].append((t - t0, m[1], m[2]))
            continue
        if "지도 갱신" in s and "기다림" in s:
            r["waits"] += 1
        if "멈칫" in s:
            r["stalls"].append((t - t0, s))
        m = re.match(r"끝 — (?:(\d+)분 )?(\d+)초.*?지도: (\S+)", s)
        if m:
            r["end"] = (t - t0, int(m[1] or 0) * 60 + int(m[2]))
            r["map_name"] = m[3]
    r["span"] = (ev[-1][0] - t0) if ev else 0
    # 바퀴 주인별 벽시계 시간
    dur, cur, tc = {}, "none", 0.0
    for t, a, b in r["owner"]:
        dur[cur] = dur.get(cur, 0) + (t - tc)
        cur, tc = b, t
    dur[cur] = dur.get(cur, 0) + (r["span"] - tc)
    r["owner_dur"] = dur
    return r


def report(path, r):
    P = print
    P(f"# 탐색 요약 — {os.path.relpath(path, REPO)}")
    if r["end"]:
        P(f"- 끝: 탐색기 시계 {r['end'][1] // 60}분 {r['end'][1] % 60}초 (벽시계 {r['end'][0]:.0f} s → 실시간 비율 ≈ {r['end'][1] / max(r['end'][0], 1e-6):.0%}), 지도 {r['map_name']}")
    else:
        P(f"- **끝 줄 없음** (중간에 꺼졌거나 아직 도는 중). 로그 길이 벽시계 {r['span']:.0f} s")
    n1 = sum(1 for g in r["goals"] if g["stage"] == 1); n2 = sum(1 for g in r["goals"] if g["stage"] == 2)
    P(f"- 목표: 1단계 관찰점 {n1} · 2단계 경계 옆 {n2} · 3단계 더듬기 {len(r['crawls'])} · Nav2 멈칫 {len(r['stalls'])}")
    reasons = {}
    for g in r["giveups"]:
        reasons[g["reason"]] = reasons.get(g["reason"], 0) + 1
    P(f"- 포기 {len(r['giveups'])}: " + (", ".join(f"{k} {v}" for k, v in sorted(reasons.items(), key=lambda x: -x[1])) or "없음"))
    sim_total = r["end"][1] if r["end"] else None
    w = r["waits"] * SETTLE_S
    P(f"- 지도 기다림: {r['waits']}번 × {SETTLE_S:.0f} s = {w:.0f} s (탐색기 시계)" + (f" = 전체의 {w / sim_total:.0%}" if sim_total else ""))
    P("- 바퀴 주인 (벽시계): " + ", ".join(f"{k} {v:.0f} s" for k, v in sorted(r["owner_dur"].items(), key=lambda x: -x[1])))
    P(f"- WARN {r['warn']} · 오류 {r['errors']}")
    P("")
    P(f"## 경계별 사다리 (같은 경계 = {NEAR} m 안)")
    P("| 경계 (x, y) | 처음 (s) | 거친 단계 | 결과 | 걸린 벽시계 (s) |")
    P("|---|---|---|---|---|")
    for L in sorted(r["ladder"], key=lambda L: L["t_first"]):
        st = "→".join(str(s) for s in L["stages"]) or "-"
        res = L["result"] or ("닫힘 (다시 안 고름)" if L["stages"] else "-")
        took = f"{L['t_end'] - L['t_first']:.0f}" if L.get("t_end") is not None and L["stages"] else ""
        P(f"| ({L['f0'][0]:+.2f}, {L['f0'][1]:+.2f}) | {L['t_first']:.0f} | {st} | {res} | {took} |")
    P("")
    P("## 시간표 (벽시계 s, 목표 번호 = 그림 번호)")
    rows = [(g["t"], f"#{i} {g['stage']}단계 목표 → 경계 ({g['f'][0]:+.2f}, {g['f'][1]:+.2f}), 갈 곳 ({g['v'][0]:+.2f}, {g['v'][1]:+.2f}) {g['d']:.2f} m")
            for i, g in enumerate(r["goals"], 1)]
    rows += [(c["t"], f"3단계 더듬기 → ({c['f'][0]:+.2f}, {c['f'][1]:+.2f})") for c in r["crawls"]]
    rows += [(g["t"], f"포기 {g['reason']} @({g['f'][0]:+.2f}, {g['f'][1]:+.2f})") for g in r["giveups"]]
    rows += [(t, "멈칫: " + s[:50]) for t, s in r["stalls"]]
    for t, txt in sorted(rows, key=lambda x: x[0]):
        P(f"- {t:6.0f}  {txt}")


def load_map(yaml_path):
    from PIL import Image
    t = open(yaml_path, encoding="utf-8").read()
    res = float(re.search(r"resolution:\s*([\d.]+)", t).group(1))
    o = [float(v) for v in re.findall(r"-?[\d.]+", re.search(r"origin:(.*)", t).group(1))][:2]
    img = re.search(r"image:\s*(\S+)", t).group(1)
    img = img if os.path.isabs(img) else os.path.join(os.path.dirname(yaml_path), img)
    return Image.open(img).convert("L"), res, o


def draw(r, png, sim_yaml, truth_yaml=None, room_json=None, S=8):
    from PIL import Image, ImageDraw
    maps = [m for m in (sim_yaml, truth_yaml) if m]
    if not maps:
        sys.exit("--png 은 --map 이나 --truth 가 필요")
    L = [load_map(m) for m in maps]
    res = L[0][1]
    pts = [p for g in r["goals"] for p in (g["f"], g["v"])] + [g["f"] for g in r["giveups"]] + [(0.0, 0.0)]
    x0 = min([o[0] for _, _, o in L] + [p[0] - 0.3 for p in pts]); y0 = min([o[1] for _, _, o in L] + [p[1] - 0.3 for p in pts])
    x1 = max([o[0] + im.width * res for im, _, o in L] + [p[0] + 0.3 for p in pts])
    y1 = max([o[1] + im.height * res for im, _, o in L] + [p[1] + 0.3 for p in pts])
    W, H = int((x1 - x0) / res) * S, int((y1 - y0) / res) * S
    P = lambda x, y: ((x - x0) / res * S, H - (y - y0) / res * S)
    can = Image.new("RGB", (W, H), (205, 205, 205)); d = ImageDraw.Draw(can, "RGBA")
    if sim_yaml:
        im, _, o = load_map(sim_yaml); px = im.load()
        for rr in range(im.height):
            for c in range(im.width):
                v = px[c, rr]; X, Y = P(o[0] + c * res, o[1] + (im.height - rr) * res)
                if v >= 250: d.rectangle([X, Y, X + S - 1, Y + S - 1], fill=(255, 255, 255))
                elif v <= 50: d.rectangle([X, Y, X + S - 1, Y + S - 1], fill=(30, 30, 30))
    if truth_yaml:
        im, _, o = load_map(truth_yaml); px = im.load()
        for rr in range(im.height):
            for c in range(im.width):
                if px[c, rr] <= 50:
                    X, Y = P(o[0] + c * res, o[1] + (im.height - rr) * res)
                    d.rectangle([X + 2, Y + 2, X + S - 3, Y + S - 3], outline=(216, 90, 48))
    if room_json:
        room = json.load(open(room_json, encoding="utf-8"))
        polys = [f["corners"] for f in room.get("furniture", [])] + [h["corners_guess"] for h in room.get("floor_hazards", [])]
        for poly in polys:
            d.polygon([P(x, y) for x, y in poly], fill=(186, 117, 23, 50), outline=(186, 117, 23, 255))
    for i, g in enumerate(r["goals"], 1):
        X, Y = P(*g["v"]); FX, FY = P(*g["f"])
        d.line([X, Y, FX, FY], fill=(55, 138, 221, 160), width=1)
        if g["stage"] == 1: d.ellipse([X - 7, Y - 7, X + 7, Y + 7], outline=(55, 138, 221), width=2)
        else: d.rectangle([X - 7, Y - 7, X + 7, Y + 7], outline=(83, 74, 183), width=2)
        d.text((X + 8, Y - 14), str(i), fill=(12, 68, 124))
    for c in r["crawls"]:
        X, Y = P(*c["f"]); d.polygon([(X, Y - 8), (X - 7, Y + 6), (X + 7, Y + 6)], outline=(15, 110, 86))
    for g in r["giveups"]:
        X, Y = P(*g["f"])
        d.line([X - 7, Y - 7, X + 7, Y + 7], fill=(226, 75, 74), width=3); d.line([X - 7, Y + 7, X + 7, Y - 7], fill=(226, 75, 74), width=3)
        d.text((X + 9, Y + 2), g["reason"], fill=(163, 45, 45))
    X, Y = P(0, 0); d.ellipse([X - 6, Y - 6, X + 6, Y + 6], fill=(29, 158, 117))
    can.save(png)
    print(f"\n그림 → {os.path.relpath(png, REPO)}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?", help="탐색기 로그 (기본: logs/ros 에서 가장 최근)")
    ap.add_argument("--list", action="store_true", help="탐색기 로그 목록")
    ap.add_argument("--map", help="그 판에서 저장한 지도 yaml (logs/sim/…)")
    ap.add_argument("--truth", help="정답 지도 yaml (월드를 만든 실물 지도)")
    ap.add_argument("--room", help="가구 json (테두리만 그림)")
    ap.add_argument("--png", help="그림 저장 경로")
    a = ap.parse_args()
    logs = find_logs()
    if a.list:
        for p in logs:
            ev = parse(p)
            last = ev[-1][2][:60] if ev else ""
            print(f"{os.path.relpath(p, REPO)}  줄 {len(ev)}  마지막: {last}")
        return
    path = a.log or (logs[-1] if logs else None)
    if not path:
        sys.exit("탐색기 로그 없음 (logs/ros, logs/sim)")
    ev = parse(path)
    if not ev:
        sys.exit(f"EXPLORE 줄 없음: {path}")
    r = analyze(ev)
    report(path, r)
    if a.png:
        draw(r, a.png, a.map, a.truth, a.room)


if __name__ == "__main__":
    main()
