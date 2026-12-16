#!/usr/bin/env python3
"""[Pi] 심박 기록(heartbeat.jsonl) → 부하 표 (12-16 Jasper: "부하를 100 중 얼마로").

  python3 tools/bench/load_report.py                 # 오늘 기록 전부
  python3 tools/bench/load_report.py --last 300      # 최근 300 초만 (탐색 한 판 등)

Pi 전체(코어 4개) = 100 으로 바꿔서 묶음별 평균·최대. heartbeat 의 procs 는 코어 하나 = 100 이라 ÷ 4.
"""
import argparse
import json
import time
from pathlib import Path

NAV2 = {"controller", "planner", "bt_navigator", "behavior", "velocity_smoother", "smoother", "collision_monitor",
        "lifecycle", "waypoint", "route", "docking", "map_server"}
UNUSED = {"smoother", "waypoint", "route", "docking"}
VISION = {"floor_hazard", "world_model", "floor_perception", "yolo", "executive", "look", "labels", "camera"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--file", default=str(Path.home() / "scr_logs" / time.strftime("%Y-%m-%d") / "heartbeat.jsonl"))
    ap.add_argument("--last", type=float, default=None, help="최근 몇 초만")
    a = ap.parse_args()
    rows = [json.loads(l) for l in open(a.file) if l.strip()]
    if a.last:
        rows = [r for r in rows if r["t"] >= rows[-1]["t"] - a.last]
    if not rows:
        return print("기록 없음")
    groups = sorted({g for r in rows for g in r.get("procs", {})})
    avg = {g: sum(r.get("procs", {}).get(g, 0.0) for r in rows) / len(rows) / 4 for g in groups}
    mx = {g: max(r.get("procs", {}).get(g, 0.0) for r in rows) / 4 for g in groups}
    tot = [r.get("cpu", 0.0) for r in rows]
    span = rows[-1]["t"] - rows[0]["t"]
    print(f"{len(rows)}줄 · {span:.0f} s · 전체 사용 평균 {sum(tot) / len(tot):.0f} / 최대 {max(tot):.0f} (100 = 코어 4개) · 온도 최대 {max(r.get('temp', 0) for r in rows):.0f}°C")

    def block(name, keys):
        ks = [g for g in groups if g in keys]
        print(f"  {name:<10} 평균 {sum(avg[g] for g in ks):5.1f}  (최대 합 {sum(mx[g] for g in ks):5.1f})")
        for g in sorted(ks, key=lambda g: -avg[g]):
            print(f"      {g:<18} {avg[g]:5.1f}  최대 {mx[g]:5.1f}{'   ← 안 씀' if g in UNUSED else ''}")
    block("Nav2", NAV2)
    block("비전·세계", VISION)
    rest = [g for g in groups if g not in NAV2 | VISION]
    block("나머지", set(rest))
    print("  (최대 합은 같은 순간이 아닐 수 있음. 줄마다 보려면 --last 로 좁혀서)")


if __name__ == "__main__":
    main()
