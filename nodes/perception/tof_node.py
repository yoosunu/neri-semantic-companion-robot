#!/usr/bin/env python3
"""tof_node — ToF (VL53L5CX 8×8) → 라이다 아래 낮은 장애물 점 → costmap. (12-15, Jasper 와 설계)

읽는 법 (12-14 실물 표로 정함):
  한 장 = 8×8 칸, 칸마다 "그 방향 몇 mm 에 뭔가". 칸 방향은 정해져 있으니 칸 하나 = 점 하나 (앞 x, 옆 y, 높이 z).
  - 바닥 칸 (빈 바닥에서 바닥을 본 칸, 아래 세 줄): 바닥 기준표와 비교 → 기준보다 FLOOR_MARGIN 넘게 가까우면 장애물
      (12-14: 각도 계산만으로는 세 번째 줄 바닥이 2 cm 뜸 = 칸이 바닥을 41~82 cm 로 길게 스쳐 가까운 끝을 냄 [추정].
       칸마다 '빈 바닥이면 몇 mm' 를 저장해 두면 각도 오차·칸 모양이 기준표 안에 같이 들어감. 체중계 장면 대보기: 맞게 갈림)
  - 나머지 칸: 거리 → 점 → 높이가 MIN_H ~ MAX_H (머리 높이) 이고 MAX_RANGE 안이면 장애물
  - 상태가 5·9 아님 (표의 "--") = 센서가 못 믿겠다 = 모름 → 아무것도 안 함
  - 튀는 값: 같은 칸이 2장 연속 장애물 (거리 차 CONFIRM_MM 안) 일 때만 내보냄
내보냄 (프레임 tof_link = 센서 자리, base_footprint 기준 정적 TF 를 이 노드가 냄):
  /tof/points  장애물 점 (costmap tof_layer 가 찍음)
  /tof/clear   바닥 칸 중 "평소대로 바닥" 인 점 → costmap 이 센서→그 점 사이를 비움 (위 칸 광선으로는 안 비움: 낮은 장애물 위를 지나가니까)
쓰는 곳: config/nav2_ugv02.yaml tof_layer (라이다가 못 지우는 따로 층). Nav2 가 알아서 피함. mover 몸 폭 띠는 다음.

  [Pi] 바닥 기준표 (앞 1 m 비우고, 장착 바꾸면 다시):
       source ~/scr_ws/install/setup.bash && ~/tof-venv/bin/python -u nodes/perception/tof_node.py --calibrate
  [Pi] 실행: source ~/scr_ws/install/setup.bash && ~/tof-venv/bin/python -u nodes/perception/tof_node.py
"""
import argparse
import json
import math
import os
import signal
import sys
import time
from collections import deque

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "system"))
import tof_overlap  # noqa: E402
from mounts import TOF_AHEAD_OF_LASER, TOF_X, TOF_Z  # noqa: E402

ROT = 3                   # np.rot90 횟수 (11-17 손 가리기: 위 = 위, 왼 = 로봇 왼쪽)
VALID = (5, 9)            # target_status 믿는 값
FOV = math.radians(45.0)  # 위아래·좌우 시야 (8 칸 → 칸당 5.6°)
SCAN_NEAR = 0.15          # s, 겹침 검사에 쓸 스캔은 ToF 가 찍힌 때와 이 안 (회전 중 다른 때 스캔이면 벽이 옆으로 밀림)
FLOOR_ZONE_H = 0.04       # m, 기준표에서 이 높이 아래에 닿은 칸 = 바닥 칸
FLOOR_MARGIN = 0.03       # m, 바닥 칸이 기준보다 이만큼 넘게 가까우면 장애물 (12-14 체중계 9~14 cm 가까움)
FLOOR_SIGMA = 3.0         #   단, 그 칸 흔들림(std) × 이것이 더 크면 그걸로 (12-15 기준표: 아래 줄 0.2~0.5 cm, 세 번째 줄 1.3~1.8 cm → ~5 cm)
FLOOR_MAX_STD = 0.03      # m, 기준표에서 흔들림이 이보다 큰 칸은 바닥 칸 아님 (12-15: 다섯 번째 줄 40~80 cm = 먼 것과 바닥이 섞여 왔다 갔다)
MIN_H, MAX_H = 0.02, 0.30 # m, 바닥 아닌 칸: 이 높이 사이면 장애물 (0.30 ≈ 팬틸트 머리)
MAX_RANGE = 1.0           # m, 이보다 먼 점은 안 씀 (칸이 굵어짐: 1 m 에서 ~10 cm. 12-15: 1.2 → 1.0, 1 m 넘는 위 칸 흔들림 29~63 cm)
CONFIRM_MM = 50           # 2장 연속 같은 칸 거리 차 이 안이면 같은 것
CLIFF_N = 3               # 12-27 내리막: 바닥 칸이 이만큼 연속 장 "기준보다 멀거나 값 없음" 이어야 낭떠러지 (~0.5 s, 그동안 4 cm 감)
CLIFF_MIN_CELLS = 2       #   그리고 한 장에 이만큼 이상 칸이 같이 그래야 (칸 하나 튀는 값·검은 얼룩 하나로는 안 막음)
RANGING_HZ = 15           # 센서에 시킨 재는 빠르기 (실제로 읽는 건 I2C 때문에 5~8 Hz)
FLOOR_FILE = os.path.expanduser("~/scr_logs/tof_floor.json")


def zone_angles():
    """회전한 8×8 의 칸마다 (위아래 a, 좌우 b) rad. 위 줄 a > 0, 왼쪽 열 b > 0 (로봇 왼쪽 = +y)"""
    step = FOV / 8
    a = np.array([(3.5 - i) * step for i in range(8)])[:, None] * np.ones((1, 8))
    b = np.ones((8, 1)) * np.array([(3.5 - j) * step for j in range(8)])[None, :]
    return a, b


def to_grid(dist, stat):
    """라이브러리 출력 → 회전한 8×8 (m), 못 믿는 칸 nan"""
    d = np.array(dist[:64], dtype=float).reshape(8, 8) / 1000.0
    s = np.array(stat[:64]).reshape(8, 8)
    d[~np.isin(s, VALID)] = np.nan
    return np.rot90(d, ROT)


def open_sensor(hz=RANGING_HZ):
    import vl53l5cx_ctypes as vl
    print("ToF 켜는 중 (펌웨어 올림, 수 초)...", flush=True)
    s = vl.VL53L5CX()
    s.set_resolution(8 * 8)
    s.set_ranging_frequency_hz(hz)
    s.start_ranging()
    return s


def read(s):
    """→ (8×8 거리, 이 장이 찍힌 지 몇 초 됐나, 기록용 원본). 새 장이 없으면 None

    12-28 규칙 1 (docs/design/sensor-rules.md): 찍힌 순간이 기준. 숫자를 박지 않고 장마다 잼:
      늦음 = 읽는 데 걸린 시간 (I2C, 매번 잼) + 재는 주기 하나 (재는 중간까지 반 주기 + 읽기 전 기다린 평균 반 주기)
    12-20 녹화 (돌 때 ToF 점을 라이다 벽에 맞춤) 로 따로 구한 늦음 = 0.20 s (0.15~0.25)"""
    if not s.data_ready():
        return None
    t_read = time.monotonic()
    dt = s.get_data()
    read_time = time.monotonic() - t_read
    age = read_time + 1.0 / RANGING_HZ
    grid = to_grid(list(np.array(dt.distance_mm).flatten()), list(np.array(dt.target_status).flatten()))
    # 기록용 (/tof/raw): 못 믿는 칸도 그대로. [늦음 s] + 거리 64 (m) + 상태 64, 둘 다 회전한 8×8 의 줄 순서
    raw_dist = np.rot90(np.array(dt.distance_mm, dtype=float).flatten()[:64].reshape(8, 8) / 1000.0, ROT)
    raw_status = np.rot90(np.array(dt.target_status, dtype=float).flatten()[:64].reshape(8, 8), ROT)
    raw = [age] + raw_dist.flatten().tolist() + raw_status.flatten().tolist()
    return grid, age, raw


def calibrate(secs):
    """빈 바닥 secs 초 → 칸마다 중앙값 → FLOOR_FILE"""
    s = open_sensor()
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    frames, t0 = [], time.time()
    while not stop and time.time() - t0 < secs:
        got = read(s)
        if got is None:
            time.sleep(0.005)
            continue
        frames.append(got[0])
    s.stop_ranging()
    stack = np.array(frames)
    import warnings
    warnings.simplefilter("ignore", RuntimeWarning)                    # 늘 "--" 인 칸 (중앙값 없음) 경고
    med = np.nanmedian(stack, axis=0)
    spread = np.nanstd(stack, axis=0)
    a, _ = zone_angles()
    h = TOF_Z + med * np.tan(a)
    floor = (h < FLOOR_ZONE_H) & ~np.isnan(med) & (np.nan_to_num(spread, nan=9.0) < FLOOR_MAX_STD)
    os.makedirs(os.path.dirname(FLOOR_FILE), exist_ok=True)
    with open(FLOOR_FILE, "w") as f:
        json.dump({"t": time.strftime("%Y-%m-%d %H:%M:%S"), "frames": len(frames),
                   "floor_m": [[None if (np.isnan(v) or not fl) else round(float(v), 4) for v, fl in zip(r, fr)]
                               for r, fr in zip(med, floor)],
                   "std_m": [[None if np.isnan(v) else round(float(v), 4) for v in r] for r in spread]}, f, indent=1)
    print(f"{len(frames)} 장 ({len(frames) / max(secs, 1e-6):.1f} Hz). 바닥 칸 {int(floor.sum())}개 → {FLOOR_FILE}")
    print("칸별 중앙값 cm (* = 바닥 칸) / 흔들림 std cm")
    for r in range(8):
        print(" ".join("   --" if np.isnan(med[r, c]) else f"{med[r, c] * 100:4.0f}{'*' if floor[r, c] else ' '}" for c in range(8))
              + "   |  " + " ".join("  -" if np.isnan(spread[r, c]) else f"{spread[r, c] * 100:3.1f}" for c in range(8)))


def main():
    ap = argparse.ArgumentParser(description="ToF → /tof/points, /tof/clear")
    ap.add_argument("--calibrate", type=float, nargs="?", const=10.0, default=None, help="빈 바닥 기준표 (초, 기본 10)")
    a, _ = ap.parse_known_args()                                        # --ros-args … 는 그대로 rclpy 로
    if a.calibrate is not None:
        return calibrate(a.calibrate)

    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
    from rclpy.duration import Duration
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan, PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Float32MultiArray, Header
    from tf2_ros import StaticTransformBroadcaster

    if not os.path.exists(FLOOR_FILE):
        print(f"바닥 기준표 없음: {FLOOR_FILE} → 먼저 --calibrate")
        return
    fl = json.load(open(FLOOR_FILE))
    base = np.array([[np.nan if v is None else v for v in r] for r in fl["floor_m"]])
    std = np.array([[0.0 if v is None else v for v in r] for r in fl.get("std_m", [[None] * 8] * 8)])
    margin = np.maximum(FLOOR_MARGIN, FLOOR_SIGMA * std)               # 칸마다 "얼마나 가까워야 장애물"
    za, zb = zone_angles()
    tan_a, tan_b = np.tan(za), np.tan(zb)
    is_floor = ~np.isnan(base)

    rclpy.init()
    node = Node("tof")
    log = node.get_logger()
    pub_pts = node.create_publisher(PointCloud2, "tof/points", 5)
    pub_clr = node.create_publisher(PointCloud2, "tof/clear", 5)
    pub_raw = node.create_publisher(Float32MultiArray, "tof/raw", 5)       # 12-28 녹화용: 센서 탓 / 자리 탓 / 비용지도 탓 가르기
    scans = deque(maxlen=10)                                           # (시각 s, 스캔) 최근 1 s
    # ToF 읽기가 ~0.15 s 씩 줄을 막음 → 같은 줄에서 받으면 스캔이 밀려 옛것만 남음 → 스캔은 따로 받음
    node.create_subscription(LaserScan, "scan_deskew",
                             lambda m: scans.append((Time.from_msg(m.header.stamp).nanoseconds * 1e-9, m)), qos_profile_sensor_data,
                             callback_group=MutuallyExclusiveCallbackGroup())

    def lidar_at(seen_at):
        """ToF 가 찍힌 때와 가장 가까운 스캔 → 라이다 중심 (방향, 거리). SCAN_NEAR 안에 없으면 None"""
        recent = list(scans)
        if recent:
            t_scan, m = min(recent, key=lambda ts: abs(ts[0] - seen_at))
            if abs(t_scan - seen_at) <= SCAN_NEAR:
                return tof_overlap.scan_polar(m.ranges, m.angle_min, m.angle_increment)
        state["no_scan"] += 1
        return None

    def drop_known_walls(points, lidar):
        """라이다가 이미 아는 벽 점을 뺌 (tof_overlap.py). 스캔이 없으면 안 뺌 (모르면 남김)"""
        if not points or lidar is None:
            return points
        bearing, dist = lidar
        return [p for p in points if not tof_overlap.is_known_wall(p[0] + TOF_AHEAD_OF_LASER, p[1], bearing, dist)]

    tfb = StaticTransformBroadcaster(node)
    t = TransformStamped()
    t.header.stamp = node.get_clock().now().to_msg()
    t.header.frame_id, t.child_frame_id = "base_footprint", "tof_link"
    t.transform.translation.x, t.transform.translation.z = TOF_X, TOF_Z
    t.transform.rotation.w = 1.0
    tfb.sendTransform(t)
    log.info(f"바닥 기준표 {fl['t']} ({fl['frames']} 장), 바닥 칸 {int(is_floor.sum())}개, "
             f"가까움 기준 {np.nanmin(np.where(is_floor, margin, np.nan)) * 100:.1f}~{np.nanmax(np.where(is_floor, margin, np.nan)) * 100:.1f} cm")

    s = open_sensor()
    state = {"prev": None, "n": 0, "obs": 0, "cliff": 0, "age": 0.0, "wall": 0, "no_scan": 0, "mixed": 0, "t": time.time(), "cliff_cnt": np.zeros((8, 8), int)}

    def tick():
        got = read(s)
        if got is None:
            return
        g, age, raw = got
        pub_raw.publish(Float32MultiArray(data=raw))
        t_seen = node.get_clock().now() - Duration(seconds=age)       # 이 장이 찍힌 시각
        valid = ~np.isnan(g)
        h = TOF_Z + g * tan_a                                         # 바닥에서 높이 (칸 가운데 각도로)
        near_floor = is_floor & valid & (g < base - margin) & (g < MAX_RANGE)   # 바닥 칸: 기준보다 확 가까움
        # 12-27 내리막 (Jasper: 현관으로 고꾸라지지 않게 — ToF 를 산 이유의 절반): 바닥 칸인데 기준보다 margin 넘게 멂
        #   = 바닥이 꺼짐. 전엔 이걸 "평소 바닥" 으로 쳐서 /tof/clear 로 그 자리를 비웠음 (길을 터 줌).
        #   CLIFF_N 장 연속 + 한 장에 CLIFF_MIN_CELLS 칸 이상일 때만 → 그 칸의 "원래 바닥 자리" 에 장애물 점 (costmap tof_layer 가 막고, mover 도 멈춤)
        # 12-27 실측: 진짜 턱(현관)은 값이 "기준보다 멀게" 옴 ([5,6] 42→61, [5,7] 43→71 cm). "값 없음" 은 멀쩡한 복도에서도
        #   시야 끝 칸(6·7열 4·5줄)이 계속 내서 오탐 → 값 없음은 낭떠러지로 안 침
        far = is_floor & valid & (np.nan_to_num(g, nan=0.0) > base + margin)
        lidar = lidar_at(t_seen.nanoseconds * 1e-9)
        # 12-28: 침대 다리처럼 라이다가 본 물건이 같은 칸에 걸리면 바닥과 섞인 값 → 낭떠러지라고 안 함 (스캔이 없으면 예전처럼 엄격하게)
        if far.any() and lidar is not None:
            mixed = far & tof_overlap.mixed_cells(za[:, 0], zb[0], TOF_Z, TOF_AHEAD_OF_LASER, *lidar)
            state["mixed"] += int(mixed.sum())
        else:
            mixed = np.zeros_like(far)
        far_sure = far & ~mixed
        cc = state["cliff_cnt"]
        cc[:] = np.where(far_sure, cc + 1, 0)
        cliff = far_sure & (cc >= CLIFF_N)
        if cliff.sum() < CLIFF_MIN_CELLS:
            cliff = np.zeros_like(cliff)
        free_floor = is_floor & valid & ~near_floor & ~far               # 바닥 칸: 평소대로 바닥 (꺼진 칸은 안 비움, 값 없는 칸도 안 비움)
        body = ~is_floor & valid & (h > MIN_H) & (h < MAX_H) & (g < MAX_RANGE)
        obs = near_floor | body
        prev = state["prev"]                                             # 지난 장의 장애물 칸 거리 (아니면 nan)
        if prev is None:
            ok = np.zeros_like(obs)
        else:
            ok = obs & ~np.isnan(prev) & (np.abs(g - np.nan_to_num(prev, nan=-9.0)) < CONFIRM_MM / 1000.0)
        state["prev"] = np.where(obs, g, np.nan)
        hdr = Header(stamp=t_seen.to_msg(), frame_id="tof_link")
        z_obs = np.maximum(g * tan_a, -TOF_Z + MIN_H + 0.01)            # 바닥 칸 장애물도 높이 ≥ 3 cm 로 (층 높이 필터 통과)
        pts = [(float(g[r, c]), float(g[r, c] * tan_b[r, c]), float(z_obs[r, c])) for r, c in zip(*np.nonzero(ok))]
        n_before = len(pts)
        pts = drop_known_walls(pts, lidar)
        state["wall"] += n_before - len(pts)
        z_cliff = -TOF_Z + MIN_H + 0.01                                  # 바닥 위 3 cm (층 높이 필터 통과)
        cl = [(float(base[r, c]), float(base[r, c] * tan_b[r, c]), z_cliff) for r, c in zip(*np.nonzero(cliff))]
        pts += cl
        clr = [(float(g[r, c]), float(g[r, c] * tan_b[r, c]), -TOF_Z) for r, c in zip(*np.nonzero(free_floor))]
        pub_pts.publish(point_cloud2.create_cloud_xyz32(hdr, pts))
        pub_clr.publish(point_cloud2.create_cloud_xyz32(hdr, clr))
        state["n"] += 1
        state["age"] += age
        state["obs"] += len(pts)
        state["cliff"] += len(cl)
        if cl and state.get("cliff_said", 0) < time.time() - 1.0:
            state["cliff_said"] = time.time()
            why = " ".join(f"[{r},{c}] 기준 {base[r, c] * 100:.0f}→{'없음' if np.isnan(g[r, c]) else f'{g[r, c] * 100:.0f}'}"
                           for r, c in zip(*np.nonzero(cliff)))   # 12-27 오탐 가르기: 멀어서인지 값이 없어서인지
            log.warn(f"낭떠러지 {len(cl)} 칸 (가장 가까운 바닥 자리 {min(p[0] for p in cl) * 100:.0f} cm 앞) | 칸 [줄,열] 기준→지금 cm: {why}")
        if time.time() - state["t"] >= 5.0 and os.environ.get("TOF_DEBUG"):
            # 12-27 디버그 (TOF_DEBUG=1): 바닥 칸 줄마다 "기준→지금" cm, 값 없음 = --, 낭떠러지 후보(멀게) 는 * 표시
            for r in range(8):
                if is_floor[r].any():
                    row = " ".join("   .   " if not is_floor[r, c] else
                                   f"{base[r, c] * 100:3.0f}→{'--' if np.isnan(g[r, c]) else f'{g[r, c] * 100:.0f}'}{'*' if far[r, c] else ' '}"
                                   for c in range(8))
                    log.info(f"바닥 줄 {r}: {row}")
        if time.time() - state["t"] >= 5.0:
            near = [p[0] for p in pts]
            log.info(f"{state['n'] / (time.time() - state['t']):.1f} Hz · 장애물 점 평균 {state['obs'] / max(state['n'], 1):.1f}개"
                     + f" · 벽이라 버림 {state['wall'] / max(state['n'], 1):.1f}개"
                     + (f" · 맞는 스캔 없음 {state['no_scan']}장" if state["no_scan"] else "")
                     + (f" · 물건과 섞인 바닥 칸 {state['mixed'] / max(state['n'], 1):.1f}개" if state["mixed"] else "")
                     + f" · 늦음 {state['age'] / max(state['n'], 1):.2f} s"
                     + (f" · 낭떠러지 점 평균 {state['cliff'] / max(state['n'], 1):.1f}개" if state["cliff"] else "")
                     + (f" · 가장 가까움 {min(near) * 100:.0f} cm" if near else ""))
            state.update(n=0, obs=0, cliff=0, age=0.0, wall=0, no_scan=0, mixed=0, t=time.time())

    node.create_timer(0.01, tick)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        s.stop_ranging()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
