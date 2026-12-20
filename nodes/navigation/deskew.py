"""deskew — 돌면서 찍힌 스캔 한 장을 "찍기 시작한 순간" 방향으로 펴기 (12-20 저녁, Jasper: "버리지 말고 펴서 넣자").

  왜: 스캔을 버리면 SLAM 이 map→odom 을 마지막 스캔 시각으로 찍어서 회전 내내 로봇 위치가 얼고, 10 s 넘게 돌면
      TF 기억(10 s)을 넘어 no_pose (1220c·e·f). 그래서 SLAM 엔 매 장 주되, 휜 만큼 되돌려서 줌.
  빔 시각 (src/sllidar_ros2/src/sllidar_node.cpp 에서 읽음, 가정 아님):
      header.stamp = 한 바퀴 시작. 장치 각도 0→360° 순서로 찍고 (시간순), publish_scan 이 순서를 뒤집어
      ranges[n-1-i] = 장치 i 번째 → ROS 칸 k 가 찍힌 시각 = stamp + (n-1-k)·time_increment.
  펴기: 칸 k 를 찍을 때 센서는 stamp 때보다 w·τ 더 돌아 있음 → stamp 때 센서 기준 각도 = a_k + w·τ_k.
      그 각도의 칸으로 옮김 (칸 폭 0.5° 의 반올림 오차 ≤ 0.25°). 겹치면 가까운 값. 빈 칸은 inf (안 보임).
      옮기는 동안의 직진(평행 이동)은 안 다룸 — 직진 중엔 w ≈ 0 이라 거의 그대로.
  w: odom 회전 속도 (부호 있음, + = 반시계). 라이다는 z 축으로만 180° 돌려 달려서 (URDF laser_yaw = π) 같은 w.
"""
import math

import numpy as np


def beam_times(n, time_increment):
    """ROS 칸 k 가 stamp 뒤 몇 초에 찍혔나 (sllidar: 장치 순서를 뒤집어 담음)"""
    return (n - 1 - np.arange(n)) * time_increment


def deskew(ranges, angle_min, angle_increment, time_increment, w, full_circle=True):
    """휜 스캔 ranges → stamp 순간 센서 기준 ranges (같은 angle_min·increment). 반환: (새 ranges, 옮긴 최대 칸 수)"""
    r = np.asarray(ranges, dtype=float)
    n = len(r)
    if n < 2 or angle_increment == 0.0 or time_increment <= 0.0 or w == 0.0:
        return r.copy(), 0
    tau = beam_times(n, time_increment)
    shift = w * tau / angle_increment                     # 칸 단위로 얼마나 옮기나
    k_new = np.rint(np.arange(n) + shift).astype(int)
    if full_circle:
        k_new %= n
    ok = np.isfinite(r) & (k_new >= 0) & (k_new < n)
    out = np.full(n, np.inf)
    np.minimum.at(out, k_new[ok], r[ok])                  # 겹치면 가까운 것
    return out, int(np.max(np.abs(np.rint(shift))))


def is_full_circle(angle_min, angle_increment, n):
    return abs(abs(angle_increment) * n - 2 * math.pi) < 2 * abs(angle_increment)
