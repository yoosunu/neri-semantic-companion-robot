#!/usr/bin/env python3
"""height_map — ToF 가 본 것을 높이까지 기억하는 노드 (12-29, Jasper 와 설계). 계산: height_map_core.py

  받음  /tof/raw (tof_node: [늦음 s] + 거리 64 + 상태 64), /scan_deskew (라이다가 아는 벽 빼기), TF map → base_footprint
  냄    /height_map/cloud  기억하는 것 전부 (map 기준, z = 높이, 색: 주황 = 뜬 판, 자홍 = 바닥에 놓인 낮은 것) → 전역 비용지도 height_layer, RViz
        /height_map/clear  방금 "없어졌다" 고 정한 칸 → 전역 비용지도가 그 칸만 비움
        /height_map/floor  ToF 가 본 바닥 (하늘색, RViz 용)
        ~/scr_logs/<날짜>/height_map_<시각>.npz  30 s 마다 + 끌 때
  비용지도는 /height_map/cloud 의 마지막 것을 매번 다시 찍음 → 지도가 커져서 층이 비워져도 다음 갱신에 되살아남.
  안 하는 것: 낭떠러지 (tof_node 가 그대로), 로컬 비용지도 (바로 앞은 지금처럼 /tof/points)

  [Pi] source ~/scr_ws/install/setup.bash && python3 -u nodes/perception/height_map.py      (run/explore_all.sh 가 켬)
"""
import json
import math
import os
import struct
import sys
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import Float32MultiArray
from tf2_ros import Buffer, TransformException, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "system"))
import height_map_core as core  # noqa: E402
import tof_overlap  # noqa: E402
from mounts import TOF_AHEAD_OF_LASER, TOF_X, TOF_Z  # noqa: E402

VALID = (5, 9)                 # 센서가 믿는 상태 (tof_node 와 같음)
FLOOR_FILE = os.path.expanduser("~/scr_logs/tof_floor.json")
SCAN_NEAR = 0.15               # s, ToF 가 찍힌 때와 이 안의 스캔만 벽 비교에 씀
BUILD_EVERY = 2.0              # s, 지도 꺼내서 내보내기 (바로 앞은 tof_layer 가 바로 막으므로 느려도 됨)
SAVE_EVERY = 30.0              # s
CLEAR_REPEAT = 3               # 없어진 칸을 이만큼 되풀이해서 비움 (비용지도가 1 Hz 라 한 번이면 놓칠 수 있음)
ORANGE, MAGENTA, SKY = 0xF4966E, 0xC83C78, 0xBFE0F5


def cloud(stamp, xyz, rgb):
    """점 (n × 3) + 색 하나씩 → PointCloud2 (map 기준)"""
    m = PointCloud2()
    m.header.stamp, m.header.frame_id = stamp, "map"
    m.height, m.width = 1, len(xyz)
    m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate(("x", "y", "z", "rgb"))]
    m.point_step, m.row_step, m.is_dense = 16, 16 * len(xyz), True
    m.data = b"".join(struct.pack("<fffI", *p, c) for p, c in zip(xyz, rgb))
    return m


class HeightMapNode(Node):
    def __init__(self):
        super().__init__("height_map")
        floor_file = self.declare_parameter("floor_file", FLOOR_FILE).value
        table = json.load(open(os.path.expanduser(floor_file)))
        base = np.array([[np.nan if v is None else v for v in row] for row in table["floor_m"]], float)
        self.map = core.HeightMap(TOF_X, TOF_Z, base)
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf, self)
        self.scans = deque(maxlen=10)
        self.shown = set()                                  # 지난번에 내보낸 칸
        self.gone = deque(maxlen=CLEAR_REPEAT)              # 최근에 없어진 칸들
        self.n_no_pose = self.n_no_scan = 0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(PointCloud2, "height_map/cloud", latched)
        self.pub_clear = self.create_publisher(PointCloud2, "height_map/clear", 5)
        self.pub_floor = self.create_publisher(PointCloud2, "height_map/floor", latched)
        self.create_subscription(LaserScan, "scan_deskew", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Float32MultiArray, "tof/raw", self.on_tof, 10)
        self.create_timer(BUILD_EVERY, self.publish)
        self.create_timer(SAVE_EVERY, self.save)
        folder = os.path.expanduser(time.strftime("~/scr_logs/%Y-%m-%d"))
        os.makedirs(folder, exist_ok=True)
        self.path = self.declare_parameter("out", os.path.join(folder, time.strftime("height_map_%H%M.npz"))).value
        self.get_logger().info(f"[height] 시작: 바닥 기준표 {table.get('t', '?')}, 저장 {self.path}")

    def on_scan(self, m):
        self.scans.append((Time.from_msg(m.header.stamp).nanoseconds * 1e-9, m))

    def pose_at(self, t):
        """찍힌 순간의 몸 자리 (지도 기준). 모르면 None → 그 장은 안 씀 (틀린 자리에 적느니 버림)"""
        try:
            tr = self.tf.lookup_transform("map", "base_footprint", t).transform
        except TransformException:
            return None
        q = tr.rotation
        return tr.translation.x, tr.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def known_wall(self, grid, seen_at):
        """칸마다: 라이다가 이미 아는 벽인가"""
        out = np.zeros((8, 8), bool)
        near = min(self.scans, key=lambda s: abs(s[0] - seen_at), default=None)
        if near is None or abs(near[0] - seen_at) > SCAN_NEAR:
            self.n_no_scan += 1
            return out
        m = near[1]
        bearing, dist = tof_overlap.scan_polar(m.ranges, m.angle_min, m.angle_increment)
        for r, c in np.argwhere(~np.isnan(grid) & (np.nan_to_num(grid, nan=9.0) < core.MAX_RANGE)):
            d = grid[r, c]
            out[r, c] = tof_overlap.is_known_wall(d + TOF_AHEAD_OF_LASER, d * math.tan(self.map.col_ang[r, c]), bearing, dist)
        return out

    def on_tof(self, m):
        a = np.asarray(m.data, float)
        if len(a) != 129:
            return
        grid = np.where(np.isin(a[65:].reshape(8, 8), VALID), a[1:65].reshape(8, 8), np.nan)
        seen = self.get_clock().now() - Duration(seconds=float(a[0]))
        pose = self.pose_at(seen)
        if pose is None:
            self.n_no_pose += 1
            return
        self.map.add(grid, pose, self.known_wall(grid, seen.nanoseconds * 1e-9))

    def publish(self):
        low, hang, height, floor, corner = self.map.build()
        stamp = (self.get_clock().now() - Duration(seconds=0.3)).to_msg()      # 그때의 tof_link 자리를 TF 가 확실히 알게 조금 앞
        pts, col = [], []
        for mask, color in ((low & ~hang, MAGENTA), (hang, ORANGE)):
            rows, cols = np.nonzero(mask)
            x, y = self.map.cell_xy(rows, cols, corner)
            z = np.where(np.isnan(height[rows, cols]), 0.2, height[rows, cols]) if color == ORANGE else np.full(len(rows), 0.05)
            pts += list(zip(x.tolist(), y.tolist(), z.tolist()))
            col += [color] * len(rows)
        self.pub.publish(cloud(stamp, pts, col))
        now = {(round(p[0], 3), round(p[1], 3)) for p in pts}
        self.gone.append(self.shown - now)
        self.shown = now
        lost = set().union(*self.gone) - now
        if lost:
            self.pub_clear.publish(cloud(stamp, [(x, y, 0.1) for x, y in lost], [0] * len(lost)))
        rows, cols = np.nonzero(floor)
        x, y = self.map.cell_xy(rows, cols, corner)
        self.pub_floor.publish(cloud(stamp, [(a, b, 0.0) for a, b in zip(x.tolist(), y.tolist())], [SKY] * len(rows)))
        self.last = (low, hang, height, floor, corner)
        self.get_logger().info(f"[height] {self.map.frames} 장 · 뜬 판 {int(hang.sum())} 칸 · 낮은 것 {int(low.sum())} 칸 · 바닥 {int(floor.sum())} 칸 · "
                               f"비운 칸 {len(lost)} · 자리 모름 {self.n_no_pose} · 스캔 없음 {self.n_no_scan}", throttle_duration_sec=10.0)

    def save(self):
        if self.map.frames == 0:
            return
        low, hang, height, floor, corner = self.map.build()
        x0, y0 = corner[1] * core.RES - core.HALF_SIZE, corner[0] * core.RES - core.HALF_SIZE
        tmp = self.path + ".tmp.npz"                         # 쓰다가 꺼져도 앞의 것이 남게
        np.savez_compressed(tmp, low=low, hang=hang, height=height, floor=floor, origin=np.array([x0, y0]), res=core.RES)
        os.replace(tmp, self.path)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = HeightMapNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save()
        node.get_logger().info(f"[height] 저장: {node.path}")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
