#!/usr/bin/env python3
"""room.json → 실물 floor_hazard 가 내던 토픽을 대신 냄 (12-07, 시뮬용)

시뮬엔 카메라·glance·floor_hazard 가 없으니, 그때 방에서 알아낸 가구·발닦개(json)를 그대로 다시 냄:
  /semantic/cloud     PointCloud2 (map, z = 0.05) — 가구·발닦개 칸을 채운 점 → costmap semantic_layer (config/nav2_sim_neri.yaml)
  /semantic/furniture String JSON [{name, corners}] — 탐색기가 "가구 밑 경계" 를 버리는 데 씀 (floor_hazard 와 같은 형식)
  /semantic/markers   MarkerArray — RViz 테두리 + 이름 (RViz: Add → By topic → /semantic/markers)

    python3 tools/sim/room_pub.py "Claude outputs/room_1127/room_at_1150.json" --sim
    로봇을 (0,0) 이 아닌 곳에 세웠으면 (X= Y= robot up) 같은 값을 --start 로: SLAM 지도 원점 = 로봇 출발 자리라서 가구를 그만큼 옮김
    python3 tools/sim/room_pub.py "Claude outputs/room_1127/room_at_1150.json" --sim --start -0.45 1.05
"""
import argparse
import json
import math
import struct
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

MARK_Z = 0.05      # nodes/navigation/floor_hazard.py 와 같음
STEP = 0.05        # 점 간격 = 지도 한 칸


def circle(cx, cy, r, n=16):
    return [[cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n)] for k in range(n)]


def inside(poly, x, y):
    """볼록·오목 상관없는 짝홀 판정"""
    ins, n = False, len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            ins = not ins
    return ins


def fill(poly):
    P = np.asarray(poly)
    xs = np.arange(P[:, 0].min(), P[:, 0].max() + STEP / 2, STEP)
    ys = np.arange(P[:, 1].min(), P[:, 1].max() + STEP / 2, STEP)
    return [(x, y) for x in xs for y in ys if inside(poly, x, y)] + [tuple(p) for p in poly]


class RoomPub(Node):
    def __init__(self, room, sim, start=(0.0, 0.0)):
        super().__init__("room_pub", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)] if sim else [])
        self.items = []                                   # (이름, 종류, 다각형)
        sx, sy = start                                    # 12-10: 출발 자리만큼 옮김 (출발 방향은 0° 가정)
        for f in room.get("furniture", []):
            poly = circle(*f["center"], f["radius"]) if f.get("shape") == "round" else f["corners"]
            self.items.append((f["id"], f["kind"], "furniture", [(x - sx, y - sy) for x, y in poly]))
        for h in room.get("floor_hazards", []):
            self.items.append((h["id"], h["kind"], "hazard", [(x - sx, y - sy) for x, y in h["corners_guess"]]))
        self.pts = [p for _, _, _, poly in self.items for p in fill(poly)]
        self.furn = json.dumps([{"name": kind, "corners": [[round(x, 3), round(y, 3)] for x, y in poly]}
                                for _, kind, what, poly in self.items if what == "furniture"])
        self.pub_cloud = self.create_publisher(PointCloud2, "/semantic/cloud", 1)
        self.pub_furn = self.create_publisher(String, "/semantic/furniture", 1)
        self.pub_mk = self.create_publisher(MarkerArray, "/semantic/markers", 1)
        self.create_timer(1.0, self.tick)
        self.get_logger().info(f"ROOM {len(self.items)}개 ({', '.join(i[0] for i in self.items)}), 점 {len(self.pts)}개 → /semantic/cloud 1 Hz")

    def tick(self):
        stamp = self.get_clock().now().to_msg()
        m = PointCloud2()
        m.header.frame_id, m.header.stamp = "map", stamp
        m.height, m.width = 1, len(self.pts)
        m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
        m.is_bigendian, m.point_step, m.is_dense = False, 12, True
        m.row_step = 12 * len(self.pts)
        m.data = b"".join(struct.pack("<fff", float(x), float(y), MARK_Z) for x, y in self.pts)
        self.pub_cloud.publish(m)
        self.pub_furn.publish(String(data=self.furn))
        ma = MarkerArray()
        for i, (name, kind, what, poly) in enumerate(self.items):
            col = ColorRGBA(r=0.85, g=0.35, b=0.19, a=1.0) if what == "furniture" else ColorRGBA(r=0.73, g=0.46, b=0.09, a=1.0)
            ln = Marker(); ln.header.frame_id, ln.header.stamp = "map", stamp
            ln.ns, ln.id, ln.type, ln.action = "room", 2 * i, Marker.LINE_STRIP, Marker.ADD
            ln.scale.x, ln.color = 0.02, col
            ln.points = [Point(x=float(x), y=float(y), z=0.06) for x, y in list(poly) + [poly[0]]]
            ln.pose.orientation.w = 1.0
            tx = Marker(); tx.header.frame_id, tx.header.stamp = "map", stamp
            tx.ns, tx.id, tx.type, tx.action = "room", 2 * i + 1, Marker.TEXT_VIEW_FACING, Marker.ADD
            c = np.mean(np.asarray(poly), 0)
            tx.pose.position.x, tx.pose.position.y, tx.pose.position.z = float(c[0]), float(c[1]), 0.3
            tx.pose.orientation.w = 1.0
            tx.scale.z, tx.color, tx.text = 0.12, col, name
            ma.markers += [ln, tx]
        self.pub_mk.publish(ma)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("room", help="room.json (neri.room/1)")
    ap.add_argument("--sim", action="store_true", help="시뮬 시계 (/clock)")
    ap.add_argument("--start", nargs=2, type=float, default=[0.0, 0.0], metavar=("X", "Y"),
                    help="로봇 출발 자리 (robot up 의 X= Y= 와 같은 값). 가구를 그만큼 옮김")
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    n = RoomPub(json.load(open(a.room, encoding="utf-8")), a.sim, tuple(a.start))
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
