#!/usr/bin/env python3
"""room_memory — 이 집에 뭐가 어디 있었나 (12-20 밤, Jasper: "이사 가기 전에 여기서 살았던 기억을 남기고 싶어").

  무엇: 비전(glance_node)이 본 물건 중 정해진 8 종류만 지도(map) 위 빨간 자리로 표시하고 파일로 남김.
        의자·책상 (dining table)·침대·소파 / 냉장고·TV·휴지통·빨래 바구니.
        크기 추정은 안 함: 카메라가 본 바닥 발자국 + 윤곽 점들의 볼록 껍질을 그대로 그 물건 자리로.
  안 하는 것: costmap 에 안 넣음 (주행엔 영향 없음, 표시와 기록만). 가구 층(floor_hazard)은 그대로.
  입력  semantic/seen (glance_node, 좌표 odom: 고른 물건 + extras = 같은 화면의 확실한 다른 물건들)
  출력  /room/objects  MarkerArray (frame map) — 빨간 반투명 자리 + 테두리 + 흰 이름
        ~/scr_logs/<날짜>/room_objects_<시각>.json — 이름·점수·본 횟수·중심·자리(map 좌표). Gazebo 로 다시 그릴 때 씀
  같은 물건: 같은 이름 + 중심이 MERGE_R 안이면 하나로 (점수 높은 쪽 이름 유지, 자리는 본 점들을 합친 껍질)

  [Pi] python3 -u nodes/perception/room_memory.py      (explore_all.sh 가 비전 켤 때 같이 켬)
"""
import json
import math
import os
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

KEEP = {                       # 비전 이름 → 기억할 이름 (Jasper 12-20 목록. COCO 는 YOLO26, 휴지통·빨래 바구니는 YOLOE 집 단어)
    "chair": "chair", "dining table": "desk", "desk": "desk", "table": "desk",
    "bed": "bed", "couch": "sofa", "sofa": "sofa",
    "refrigerator": "fridge", "tv": "tv",
    "trash can": "trash can", "laundry basket": "laundry basket",
}
MIN_CONF = 0.35                # glance_node coco_on 과 같음 (extras 는 glance 가 이미 0.5 / 가구 0.3 으로 거름)
MERGE_R = 0.6                  # m, 같은 이름이 이 안이면 같은 물건
MAX_PTS = 400                  # 물건 하나에 모아 둘 점 상한 (껍질 계산용)
RED = (0.95, 0.2, 0.2)


def hull(pts):
    """볼록 껍질 (모노톤 체인). pts: [(x, y)] → 반시계 꼭짓점"""
    p = sorted(set(pts))
    if len(p) < 3:
        return p

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for q in p:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], q) <= 0:
            lo.pop()
        lo.append(q)
    for q in reversed(p):
        while len(up) >= 2 and cross(up[-2], up[-1], q) <= 0:
            up.pop()
        up.append(q)
    return lo[:-1] + up[:-1]


class RoomMemory(Node):
    def __init__(self):
        super().__init__("room_memory")
        self.objs = []
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(String, "semantic/seen", self.on_seen, 10)
        self.pub = self.create_publisher(MarkerArray, "/room/objects", 1)
        self.create_timer(1.0, self.publish)
        d = Path.home() / "scr_logs" / time.strftime("%Y-%m-%d")
        d.mkdir(parents=True, exist_ok=True)
        self.out = d / f"room_objects_{time.strftime('%H%M')}.json"
        self.get_logger().info(f"ROOM 준비: {', '.join(sorted(set(KEEP.values())))} → /room/objects (map), 기록 {self.out}")

    def odom_to_map(self):
        """map ← odom (x, y, yaw). 모르면 None"""
        try:
            t = self.tf.lookup_transform("map", "odom", Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def on_seen(self, m):
        try:
            s = json.loads(m.data)
        except Exception:
            return
        T = self.odom_to_map()
        if T is None:
            return
        for d in [s] + list(s.get("extras") or []):
            name = KEEP.get(str(d.get("name", "")).replace("_", " ").rstrip("?").strip())
            if name is None or float(d.get("conf", 0.0)) < MIN_CONF or d.get("cut"):
                continue
            pts = [tuple(p[:2]) for p in (d.get("footprint") or []) + (d.get("outline") or []) if len(p) >= 2]
            if not pts:
                pts = [(d["wx"], d["wy"])]
            self.add(name, float(d["conf"]), [self.tr(T, x, y) for x, y in pts])

    @staticmethod
    def tr(T, x, y):
        c, s = math.cos(T[2]), math.sin(T[2])
        return (T[0] + c * x - s * y, T[1] + s * x + c * y)

    def add(self, name, conf, pts):
        cx, cy = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
        for o in self.objs:
            if o["name"] == name and math.hypot(o["cx"] - cx, o["cy"] - cy) < MERGE_R:
                o["pts"] = (o["pts"] + pts)[-MAX_PTS:]
                o["n"] += 1
                o["conf"] = max(o["conf"], conf)
                o["cx"] = sum(p[0] for p in o["pts"]) / len(o["pts"])
                o["cy"] = sum(p[1] for p in o["pts"]) / len(o["pts"])
                o["last"] = time.time()
                self.save()
                return
        self.objs.append({"name": name, "conf": conf, "n": 1, "cx": cx, "cy": cy, "pts": pts[-MAX_PTS:],
                          "first": time.time(), "last": time.time()})
        self.get_logger().info(f"ROOM 새 물건 {name} {conf:.2f} ({cx:+.2f}, {cy:+.2f}) · 지금 {len(self.objs)} 개")
        self.save()

    def save(self):
        data = [{"name": o["name"], "conf": round(o["conf"], 3), "seen": o["n"],
                 "center": [round(o["cx"], 3), round(o["cy"], 3)],
                 "shape": [[round(x, 3), round(y, 3)] for x, y in hull(o["pts"])],
                 "first": time.strftime("%H:%M:%S", time.localtime(o["first"])),
                 "last": time.strftime("%H:%M:%S", time.localtime(o["last"]))} for o in self.objs]
        tmp = str(self.out) + ".tmp"
        with open(tmp, "w") as f:
            json.dump({"frame": "map", "objects": data}, f, ensure_ascii=False, indent=1)
        os.replace(tmp, self.out)

    def publish(self):
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()

        def mk(i, kind, rgb, a):
            k = Marker()
            k.header.frame_id, k.header.stamp = "map", now
            k.ns, k.id, k.type, k.action = "room", i, kind, Marker.ADD
            k.pose.orientation.w = 1.0
            k.color.r, k.color.g, k.color.b, k.color.a = (*rgb, a)
            return k

        for i, o in enumerate(self.objs):
            h = hull(o["pts"])
            if len(h) < 3:                                   # 점이 적으면 작은 네모
                x, y, r = o["cx"], o["cy"], 0.1
                h = [(x - r, y - r), (x + r, y - r), (x + r, y + r), (x - r, y + r)]
            fill = mk(i * 3, Marker.TRIANGLE_LIST, RED, 0.45)
            fill.scale.x = fill.scale.y = fill.scale.z = 1.0
            for a, b in zip(h[1:-1], h[2:]):                 # 부채꼴로 채우기
                fill.points += [Point(x=h[0][0], y=h[0][1], z=0.01), Point(x=a[0], y=a[1], z=0.01), Point(x=b[0], y=b[1], z=0.01)]
            edge = mk(i * 3 + 1, Marker.LINE_STRIP, RED, 1.0)
            edge.scale.x = 0.015
            edge.points = [Point(x=x, y=y, z=0.012) for x, y in h + h[:1]]
            text = mk(i * 3 + 2, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0), 1.0)
            text.pose.position.x, text.pose.position.y, text.pose.position.z = o["cx"], o["cy"], 0.25
            text.scale.z = 0.09
            text.text = o["name"].replace(" ", "-")
            arr.markers += [fill, edge, text]
        self.pub.publish(arr)


def main():
    rclpy.init()
    n = RoomMemory()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if n.objs:
            n.save()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
