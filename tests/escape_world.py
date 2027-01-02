#!/usr/bin/env python3
"""탈출 통째 시험 (12-29): 진짜 브리지 + 진짜 mover, 가짜는 바닥·모터·라이다·Nav2 뿐.
  python3 tests/escape_world.py <브리지 실행 파일> [장면 ...]     (VM: ~/scr_ws/install/scr_ugv02/lib/scr_ugv02/ugv02_bridge)
  합격 = 걸려도 스스로 나온다 (뻗지 않음) + 풀리는 순간 안 튄다 (급발진 없음)
바닥 숫자 (떼는 힘·끌리는 힘) 는 지어낸 것 → 실물 힘을 맞히는 시험이 아니라 순서·안전 시험."""
import json, math, os, pty, subprocess, sys, threading, time, tty
from pathlib import Path
os.environ.setdefault("ROS_DOMAIN_ID", "77")
os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "nodes" / "navigation"))
import mover as M  # noqa: E402
import escape  # noqa: E402

FLOOR = dict(stick=25, drag=0, turn=60)


class World(Node):
    """몸 (x, y, yaw) + 양쪽 모터. zone(x) = 그 자리 바닥, wall = 라이다가 못 보는 막힌 x (앞, 뒤)"""
    def __init__(self, zone=None, wall=(9, -9), slip=None, name="world"):
        super().__init__(name)
        self.zone, self.wall, self.slip = zone or (lambda x: FLOOR), wall, slip
        self.x = self.y = self.yaw = 0.0; self.v = [0.0, 0.0]; self.pwm = [0.0, 0.0]; self.od = [0.0, 0.0]; self.rem = [0.0, 0.0]
        self.last_line = time.time(); self.vmax = 0.0; self.maxpwm = 0; self.mute = False; self.alive = True; self.trace = []
        self.m, s = pty.openpty(); tty.setraw(self.m); tty.setraw(s); self.port = os.ttyname(s)
        self.pub = self.create_publisher(LaserScan, "scan", 5); self.br = TransformBroadcaster(self); self.hist = []
        threading.Thread(target=self.read, daemon=True).start(); threading.Thread(target=self.loop, daemon=True).start()

    def read(self):
        buf = b""
        while self.alive:
            try: buf += os.read(self.m, 4096)
            except OSError: return
            *ls, buf = buf.split(b"\n")
            for l in ls:
                try: d = json.loads(l)
                except ValueError: continue
                if d.get("T") == 11: self.pwm = [float(d["L"]), float(d["R"])]; self.last_line = time.time()

    def loop(self):
        t = time.time(); n = 0
        while self.alive:
            time.sleep(0.005); now = time.time(); dt, t = min(now - t, .05), now; n += 1
            if now - self.last_line > 0.5: self.pwm = [0.0, 0.0]                 # 펌웨어 심박
            f = self.zone(self.x); turning = self.pwm[0] * self.pwm[1] < 0
            for i in (0, 1):
                p = self.pwm[i]; s = 1 if p > 0 else -1; a = abs(p) - f["drag"]
                goal = 0.0 if a <= 15 else max(0.0, .08 + (a - 30) * .0052)
                if abs(self.v[i]) < 2e-3 and abs(p) < (f["turn"] if turning else f["stick"]): goal = 0.0
                self.v[i] += (s * goal - self.v[i]) * min(1, dt / .1)
            v = (self.v[0] + self.v[1]) / 2; w = (self.v[1] - self.v[0]) / .17 * .45
            slip = self.slip and self.slip(self.x, v)
            nx = self.x + v * math.cos(self.yaw) * dt
            hit = nx > self.wall[0] or nx < self.wall[1]
            if hit: self.v = [0.0, 0.0] if not turning else self.v; v = 0
            if slip: v = 0
            self.x += v * math.cos(self.yaw) * dt; self.y += v * math.sin(self.yaw) * dt; self.yaw += w * dt
            for i in (0, 1): self.od[i] += self.v[i] * dt
            self.vmax = max(self.vmax, abs(v)); self.maxpwm = max(self.maxpwm, *map(abs, self.pwm))
            if n % 10 == 0:
                q = []
                for i in (0, 1):
                    a = self.v[i] * .05 + self.rem[i]; k = int(a / .00235); self.rem[i] = a - k * .00235; q.append(round(k * .047, 3))
                if not self.mute:
                    os.write(self.m, (json.dumps(dict(T=1001, L=q[0], R=q[1], ax=0, ay=0, az=8500, gx=0, gy=0, gz=round(math.degrees(w) * 15.65 - 15),
                                      odl=round(self.od[0] * 100), odr=round(self.od[1] * 100), v=1200)) + "\n").encode())
                self.tf(); self.trace.append((now, self.x, max(self.pwm, key=abs)))
            if n % 20 == 0: self.scan()

    def tf(self):
        ts = []
        for a, b, p in (("map", "odom", (0, 0, 0)), ("odom", "base_footprint", (self.x, self.y, self.yaw))):
            m = TransformStamped(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id, m.child_frame_id = a, b
            m.transform.translation.x, m.transform.translation.y = float(p[0]), float(p[1])
            m.transform.rotation.z, m.transform.rotation.w = math.sin(p[2] / 2), math.cos(p[2] / 2); ts.append(m)
        self.br.sendTransform(ts)

    def scan(self):                                                              # 네모 방 (−2, −1.2) ~ (4, 1.5)
        m = LaserScan(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = "laser"
        m.angle_min, m.angle_max, m.angle_increment, m.range_min, m.range_max = -math.pi, math.pi, math.radians(1), .05, 12.0
        lx, ly = self.x + .078 * math.cos(self.yaw), self.y + .078 * math.sin(self.yaw); r = []
        for i in range(360):
            a = -math.pi + math.radians(i) + math.pi + self.yaw; c, s = math.cos(a), math.sin(a)
            r.append(min(((4 if c > 0 else -2) - lx) / c if abs(c) > 1e-6 else 99, ((1.5 if s > 0 else -1.2) - ly) / s if abs(s) > 1e-6 else 99))
        m.ranges = r; self.pub.publish(m)


class FakeNav(Node):
    """목표를 보고 그쪽으로 0.08 m/s"""
    def __init__(self, w):
        super().__init__("fake_nav"); self.w = w; self.pub = self.create_publisher(TwistStamped, "cmd_vel", 10); self.goals = 0
        ActionServer(self, NavigateToPose, "navigate_to_pose", self.run, cancel_callback=lambda g: CancelResponse.ACCEPT, callback_group=ReentrantCallbackGroup())

    def run(self, g):
        self.goals += 1; p = g.request.pose.pose.position
        while rclpy.ok() and self.w.alive:
            m = TwistStamped(); dx, dy = p.x - self.w.x, p.y - self.w.y
            if g.is_cancel_requested: self.pub.publish(m); g.canceled(); return NavigateToPose.Result()
            if math.hypot(dx, dy) < .1: self.pub.publish(m); g.succeed(); return NavigateToPose.Result()
            e = M.wrap(math.atan2(dy, dx) - self.w.yaw)
            m.twist.linear.x = .08 if abs(e) < .6 else 0.0; m.twist.angular.z = max(-.35, min(.35, 1.2 * e)); self.pub.publish(m); time.sleep(.05)
        return NavigateToPose.Result()


def play(title, bridge, want, goal=(1.5, 0.0), how="nav2", limit=90, during=None, **kw):
    rclpy.init(); w = World(**kw); nav = FakeNav(w)
    br = subprocess.Popen([bridge, "--ros-args", "-p", f"port:={w.port}", "-p", "drive_mode:=pwm", "-p", "push_cap_turn:=75.0", "-p", "odom_topic:=wheel_odom",
                           "-p", "publish_tf:=false"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    n = Node("tester"); mv = M.Mover(n); logs = []; mv.say = logs.append; res = []
    ex = MultiThreadedExecutor(4); ex.add_node(w); ex.add_node(nav); threading.Thread(target=ex.spin, daemon=True).start()
    e2 = SingleThreadedExecutor(); e2.add_node(n); t0 = time.time(); started = False; note = {}
    while time.time() - t0 < limit and not res:
        e2.spin_once(timeout_sec=.05)
        if not started and time.time() - t0 > 4 and mv.pose() is not None and mv.scan is not None:
            started = True; mv.go(goal, how, done=res.append, stop=M.Stop(tilt=False, icp=False))
        if during and started and during(w, mv, note): break
    ok, info = want(w, mv, res[0] if res else None, note, logs)
    print(f"{'ok  ' if ok else 'FAIL'} {title}: {info} · 끝 x {w.x:.2f} · 최고 속도 {w.vmax:.2f} m/s · 최대 PWM {w.maxpwm:.0f} · {time.time() - t0 - 4:.0f} s")
    if not ok or os.environ.get("V"): print("      " + "\n      ".join(x for x in logs if "go (" not in x))
    w.alive = False; br.terminate(); br.wait(); ex.shutdown(); e2.shutdown(); rclpy.shutdown(); time.sleep(.3)
    return ok


def mat(a, b, **k): return lambda x: dict(FLOOR, **k) if a < x < b else FLOOR


def main():
    bridge, only = sys.argv[1], sys.argv[2:]
    escape.REST_S = 3.0
    def arrived(w, mv, r, n, L): return bool(r and r.ok and w.vmax < .25), f"{r.reason if r else '안 끝남'}, 탈출 {sum('탈출 성공' in x for x in L)}번"
    def backed(w, mv, r, n, L): return bool(r and r.reason == "stuck" and w.x < .35 and mv.bump_pts and w.vmax < .25), f"{r.reason if r else '안 끝남'}, 자리 표시 {len(mv.bump_pts)}점"
    def pinned(w, mv, n):                                                       # 앞뒤로 꽉 낌 → 25 s 뒤 뒤가 열림
        n.setdefault("t", time.time())
        if time.time() - n["t"] > 25: w.wall = (w.wall[0], -9)
        return False
    def kill(w, mv, n):                                                         # 미는 도중 mover 가 죽음 → 바퀴가 서나
        if "t" not in n and mv.esc.active and max(w.pwm) > 45: n["t"] = time.time(); n["x"] = w.x; w.zone = lambda x: FLOOR
        if "t" in n:
            time.sleep(1.5); n["pwm"] = max(map(abs, w.pwm)); n["far"] = w.x - n["x"]; return True
    def mute(w, mv, n):                                                         # 미는 도중 바퀴 보고가 끊김
        if "t" not in n and mv.esc.active and max(w.pwm) > 45: n["t"] = time.time(); w.mute = True
        if "t" in n and time.time() - n["t"] > .8: n["pwm"] = max(map(abs, w.pwm)); return True
    def dead(w, mv, r, n, L): return n.get("pwm") == 0 and n.get("far", 0) < .10, f"PWM {n.get('pwm')} 로 섬, 그동안 {n.get('far', 0) * 100:.1f} cm"
    S = {
        "floor": lambda: play("맨바닥 (괜히 안 울리나)", bridge, lambda w, mv, r, n, L: (bool(r and r.ok and not any("걸림" in x for x in L)), r.reason if r else "안 끝남")),
        "mat": lambda: play("발닦개 → 밀어서 넘기", bridge, arrived, zone=mat(.4, .9, stick=60, drag=22, turn=150)),
        "turn": lambda: play("발닦개 위에서 돌다 걸림", bridge, lambda w, mv, r, n, L: (bool(r and r.reason == "stuck" and w.x > .25 and w.vmax < .25), r.reason if r else "안 끝남"),
                             goal=(0, 0, 1.5), how="turn", zone=mat(-.2, .2, stick=60, drag=10, turn=150)),
        "wall": lambda: play("안 보이는 다리 → 되돌아 나오기", bridge, backed, wall=(.4, -9)),
        "sock": lambda: play("앞으로만 헛도는 양말", bridge, backed, slip=lambda x, v: .4 < x < .6 and v > 0),
        "pinned": lambda: play("앞뒤로 꽉 낌 25 s → 뒤가 열림", bridge, backed, wall=(.02, -.02), during=pinned, limit=150),
        "kill": lambda: play("미는 도중 프로그램이 죽음", bridge, dead, zone=mat(.4, 9, stick=65, drag=22, turn=150), during=kill),
        "mute": lambda: play("미는 도중 바퀴 보고 끊김", bridge, dead, zone=mat(.4, 9, stick=68, drag=22, turn=150), during=mute),
    }
    r = [S[k]() for k in (only or S)]
    print(f"{sum(r)}/{len(r)}"); sys.exit(0 if all(r) else 1)


if __name__ == "__main__":
    main()
