#!/usr/bin/env python3
"""멈춤·취소·벌점 규칙 시험 (2027-01-02, 외부 리뷰가 짚은 것 중 다섯). 로봇·Nav2 없이, 진짜 mover·step·브리지로.
  python3 tests/mover_rules.py <브리지 실행 파일>      (VM: ~/scr_ws/install/scr_ugv02/lib/scr_ugv02/ugv02_bridge)
  NODES=<폴더> 를 주면 그 코드로 (고치기 전과 비교할 때)"""
import json, math, os, pty, subprocess, sys, threading, time, tty, types
from pathlib import Path
os.environ.setdefault("ROS_DOMAIN_ID", "78"); os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
N = Path(os.environ.get("NODES", Path(__file__).resolve().parents[1] / "nodes"))
sys.path[:0] = [str(N / "navigation"), str(N / "system")]
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
import mover as M, nbv, step as S  # noqa: E402

P, NS = M.Pose2D, types.SimpleNamespace
bad = []


def check(name, ok, info=""):
    print(("ok   " if ok else "FAIL ") + name + (f" — {info}" if info else "")); bad.extend([] if ok else [name])


class Later:                                     # 나중에 답이 오는 약속
    def add_done_callback(s, c): s.cb = c
    def answer(s, v): s.result = lambda: v; s.cb(s)


class Goal:                                      # Nav2 가 준 목표 손잡이
    def __init__(s, accepted=True): s.accepted, s.cancels, s.res = accepted, 0, Later()
    def cancel_goal_async(s): s.cancels += 1
    def get_result_async(s): return s.res


def new_mover():
    n = Node("rules"); mv = M.Mover(n); mv.say = lambda t: None
    mv.pose = lambda: P(0., 0., 0.); mv.odom_pose = lambda: (0., 0., 0.); mv.sent = []
    def send(g, feedback_callback=None): f = Later(); mv.sent.append(f); return f
    mv.nav = NS(wait_for_server=lambda timeout_sec: True, send_goal_async=send); mv.cmds = []
    mv.cmd_pub = NS(publish=lambda m: mv.cmds.append((m.twist.linear.x, m.twist.angular.z)))
    return mv


def nav_cancel():
    mv, res = new_mover(), []; mv.go((1., 0.), "nav2", M.Stop(icp=False), res.append)
    mv.cancel("canceled"); g = Goal(); mv.sent[0].answer(g)
    check("수락 전에 취소한 Nav2 목표: 수락되는 순간 취소", g.cancels >= 1, f"취소 {g.cancels}번")
    if not res: g.res.answer(NS(status=5))
    check("  그리고 한 번만, canceled 로 끝남", [r.reason for r in res] == ["canceled"] and not mv.busy, str([r.reason for r in res]))
    mv, res = new_mover(), []; mv.go((1., 0.), "nav2", M.Stop(icp=False), res.append); mv.finish_now("timeout", -1.)
    g = Goal(); mv.sent[0].answer(g); check("이미 끝난 이동의 목표가 늦게 수락됨 → 취소", g.cancels == 1, f"취소 {g.cancels}번")
    mv, res = new_mover(), []; mv.go((1., 0.), "nav2", M.Stop(icp=False), res.append); mv.cancel("nav2_stuck"); mv.sent[0].answer(Goal(False))
    check("취소 기다리는데 Nav2 가 거절 → 끝남", [r.reason for r in res] == ["nav2_stuck"], str([r.reason for r in res]))


def chain():
    st = object.__new__(S.Stepper); g = []; st.say = lambda t: None
    for why, want in (("canceled", 0), ("stuck", 0), ("arrived", 1), ("blocked_tof", 1)):
        g.clear(); st.job = {"r": NS(chosen={"x": 1., "y": 0., "yaw": 0.}, approach=None), "line": 0.}
        st.mover = NS(go=lambda *a, **k: g.append(a[1])); st.arrived = lambda: None
        st.on_line_turned(M.Result(False, why, P(0, 0, 0), "turn"))
        check(f"돌기가 {why} 로 끝나면 직진 {'안 함' if not want else '이어 감'}", g.count("straight") == want, str(g))
    mv, res = new_mover(), []
    mv.go((0., 0., 1.), "turn", M.Stop(icp=False), lambda r: mv.go((1., 0.), "straight", M.Stop(icp=False), res.append))
    mv.cancel("canceled"); mv.cmds.clear()
    for _ in range(5): mv.tick()
    check("사람이 멈춘 뒤: 이어 부른 이동도 바퀴 안 굴림", not mv.busy and not any(v or w for v, w in mv.cmds), f"명령 {[c for c in mv.cmds if any(c)][:2]}")


def shared():
    S.NEAR_STOP.icp = True; mv = new_mover(); mv.go((1., 0., 0.), "straight", S.NEAR_STOP)
    mv.job.pre_since = mv.clock() - 3; mv.tick()
    check("스캔이 한 번 늦어도 다음 이동의 ICP 확인은 켜져 있음", S.NEAR_STOP.icp is True, f"공용 설정 icp = {S.NEAR_STOP.icp}")


def tries():
    st = object.__new__(S.Stepper); st.say = lambda t: None; st.tries = nbv.Tries(); ev = {}
    def fail(n, d):                              # step 이 하는 그대로: 목표 자리 + 멈춘 자리
        st.n = n
        try: st.tries.record(0., 0., False, "no_path", False, event=n)
        except TypeError: st.tries.record(0., 0., False, "no_path", False)
        st.mark_stuck(M.Result(False, "no_path", P(0, 0), "nav2", end=P(d, 0., 0.)))
    fail(1, .14); c1 = st.tries.chance(0, 0); fail(2, .14); c2 = st.tries.chance(0, 0)
    check("한 번 못 가면 확률 1/2, 두 번이면 포기", (c1, c2) == (.5, 0.), f"{c1} → {c2}")
    st.tries = nbv.Tries(); fail(1, .40); check("멈춘 자리가 떨어져 있어도 그 사이는 한 번으로", st.tries.chance(.2, 0) == .5, f"{st.tries.chance(.2, 0)}")
    t = nbv.Tries(); t.record(0, 0, False); t.record(0, 0, True); check("성공이 섞이면 예전 그대로", abs(t.chance(0, 0) - 2 / 3) < 1e-9)


def tap(bridge):
    m, s = pty.openpty(); tty.setraw(m); tty.setraw(s); out = []
    def rd():
        b = b""
        while True:
            try: b += os.read(m, 999)
            except OSError: return
            *ls, b = b.split(b"\n")
            for l in ls:
                try: d = json.loads(l)
                except ValueError: continue
                if d.get("T") == 11: out.append((time.time(), d["L"], d["R"]))
    threading.Thread(target=rd, daemon=True).start()
    br = subprocess.Popen([bridge, "--ros-args", "-p", f"port:={os.ttyname(s)}", "-p", "drive_mode:=pwm"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    n = Node("tap"); pub = n.create_publisher(TwistStamped, "cmd_vel", 10); t = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t < 8: time.sleep(.05)
    def send(x, k):
        for _ in range(k):
            q = TwistStamped(); q.twist.linear.x = x; pub.publish(q); time.sleep(.05)
    worst, moved = 0, 0
    for k in range(6, 15):                       # 톡톡 주기의 어느 순간에 멈춰도
        a = time.time(); send(.04, k); t0 = time.time(); send(0., 16)
        moved += sum(1 for x in out if a < x[0] < t0 and x[1]); worst = max(worst, sum(1 for x in out if x[0] > t0 + .12 and (x[1] or x[2])))
    check("느리게 가다 정지 → 바퀴 바로 0", worst == 0 and moved > 0, f"정지 뒤 밀린 시간 최대 {worst * .05:.2f} s")
    w0 = time.time(); [send(x, 1) for x in (.02, .03) * 20]; push = sum(1 for x in out if x[0] > w0 and x[1])
    check("느린 요청은 예전처럼 톡톡 움직임", push > 5, f"민 횟수 {push}"); br.terminate(); br.wait()


rclpy.init(); M.COAST_FILE = Path("/tmp/none.json")
for f in (nav_cancel, chain, shared, tries): f()
if len(sys.argv) > 1: tap(sys.argv[1])
print(f"\n{'전부 통과' if not bad else f'{len(bad)}개 실패'}"); os._exit(bool(bad))
