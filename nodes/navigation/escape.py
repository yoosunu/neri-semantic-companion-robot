#!/usr/bin/env python3
"""escape — 걸렸는지 알아채고, 스스로 빠져나오기. (12-29, Jasper 설계)

  알아채기  StuckWatch : 움직이라 했는데 라이다로 보면 안 움직임 (4 s 동안 명령의 15 % 도 못 감)
  나오기    Escape     : 앞으로 곧게 밀기 → 들어온 쪽으로 곧게 빼기 → 조금 돌고 다시 밀기·빼기
                         다 안 되면 힘 상한을 올려 다시 (70 → 85 → 100). 세 바퀴마다 10 s 쉼. 포기는 없음 (Jasper: 사람이 안 구해줘도 되게)

  원인 (양말·발닦개·의자) 은 맞히지 않음. 못 봐서 걸린 거라 다시 봐도 모름 → 밀어 본 결과로 앎:
    바퀴 안 돎 + 제자리 = 힘 부족 → 브리지가 더 올림 (속도 유지, speed_hold.hpp)
    바퀴 돎   + 나아감 = 넘는 중 → 계속
    바퀴 돎   + 제자리 = 헛돎   → 그만, 다음 동작
  성공 = 라이다로 몸길이 이상 나아감 + 힘이 평소로 돌아옴 (아직 뭘 넘거나 밀고 있으면 힘이 높음) + 기울기도 돌아옴
  급발진 막기는 여기 말고 브리지가 함 (0.05 s 마다. 여기는 0.1 s 에 라이다 늦음까지 있어 늦음)

ROS 를 모르는 순수 로직 (시험: tests/escape_sim.py). 바퀴·센서 연결은 mover.py.
"""
import math
from collections import deque

# --- 알아채기
#   12-29 new_1228b 29분에 대 봄: 3 s·25 % 는 24번 (대부분 오탐) → 4 s·15 % + "이만큼 움직였으면 아님" 으로 진짜만 남김
WATCH_S = 4.0                      # s, 이 동안 명령과 실제를 비교
NEED_M, NEED_RAD = 0.16, math.radians(32)   # 이만큼은 가라/돌라 했어야 판정함 (작은 요청·출발 직후는 판정 안 함)
MOVE_RATIO = 0.15                  # 실제 / 명령 이 이 아래면 걸림
FREE_M, FREE_RAD = 0.04, math.radians(10)   # 어느 쪽으로든 이만큼 움직였으면 걸린 게 아님
CMD_FRESH = 0.4                    # s, 명령이 이보다 오래되면 0 으로 침

# --- 나오기
SPEED = 0.08                       # m/s, 밀고 빼는 속도 (평소와 같음. 바뀌는 건 힘)
CAPS = (70.0, 85.0, 100.0)         # PWM 상한, 바퀴(라운드)마다 (모터 최대 255). 바닥에 맞춘 값이 아니라 다침·모터 보호선
REST_S = 10.0                      # s, 세 바퀴마다 쉼
OUT_M = 0.30                       # m, 이만큼 나오면 빠짐 (몸길이 26 cm + 여유)
MAX_M = 0.60                       # m, 이만큼 가도 힘이 안 돌아오면 = 뭔가 끌거나 밀고 있음 → 그만
MOVE_S = 12.0                      # s, 한 번 밀기·빼기 최대
STILL_S, STILL_M = 2.5, 0.015      # 이 동안 이만큼도 못 가면 그만 (힘이 상한까지 오르는 ~1 s 포함)
SLIP_S, SLIP_WHEEL, SLIP_RATIO = 1.5, 0.06, 0.30   # 이 동안 바퀴는 6 cm 넘게 돌았는데 몸은 그 30 % 미만 = 헛돎
FORCE_OK, FORCE_S = 40.0, 0.5      # PWM, s — 양쪽 힘이 이 동안 평균 이 아래 = 평소 (맨바닥 0.08 m/s = 30)
TILT_STOP, TILT_OK = 4.0, 2.0      # °, 밀다가 이만큼 기울면 문턱 → 그만 / 이 아래로 와야 빠진 것
TWIST_RAD, TWIST_S = math.radians(20), 2.5   # 비틀기 한 번

PLAN = ("fwd", "back", "left", "fwd", "back", "right", "fwd", "back")


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class StuckWatch:
    """명령한 만큼 움직이나. feed() 를 0.1 s 마다 → 걸렸으면 이유 글, 아니면 None"""

    def __init__(self):
        self.q = deque()

    def reset(self):
        self.q.clear()

    def feed(self, t, v, w, pose):
        """v, w = 지금 바퀴 명령 (m/s, rad/s), pose = 라이다 위치 (x, y, yaw) (odom)"""
        if pose is None:
            self.reset()
            return None
        if self.q and not 0.0 <= t - self.q[-1][0] < 1.0:      # 시계가 튐·오래 끊김 → 새로
            self.reset()
        go = turn = want_m = want_w = 0.0
        if self.q:
            t0, _, _, _, _, (x0, y0, a0) = self.q[-1]
            dt = t - t0
            c, s = math.cos(a0), math.sin(a0)
            go = (pose[0] - x0) * c + (pose[1] - y0) * s       # 몸 앞 방향으로 간 것만 (옆으로 미끄러진 건 안 침)
            turn = wrap(pose[2] - a0)
            want_m, want_w = v * dt, w * dt
        self.q.append((t, want_m, want_w, go, turn, pose))
        while t - self.q[0][0] > WATCH_S:
            self.q.popleft()
        if t - self.q[0][0] < 0.9 * WATCH_S:
            return None
        rows = list(self.q)[1:]
        wm, ww, gm, gw = (sum(r[k] for r in rows) for k in (1, 2, 3, 4))
        ask_m, ask_w = abs(wm) >= NEED_M, abs(ww) >= NEED_RAD
        if not (ask_m or ask_w):
            return None
        if abs(gm) >= FREE_M or abs(gw) >= FREE_RAD:
            return None
        if ask_m and gm / wm >= MOVE_RATIO or ask_w and gw / ww >= MOVE_RATIO:
            return None                                        # 하나라도 되고 있으면 걸린 게 아님
        return (f"{WATCH_S:.0f} s 동안 명령 {wm * 100:+.0f} cm {math.degrees(ww):+.0f}° → "
                f"실제 {gm * 100:+.1f} cm {math.degrees(gw):+.1f}°")


class Escape:
    """env 가 줘야 하는 것 (mover 가 연결):
      pose() (x, y, yaw) | wheel() 바퀴 거리 m 또는 None | force() 양쪽 중 큰 PWM 또는 None | tilt() ° 또는 None
      front_clear(sign) 그쪽에 보이는 게 없나 (이유 글 = 막힘, None = 비었음)
      push(speed, cap) | twist(sign) | stop() | say(글)"""

    def __init__(self, env):
        self.env = env
        self.active = False

    def start(self, t, back_first=False):
        self.active, self.t0 = True, t
        self.round, self.i = 0, 1 if back_first else 0         # 문턱에 올라탔으면 (기울기) 밀지 않고 빼기부터
        self.no_fwd = back_first
        self.rest_until = None
        self.used = False                                      # 이번 바퀴에서 한 번이라도 움직여 봤나
        self.move = None

    def abort(self):
        if self.active:
            self.active = False
            self.env.stop()

    # ------------------------------------------------------------------
    def tick(self, t):
        """0.1 s 마다. 빠져나왔으면 "fwd" / "back", 아직이면 None"""
        if not self.active:
            return None
        if self.rest_until is not None:
            if t < self.rest_until:
                return None
            self.rest_until = None
        if self.move is None:
            self.begin(t)
            return None
        why = self.twist_tick(t) if self.move["how"] in ("left", "right") else self.push_tick(t)
        if why is None:
            return None
        m, self.move = self.move, None
        self.env.stop()
        self.env.say(f"탈출 {self.round + 1}바퀴 {NAMES[m['how']]}: {why} · {m['gone'] * 100:+.1f} cm · {t - m['t']:.1f} s")
        if why == OUT:
            self.active = False
            return m["how"]
        self.i += 1
        return None

    def begin(self, t):
        if self.i >= len(PLAN):
            self.i, self.round = 0, self.round + 1
            if self.round % len(CAPS) == 0 or not self.used:   # 세 바퀴마다, 또는 앞뒤 다 보이는 것에 막혀 아무것도 못 했으면 쉼
                self.rest_until = t + REST_S
                self.env.say(f"탈출 {self.round}바퀴 돌았는데 아직 → {REST_S:.0f} s 쉬고 다시")
                self.used = False
                return
            self.used = False
        how = PLAN[self.i]
        pose = self.env.pose()
        if pose is None:                                       # 위치를 모르면 재지 못함 → 기다림
            return
        if how in ("fwd", "back"):
            sign = 1 if how == "fwd" else -1
            why = "문턱에 올라탔음" if (how == "fwd" and self.no_fwd) else self.env.front_clear(sign)
            if why:
                self.env.say(f"탈출 {self.round + 1}바퀴 {NAMES[how]} 건너뜀: {why}")
                self.i += 1
                return
            self.used = True
        self.move = {"how": how, "t": t, "from": pose, "gone": 0.0, "last_yaw": pose[2], "yaw": 0.0,
                     "hist": deque([(t, 0.0, self.env.wheel())]), "force": deque()}

    @property
    def cap(self):
        return CAPS[self.round % len(CAPS)]

    def push_tick(self, t):
        m, e = self.move, self.env
        sign = 1 if m["how"] == "fwd" else -1
        pose = e.pose()
        if pose is None:
            return "위치 모름"
        x0, y0, a0 = m["from"]
        m["gone"] = gone = sign * ((pose[0] - x0) * math.cos(a0) + (pose[1] - y0) * math.sin(a0))   # 가라는 쪽으로 간 거리
        blocked = e.front_clear(sign)
        if blocked:
            return blocked
        tilt = e.tilt()
        if sign > 0 and tilt is not None and tilt >= TILT_STOP:
            self.no_fwd = True
            return f"기울기 {tilt:.1f}° = 문턱"
        # 힘이 평소로 돌아왔나
        f = e.force()
        if f is not None:
            m["force"].append((t, f))
        while m["force"] and t - m["force"][0][0] > FORCE_S:
            m["force"].popleft()
        light = not m["force"] or sum(x[1] for x in m["force"]) / len(m["force"]) <= FORCE_OK
        level = tilt is None or tilt < TILT_OK
        if gone >= OUT_M and light and level:
            return OUT
        if gone >= MAX_M:
            if light:
                return OUT                                     # 60 cm 를 평소 힘으로 갔으면 빠진 것 (기울기는 바닥 탓)
            return "멀리 갔는데 힘이 안 돌아옴 (끌거나 미는 중)"
        # 제자리·헛돎
        h = m["hist"]
        wh = e.wheel()
        h.append((t, gone, wh))
        while t - h[0][0] > STILL_S:
            h.popleft()
        old = next((r for r in h if t - r[0] <= SLIP_S), None)
        if t - m["t"] > SLIP_S and old is not None and old[2] is not None and wh is not None:
            dw = abs(wh - old[2])
            if dw >= SLIP_WHEEL and gone - old[1] < SLIP_RATIO * dw:
                return f"헛돎 (바퀴 {dw * 100:.0f} cm, 몸 {(gone - old[1]) * 100:+.1f} cm)"
        if t - m["t"] > STILL_S and gone - h[0][1] < STILL_M:
            return "제자리"
        if t - m["t"] > MOVE_S:
            return "시간 끝"
        e.push(sign * SPEED, self.cap)
        return None

    def twist_tick(self, t):
        m, e = self.move, self.env
        pose = e.pose()
        if pose is None:
            return "위치 모름"
        m["yaw"] += wrap(pose[2] - m["last_yaw"])
        m["last_yaw"] = pose[2]
        if abs(m["yaw"]) >= TWIST_RAD or t - m["t"] > TWIST_S:
            return f"{math.degrees(m['yaw']):+.0f}° 돎"
        e.twist(1 if m["how"] == "left" else -1)
        return None


OUT = "빠져나옴"
NAMES = {"fwd": "앞으로 밀기", "back": "뒤로 빼기", "left": "왼쪽 비틀기", "right": "오른쪽 비틀기"}
