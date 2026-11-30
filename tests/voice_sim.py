#!/usr/bin/env python3
"""voice 시뮬레이션 (ROS·마이크 없이). python3 tests/voice_sim.py [--real]
   가짜 [speech, 칩 각도] 를 10 Hz 로 넣고 부름 판단이 규칙대로인지 확인. 값은 11-27 실측 모양을 따름"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "nodes", "perception"))
import voice  # noqa: E402

results = []


def check(name, ok, info=""):
    results.append(bool(ok))
    print(f"{'OK ' if ok else 'XX '} {name} {info}")


def run(seq, mute=lambda t: False, c=None):
    """seq: [(초, speech, 칩)] 구간들 → 10 Hz 로 펼쳐서 넣음. 부름 [(t, 팬, 칩)]"""
    c = c or voice.Calls()
    out, t = [], 0.0
    for dur, sp, chip in seq:
        for _ in range(int(round(dur * 10))):
            r = c.step(t, sp, chip, mute(t))
            if r:
                out.append((round(t, 1), r[0], r[1]))
            t = round(t + 0.1, 6)
    return out


# 1. 변환: 팬 = 칩 − 32 (시계 방향 그대로), 0/360 넘어감
check("1a 정면 32° → 팬 0", voice.to_pan(32) == 0.0)
check("1b 오른쪽 112° → 팬 +80", voice.to_pan(112) == 80.0)
check("1c 뒤 216° → 팬 ±180 근처", abs(abs(voice.to_pan(216)) - 176) < 0.01, voice.to_pan(216))
check("1d 칩 10° → 팬 −22 (0° 넘어감)", voice.to_pan(10) == -22.0)
check("1e 원형 중앙값 [358, 2, 4, 356, 0] → 0 근처", abs(voice.wrap(voice.cmed([358, 2, 4, 356, 0]))) <= 2)

# 2. 조용함 → 부름 없음 (칩은 마지막 값을 계속 냄)
check("2 조용 (speech 0, 칩 127 고정) → 없음", run([(5, 0, 127)]) == [])

# 3. 말 1.5 s → 한 번만
r = run([(2, 0, 127), (1.5, 1, 32), (2, 0, 32)])
check("3 정면에서 1.5 s 말함 → 부름 1 번, 팬 0", len(r) == 1 and r[0][1] == 0.0, r)
check("3b 0.5 s 안에 알림", r and r[0][0] <= 2.0 + 0.5, r)

# 4. 말 시작 순간 튀는 값 (11-27: 62° → 121°) 은 안 따름
r = run([(1, 0, 32), (0.1, 1, 62), (1.5, 1, 121), (1, 0, 121)])
check("4 시작 튐 62° 하나 → 121° 로 (팬 +89)", len(r) == 1 and r[0][1] == 89.0, r)

# 5. 짧은 소리 (0.3 s, 의자 끌기 등) → 없음
check("5 0.3 s 소리 → 없음", run([(1, 0, 0), (0.3, 1, 200), (2, 0, 200)]) == [])

# 6. 계속 말함 → 다시 안 알림, 1 s 조용 뒤 다시 말하면 또
r = run([(6, 1, 112)])
check("6a 6 s 계속 말함 → 1 번", len(r) == 1, r)
r = run([(1.5, 1, 112), (1.2, 0, 112), (1.5, 1, 250)])
check("6b 0.6 s 넘게 조용 → 다음 부름 (다른 방향)", len(r) == 2 and r[1][1] == voice.to_pan(250), r)
r = run([(1.5, 1, 112), (0.4, 0, 112), (1.5, 1, 250)])
check("6c 0.4 s 만 쉼 → 같은 말로 봄 (1 번)", len(r) == 1, r)

# 7. 각도가 안 모임 (반사·여러 소리) → 없음
seq = [(0.1, 1, a) for a in (30, 120, 210, 300, 40, 130, 220, 310, 50, 140, 230, 320)]
check("7 각도가 흩어짐 → 없음", run(seq) == [])

# 8. mute (고개·바퀴 움직임) 중엔 안 셈, 끝난 뒤 말하면 셈
r = run([(2, 1, 112)], mute=lambda t: t < 1.0)
check("8 mute 1 s 동안 무시 → 끝나고 부름", len(r) == 1 and r[0][0] >= 1.0, r)

# 9. 말 사이 짧은 끊김 (speech 가 0.1 s 씩 빠짐) 이어도 부름
seq = []
for _ in range(4):
    seq += [(0.2, 1, 110), (0.1, 0, 110)]
check("9 끊기는 말 '네-리-야' → 부름", len(run(seq)) == 1, run(seq))

# 10. 고개가 도는 동안 (11-28): 명령마다 거리 / 속도 + 0.5 s
h = voice.HeadMute()
h.cmd(0.0, 0.0, 10.0)                                   # 처음 (위치 모름) → 반 바퀴로 침: 0.9 + 0.5
check("10a 처음 명령 → 1.4 s 막음", h.busy(1.3) and not h.busy(1.5))
h.cmd(5.0, 3.0, 10.0)                                   # 잔 보정 3°, 최고 속도 → 0.015 + 0.5
check("10b 잔 보정 3° → 0.5 s 남짓만", h.busy(5.4) and not h.busy(5.6))
h.cmd(10.0, -90.0, 15.0, 60.0 * voice.STEPS_PER_DEG)   # 천천히 93° (60°/s) → 1.55 + 0.5
check("10c 천천히 93° → 2 s 넘게", h.busy(11.9) and not h.busy(12.2))
h.cmd(20.0, 170.0, 10.0)
h.cmd(25.0, -170.0, 10.0)                               # 팬은 −180~180 안 넘음 → 340° 를 실제로 돎 → 1.7 + 0.5
check("10d +170 → −170 은 340° (선 때문에 앞을 지나감)", h.busy(27.1) and not h.busy(27.3))

# 11. 11-28 실물 재현: 두리번 이동 (천천히 60°) 동안 서보 소리 (칩 292°, speech 1) → 부름 아님
h = voice.HeadMute()
h.pos = (-100.0, 15.0)
h.cmd(0.0, -40.0, 15.0, 45.0 * voice.STEPS_PER_DEG)    # 60° / 45°/s = 1.33 + 0.5
r = run([(1.8, 1, 292), (2, 0, 292)], mute=h.busy)
check("11 서보 소리가 고개 도는 동안만 나면 부름 없음", r == [], r)

# 12. 고개 캡슐 v2 (11-28 새벽): 명령에 열고, 내 소리 (칩 speech) 가 멈추면 닫음. 11-28 측정 모양 그대로:
#     명령 → 0.3 s 뒤 소리 시작, 실측 움직임은 1.2 s 에 처음 보이고 소리 끝난 뒤 0.3 s 더
def sim_cap(cap, t0, t1, speech_of_t, pan_of_t, tilt=10.0, cmds=()):
    """0.05 s 마다 실측, 0.1 s 마다 칩. cmds: [(t, 팬)]. 기록 [(t, busy)]"""
    out, t, k, cmds = [], t0, 0, sorted(cmds)
    while t < t1 - 1e-9:
        while k < len(cmds) and cmds[k][0] <= t + 1e-9:
            cap.cmd(t, cmds[k][1], tilt)
            k += 1
        cap.state(t, pan_of_t(t), tilt)
        if abs(round(t * 10) - t * 10) < 1e-6:
            cap.sound(t, speech_of_t(t), 292)
            out.append((round(t, 2), cap.busy(t)))
        t = round(t + 0.05, 6)
    return out

def busy_at(log, t):
    return next(b for tt, b in log if abs(tt - t) < 1e-6)

cap = voice.HeadCapsule()
log = sim_cap(cap, 0.0, 1.0, lambda t: False, lambda t: 0.0)
check("12a 가만히 → 안 막음", not any(b for _, b in log))
# 빠른 90°: 명령 1.0, 소리 1.3~2.8, 실측 2.2~3.0 (늦음)
log = sim_cap(cap, 1.0, 5.0, lambda t: 1.3 <= t < 2.8, lambda t: 0.0 if t < 2.2 else min(90.0, (t - 2.2) * 112.5), cmds=[(1.0, 90.0)])
check("12b 명령 순간 바로 막음 (소리 0.3 s 전부터)", busy_at(log, 1.0) and busy_at(log, 1.2))
check("12c 소리 내는 동안 막음", busy_at(log, 2.5))
check("12d 소리 끝 (2.8) + 조용 0.2 s + 늦은 실측도 멈춤 (3.0+0.1) → 3.1 에 풀림", busy_at(log, 3.0) and not busy_at(log, 3.2), cap.last)
# 잔 보정 3°: 명령 0.5, 소리 0.8~1.4, 실측 1.7~1.9 (소리가 끝난 뒤에야 보임) — v1 이 못 막던 경우
cap = voice.HeadCapsule()
sim_cap(cap, 0.0, 0.5, lambda t: False, lambda t: 0.0)
log = sim_cap(cap, 0.5, 3.0, lambda t: 0.8 <= t < 1.4, lambda t: 0.0 if t < 1.7 else 3.0, cmds=[(0.5, 3.0)])
check("12e 잔 보정 3° 소리 (0.8~1.4) 를 다 막음", all(busy_at(log, x) for x in (0.8, 1.0, 1.3)), log[:12])
check("12f 소리 끝 + 0.2 s 에 풀림, 늦게 온 실측 움직임 (명령 1.2 s 뒤) 으로 다시 안 열림", not busy_at(log, 1.7) and not busy_at(log, 1.9) and cap.opened == 1, (cap.opened, cap.last))
# 소리 없는 움직임 (아주 작은 보정): 0.6 s 기다렸다 닫음
cap = voice.HeadCapsule()
log = sim_cap(cap, 0.0, 2.0, lambda t: False, lambda t: 0.0, cmds=[(0.5, 1.0)])
check("12g 소리 없는 작은 움직임 → 명령 0.6 s 뒤 풀림", busy_at(log, 1.0) and not busy_at(log, 1.2), cap.last)
# 같은 목표 다시 (0.5° 안) → 안 엶 (브리지도 안 보냄)
cap = voice.HeadCapsule()
sim_cap(cap, 0.0, 2.0, lambda t: False, lambda t: 0.0, cmds=[(0.5, 1.0)])
n0 = cap.opened
sim_cap(cap, 2.0, 3.0, lambda t: False, lambda t: 0.0, cmds=[(2.5, 1.2)])
check("12h 같은 목표 (0.5° 안) 다시 → 안 엶", cap.opened == n0)
# 명령 없이 움직임 (사람이 손으로 돌림) → 엶
cap = voice.HeadCapsule()
log = sim_cap(cap, 0.0, 6.0, lambda t: False, lambda t: 0.0 if t < 3.0 else min(30.0, (t - 3.0) * 60))
check("12i 명령 없이 실측 움직임 → 엶, 멈추면 닫음", busy_at(log, 3.3) and not busy_at(log, 4.0), cap.last)
# 엔코더 한 칸 떨림
cap = voice.HeadCapsule()
sim_cap(cap, 0.0, 5.0, lambda t: False, lambda t: 0.0 if int(t * 20) % 2 else 0.176)
check("12j 엔코더 한 칸 (0.176°) 떨림은 움직임 아님", cap.opened == 0, cap.opened)
# 누가 계속 말함 → 5 s 에 닫고 들음
cap = voice.HeadCapsule()
log = sim_cap(cap, 0.0, 7.0, lambda t: t >= 0.8, lambda t: 0.0, cmds=[(0.5, 30.0)])
check("12k 소리가 안 멈춰도 5 s 넘으면 닫음 (사람 말은 들어야)", busy_at(log, 5.0) and not busy_at(log, 5.6), cap.last)
check("12l 실측이 1 s 넘게 안 오면 alive False (→ 짐작으로)", not cap.alive(8.1) and cap.alive(7.5))

# 13. '네-리-야' 중간에 짧은 캡슐 (11-28 Jasper 그림): 앞 3 개 + 뒤 4 개 = 부름. 예전 (run 비움) 은 뒤 4 개뿐 → 없음
r = run([(0.1, 0, 112), (0.3, 1, 112), (0.2, 1, 112), (0.4, 1, 112), (1, 0, 112)], mute=lambda t: 0.4 <= t < 0.6)
check("13a 부르는 중간 0.2 s 캡슐 → 그래도 부름 (앞뒤 합쳐 7 개)", len(r) == 1 and r[0][1] == 80.0, r)
r = run([(0.1, 0, 112), (0.3, 1, 112), (0.2, 1, 292), (0.4, 1, 250), (1, 0, 250)], mute=lambda t: 0.4 <= t < 0.6)
check("13b 캡슐 앞뒤 방향이 다르면 합쳐도 부름 아님", r == [], r)

# 14. v3 부름 (Silero + 자유 빔, 11-28 새벽 4 시)
def run_v3(segs, beam_of_t, muted=lambda t: False, t1=None):
    """segs: [(시작, 끝, p)] Silero 확률 구간 (나머지 0.02). beam_of_t(t) → 자유 빔. 부름 [(t, 팬)]"""
    c, out = voice.SpeechCalls(), []
    t1 = t1 or max(e for _, e, _ in segs) + 1.0
    t, nb = 0.0, 0.0
    while t < t1:
        p = next((pp for a, e, pp in segs if a <= t < e), 0.02)
        c.speech(t, p)
        if t >= nb - 1e-9:
            c.beam(t, beam_of_t(t), muted(t)); nb = round(nb + 0.1, 6)
            r = c.check(t)
            if r:
                out.append((round(t, 2), r[0]))
        t = round(t + 0.032, 6)
    return out
check("14a 서보 소리 (Silero 0.09) 는 아무리 길어도 부름 아님", run_v3([(1.0, 2.5, 0.09)], lambda t: 292) == [])
r = run_v3([(1.0, 1.6, 0.99)], lambda t: 120)
check("14b '네리야' 0.6 s, 자유 빔 120° → 부름 1 번, 팬 +88", len(r) == 1 and r[0][1] == 88.0, r)
r = run_v3([(1.0, 1.6, 0.99), (1.7, 2.3, 0.99)], lambda t: 120)
check("14c 0.1 s 쉬고 이어 말함 = 한 덩어리 → 1 번", len(r) == 1, r)
r = run_v3([(1.0, 1.6, 0.99), (2.5, 3.1, 0.99)], lambda t: 120 if t < 2 else 270)
check("14d 0.3 s 넘게 쉬면 다음 부름 (다른 방향)", len(r) == 2 and r[1][1] == voice.to_pan(270), r)
check("14e 0.1 s 짧은 말소리 → 부름 아님", run_v3([(1.0, 1.1, 0.99)], lambda t: 120) == [])
r = run_v3([(1.0, 1.8, 0.99)], lambda t: 292 if t < 1.4 else 120, muted=lambda t: t < 1.4)
check("14f 고개 도는 동안 (빔이 서보 쪽 292°) 방향은 버리고 멈춘 뒤 방향만", len(r) == 1 and r[0][1] == 88.0, r)

# 15. MoveCapsule (방향만 지키는 캡슐)
mc = voice.MoveCapsule()
mc.cmd(0.0, 3.0, 10.0)
check("15a 잔 보정 명령 → 바로 엶", mc.busy(0.01))
check("15b 실측 움직임 못 봤으면 명령 1.5 s 뒤 닫음 (실측 1.2 s 늦음)", mc.busy(1.4) and not mc.busy(1.6))
mc = voice.MoveCapsule()
mc.state(0.0, 0.0, 10.0)
mc.cmd(1.0, 90.0, 10.0)
busy26 = None
for k in range(1, 50):
    t = round(1.0 + k * 0.05, 6)
    mc.state(t, 0.0 if t < 2.2 else min(90.0, (t - 2.2) * 150), 10.0)   # 실측: 2.2 s 에 보이기 시작, 2.8 s 도착
    if abs(t - 2.6) < 1e-6:
        busy26 = mc.busy(t)
check("15c 큰 이동: 늦은 실측이 움직이는 동안 열려 있고, 멈추고 0.1 s 뒤 닫음", busy26 and 2.85 <= mc.closed_t <= 3.0, (busy26, mc.closed_t))
mc2 = voice.MoveCapsule()
mc2.cmd(0.0, 3.0, 10.0); mc2.cmd(0.5, 3.2, 10.0)
check("15d 0.5° 안 같은 목표 다시 → 새로 안 엶 (1 개)", mc2.opened == 1)

# 16. v4 "네리야" 글자 맞추기 (11-29 Pi 받아쓰기 결과 그대로)
for t, want in [("내리야.", True), ("네리야", True), ("내리아", True), ("내리여", True), ("넬이야", True), ("네리야 이리 와", True),
                ("내일 이야.", False), ("내일이야.", False), ("내야.", False),              # 11-29: '네리야' 를 이렇게도 받아씀 → 놓침 (실제 말이라 인정하면 안 됨)
                ("왜?", False), ("아.", False), ("Oh.", False), ("W.", False), ("R.", False),  # 서보 소리를 억지로 받아쓴 것
                ("그래서 내려야지", False), ("Dadia.", False), ("오늘 날씨 어때", False)]:
    r = voice.wake_match(t)
    check(f"16 '{t}' → {'부름' if want else '아님'}", r[0] == want, r)
for t, want in [("Hey 내리.", True), ("헤이 네리", True), ("Hey, 내리야.", True), ("Hey, Mary.", False), ("Hey 내일.", True),   # 'Hey 내일' 은 실물에 안 나옴 — 한 글자 차이라 인정 (드문 말, '헤이 네리' 잘못 받아쓴 것일 수 있음)
               
                ("내일.", False), ("What time is it.", False), ("Come here.", False), ("일리 와.", False), ("지금 몇이야.", False)]:
    r = voice.wake_match(t)
    check(f"16b '{t}' → {'부름' if want else '아님'}", r[0] == want, r)
check("16x 알려진 오탐: '내려야 돼' (앞에서 시작 + 한 글자 차이) → 부름으로 잡힘 — 로그로 지켜볼 것", voice.wake_match("내려야 돼")[0])

# 17. WakeSegments: 덩어리 모으기
import numpy as _np
ws = voice.WakeSegments()
segs, t = [], 0.0
while t < 3.0:
    p = 0.99 if 1.0 <= t < 1.6 else 0.02
    seg = ws.speech(t, p, _np.zeros(512, _np.float32))
    if abs(round(t * 10) - t * 10) < 0.02:
        ws.beam(t, 120, False)
    if seg:
        segs.append(seg)
    t = round(t + 0.032, 6)
check("17a '네리야' 0.6 s → 덩어리 1 개, 소리 = 앞 0.2 s + 말 + 0.3 s", len(segs) == 1 and 1.0 <= len(segs[0]["audio"]) / 16000 <= 1.3, [len(x["audio"]) / 16000 for x in segs])
check("17b 덩어리 방향 = 그 동안의 자유 빔", segs and segs[0]["dirs"] and all(d == 120 for d in segs[0]["dirs"]), segs and segs[0]["dirs"])
ws = voice.WakeSegments()
got = [ws.speech(k * 0.032, 0.99 if 10 <= k < 13 else 0.02, _np.zeros(512, _np.float32)) for k in range(60)]
check("17c 0.1 s 짧은 소리 → 버림", not any(got))

# R. 실물 기록 다시 돌리기 (11-28 logs/audio/mic_raw.csv, 커밋 안 함 — 없으면 건너뜀). python3 tests/voice_sim.py --real
#    오른쪽(마이크 쪽)에서 3 번 → 조용히 왼쪽으로 → 3 번. 두 번에 한 번은 상태 확인 없이 읽어 깨진 줄 → focused1 이 0 인 줄은 버림
#    남은 줄 (0.2 s 간격) 은 두 번씩 넣어 10 Hz 로 맞춤
if "--real" in sys.argv:
    import ast
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs", "audio", "mic_raw.csv")
    if not os.path.exists(path):
        print("-- R 건너뜀 (기록 없음)")
    else:
        rows = []
        for line in open(path):
            t, doa, vad, rest = line.split(",", 3)
            az = ast.literal_eval(rest.split("],")[0] + "]")
            if az[0] != 0:
                rows.append((float(t), int(doa), int(vad), az[3]))
        def replay(col):
            c, out = voice.Calls(), []
            for t, doa, vad, auto in rows:
                for dt in (0.0, 0.1):
                    r = c.step(t + dt, bool(vad), doa if col == "doa" else auto)
                    if r:
                        out.append((round(t + dt, 1), r[0]))
            return out
        old, new = replay("doa"), replay("auto")
        print("   예전 (DOA_VALUE):", old)
        print("   지금 (자동 빔)   :", new)
        right = [p for t, p in new if 9 <= t <= 18]
        left = [p for t, p in new if 19.0 <= t <= 31]
        check("R1 오른쪽 구간 부름은 전부 오른쪽 (+45~+135)", right and all(45 <= p <= 135 for p in right), right)
        check("R2 왼쪽으로 옮긴 뒤 부름은 전부 왼쪽 (−45~−170)", len(left) >= 3 and all(-170 <= p <= -45 for p in left), left)
        check("R3 오른쪽 2 번 이상 잡힘 (QUIET_S 1.0 이면 1 번)", len(right) >= 2, right)
        o = [p for t, p in old if 19.0 <= t <= 19.5]
        n = [p for t, p in new if 19.0 <= t <= 19.5]
        check("R4 왼쪽 첫 부름 (19.2 s): 예전 값은 오른쪽 +90 (= 11-27 증상), 자동 빔은 왼쪽", o and o[0] > 45 and n and n[0] < -45, (o, n))

    # R5. 11-28 자기 소리 측정 (logs/audio/self_noise.csv: t, 실측 움직임, speech, 방향, 구간) — 사람은 조용, 고개만 움직임
    #     명령 시각은 /tmp/self_noise.py plan 그대로 (시작 2 s 전 천천히 0°, 10 s +90, 13 s −90, 16 s 천천히 0, 21 s 3°, 24 s 숙이기)
    path2 = os.path.join(os.path.dirname(path), "self_noise.csv")
    if not os.path.exists(path2):
        print("-- R5 건너뜀 (self_noise.csv 없음)")
    else:
        sn = [tuple(float(x) if x not in ("None", "") else None for x in l.split(",")) for l in open(path2) if l.strip()]
        plan = [(-2.0, 0.0, 10.0), (10.0, 90.0, 10.0), (13.0, -90.0, 10.0), (16.0, 0.0, 10.0), (21.0, 3.0, 10.0), (24.0, 3.0, -20.0)]
        def replay_self(use_cap):
            cap, c, out, pan, k = voice.HeadCapsule(), voice.Calls(), [], 0.0, 0
            for t, mv, vad, az, seg in sn:
                while k < len(plan) and plan[k][0] <= t:
                    cap.cmd(plan[k][0], plan[k][1], plan[k][2]); k += 1
                if mv:
                    pan += 1.0                   # 기록엔 '움직임' 만 있음 → 실측이 바뀐 걸로
                cap.state(t, pan, 10.0)
                cap.sound(t, vad == 1, az)
                r = c.step(t, vad == 1, int(az) if az is not None else 0, cap.busy(t) if use_cap else False)
                if r:
                    out.append((round(t, 1), r[0]))
            return out
        no, yes = replay_self(False), replay_self(True)
        print("   캡슐 없이 :", no)
        print("   캡슐 v2   :", yes)
        check("R5a 캡슐 없으면 서보 소리가 가짜 부름 (재현)", len(no) >= 3, no)
        check("R5b 캡슐 v2 → 가짜 부름 0 (사람은 조용했음)", yes == [], yes)

    # R6. 11-28 beam_test v3 재현 (logs/audio/beam_test.csv 자유 빔 + beam_test_vad.csv Silero 확률, Pi 와 같은 ONNX)
    #     0~18 s 고개만 (3, 7, 11, 15 s 명령), 36.2/38.4/40.8 s 오른쪽 '네리야', 48.5 s 왼쪽 (50.6 s 는 기록 끝 뒤)
    p_b, p_v = os.path.join(os.path.dirname(path), "beam_test.csv"), os.path.join(os.path.dirname(path), "beam_test_vad.csv")
    if not (os.path.exists(p_b) and os.path.exists(p_v)):
        print("-- R6 건너뜀 (beam_test 기록 없음)")
    else:
        import csv as _csv
        B = [(float(r["t"]), int(r["free"]) if r["free"] not in ("None", "") else None, int(r["auto"]) if r["auto"] not in ("None", "") else None)
             for r in _csv.DictReader(open(p_b))]
        V = [(float(r["t"]), float(r["p"])) for r in _csv.DictReader(open(p_v))]
        def replay_v3(col):
            c, mc, out, i = voice.SpeechCalls(), voice.MoveCapsule(), [], 0
            cmds = [(-3.0, 0), (3.0, 90), (7.0, -90), (11.0, 0), (15.0, 3)]
            k = 0
            for t, free, auto in B:
                while k < len(cmds) and cmds[k][0] <= t:
                    mc.cmd(cmds[k][0], cmds[k][1], 10.0); k += 1
                while i < len(V) and V[i][0] <= t:
                    c.speech(V[i][0], V[i][1]); i += 1
                c.beam(t, free if col == "free" else auto, mc.busy(t))
                r = c.check(t)
                if r:
                    out.append((round(t, 1), r[0]))
            return out
        fr, au = replay_v3("free"), replay_v3("auto")
        print("   v3 자유 빔:", fr)
        print("   (자동 빔이면):", au)
        right = [p for t, p in fr if 35 <= t <= 42]
        left = [p for t, p in fr if 47 <= t <= 50]
        check("R6a 고개만 움직인 0~18 s → 부름 0", not [x for x in fr if x[0] < 18], fr)
        check("R6b 오른쪽 '네리야' 3 번 → 3 번 다 오른쪽 (+60~+120)", len(right) == 3 and all(60 <= p <= 120 for p in right), right)
        check("R6c 왼쪽 → 왼쪽 (−60~−150)", len(left) == 1 and -150 <= left[0] <= -60, left)
        check("R6d 자동 빔이었으면 오른쪽 3 번 중 2 번이 정면 근처 −6° (= 11-28 '말하면 엉뚱한 곳')", sum(abs(p) < 20 for t, p in au if 35 <= t <= 42) >= 2, au)

        # R7. v4: 같은 기록 + 11-29 Pi 받아쓰기 결과 (언어 auto) 를 덩어리 순서대로 끼워 '네리야' 판정까지
        texts = {36.2: "내일 이야.", 38.4: "내야.", 40.8: "내리야.", 48.5: "내리야.", 50.6: "내리야."}
        ws, mc, out, i, k = voice.WakeSegments(), voice.MoveCapsule(), [], 0, 0
        cmds = [(-3.0, 0), (3.0, 90), (7.0, -90), (11.0, 0), (15.0, 3)]
        for t, free, auto in B:
            while k < len(cmds) and cmds[k][0] <= t:
                mc.cmd(cmds[k][0], cmds[k][1], 10.0); k += 1
            while i < len(V) and V[i][0] <= t:
                seg = ws.speech(V[i][0], V[i][1], _np.zeros(512, _np.float32)); i += 1
                if seg:
                    key = min(texts, key=lambda x: abs(x - seg["t0"]))
                    txt = texts[key] if abs(key - seg["t0"]) < 1.0 else "?"
                    if voice.wake_match(txt)[0] and len(seg["dirs"]) >= 2:
                        out.append((round(seg["t0"], 1), txt, voice.to_pan(voice.cmed(seg["dirs"]))))
            ws.beam(t, free, mc.busy(t))
        print("   v4 부름:", out)
        check("R7a 서보 구간 (0~18 s) 부름 0", not [x for x in out if x[0] < 18], out)
        check("R7b '내리야' 로 받아써진 오른쪽 1 번 → 오른쪽, 왼쪽 1 번 → 왼쪽 (기록은 50 s 에서 끝남)",
              any(60 <= p <= 120 for _, _, p in out) and any(-150 <= p <= -60 for _, _, p in out), out)
        check("R7c '내일 이야', '내야' 로 받아써진 2 번은 부름 아님 (놓침 — 정직하게 기록)", not [x for x in out if x[1] in ("내일 이야.", "내야.")], out)

print(f"\n{sum(results)}/{len(results)} 통과")
sys.exit(0 if all(results) else 1)
