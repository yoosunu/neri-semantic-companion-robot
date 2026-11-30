"""voice — 말소리 방향 판단 (11-27, ROS 없음). voice_node 가 씀, tests/voice_sim.py 로 시험.

  ===== v4 (11-29) — 지금 쓰는 것: WakeSegments + wake_match (SenseVoice 받아쓰기는 voice_node) + MoveCapsule =====
  부름 = "네리야" 라고 받아써진 말소리 덩어리 (자모 비교, ㅐ=ㅔ, 한 글자까지 다름 허용, 앞쪽에서 시작). 방향 = v3 그대로
  v3 SpeechCalls (아무 말이나 0.25 s = 부름) 는 voice_node mode:=any 로 남김

  ===== v3 (11-28 새벽 4 시) — SpeechCalls + MoveCapsule =====
  11-28 beam_test (로봇 켜짐, 고개 고정, 사람 오른쪽 3 번 → 왼쪽, logs/audio/beam_test.{csv,wav}):
    칩 speech 플래그 = 로봇이 켜져 있으면 부름 4 번 중 3 번 놓침, 서보 소리는 '말소리'
    자동 빔 = 기계 소리에 붙잡힌 집중 빔 (26°, 354°, 50 s 내내 안 움직임) 만 고름 → 말하면 엉뚱한 곳
    자유 빔 (AEC_AZIMUTH_VALUES[2]) = 부름마다 정확 (오른쪽 120~121°, 왼쪽 270°) — 마이크만 시험 때 값과 같음
    Silero VAD (음성인식 채널 ch1, 32 ms 조각) = 서보 0.02~0.09, 목소리 0.96~1.00 (5/5). Pi 5: 조각당 0.24 ms (코어 0.8%)
  → 말소리 = Silero (칩 speech 안 씀), 방향 = 말소리 동안의 자유 빔, 고개가 도는 동안 (MoveCapsule) 의 방향만 안 씀
  아래 v1 (Calls) · v2 (HeadCapsule) 은 기록으로 남김 (안 씀)


  XVF3800 (reSpeaker 4-Mic Array, USB 2886:001a).
    speech = DOA_VALUE (resid 20, cmd 18) 의 두 번째 값 (0/1) — 제때 켜짐
    방향   = AEC_AZIMUTH_VALUES (resid 33, cmd 75) 4 번째 = 자동 선택 빔 (라디안 → 0~360°)
    11-28 원값 기록 (logs/audio/mic_raw.csv, 오른쪽 3 번 → 왼쪽 3 번): DOA_VALUE 의 각도는 LED 용으로 2~3 s 늦게 따라감
      (자동 빔이 19.8 s 에 283° (왼쪽) 인데 DOA_VALUE 는 22.1 s 까지 122° (오른쪽)). 처리된 방향 (AUDIO_MGR_SELECTED_AZIMUTHS
      첫 값) 도 같이 늦음. → 11-27 v1 은 말 시작 0.5 s 에 2~3 s 전 방향으로 돌아봄 = "왼쪽에서 불러도 오른쪽을 봄",
      "LED 가 반대쪽", "2 s 는 불러야 불이 들어옴" 전부 이것. 자동 빔은 0.1~0.3 s 에 따라감 (오른쪽 123~126°, 왼쪽 261~295°)
    읽을 때 첫 바이트 = 상태. 0 = 됨, 64 = 아직 (11-28: 확인 안 하고 읽어 두 번에 한 번 깨진 값). 5 ms 쉬고 다시 (voice_node.ctrl)
    11-28 마이크만 시험 (고개·귀 막기 없음, 로봇 기준 1 m): 오른쪽 +85/+84, 왼쪽 −121 (1 번 놓침), 정면 −7/−4/−11, 뒤 +175/+160
      → 잡힌 부름은 전부 맞는 쪽. 왼쪽은 정확한 옆보다 ~30° 뒤로
  11-27 실측 (Jasper, 1 m 안팎, 시험 4 번 — 정밀 측정 아님):
    정면 25~40°, 로봇 오른쪽 109~116°, 뒤 216°, 로봇 왼쪽 246~271° (1 번뿐)
    → 칩은 시계 방향 = 팬 (+ = 오른쪽, /pantilt/cmd) 과 같은 방향. 팬 = 칩 − OFFSET (32°)
    → 오차 오른쪽 ~12°, 뒤 ~4°, 왼쪽 31~54° (1 번뿐, 확인 필요). 목표는 ±30° (돌아보면 어안 화면 안에 들어옴)
    조용해지면 칩은 마지막 각도를 그대로 냄 → speech=1 일 때만 씀
    말 시작 순간 튀는 값 (62°, 324°, 11° …) → 최근 WIN_S 의 중앙값, RUN_N 개 이상이 ±AGREE 안일 때만
    서서 멀리서 말하면 1 바퀴 내내 40° 로 고정 (원인 미확인 — 따로 시험)
  부름 (call) = 최근 WIN_S 안에 speech 가 RUN_N 개 이상이고 그 각도들이 모임. 한 번 알리면 QUIET_S 조용해야 다음
  mute = 고개·바퀴가 움직이는 동안은 자기 소리일 수 있어 안 셈 (언제 mute 인지는 노드가 정함)
  HeadCapsule v2 (11-28 새벽): 명령에 열고, 내 소리 (칩 speech) 가 멈추면 닫음. 실측이 없을 때만 아래 HeadMute
  HeadMute (11-28): 고개가 도는 동안 = /pantilt/cmd (누가 보냈든) 마다 거리 / 속도 + HEAD_MARGIN.
    11-28 실측: 귀를 안 막으니 서보 소리가 6~7 s 마다 '부름' 칩 290~293° (팬 −100°) — 마이크는 차체 오른쪽,
    서보는 가운데라 서보 소리는 늘 왼쪽에서 옴 → 두리번 이동마다 왼쪽을 봄 (반복).
    예전 (11-27): 명령마다 1.5 s → 쳐다보는 중 잔 보정마다 막혀 47~93% 를 못 들음. 지금은 잔 보정 3° = 0.5 s 남짓
"""
OFFSET = 32.0
WIN_S, RUN_N, AGREE = 0.8, 5, 20.0
QUIET_S = 0.6                        # 11-28 실물: speech 플래그가 말 사이 0.5~0.8 s 만 꺼짐 → 1.0 이면 3 번 불러도 1 번 (replay R)


FAST_DPS = 200.0                     # SPD 0 (서보 최고 속도) 일 때 가정 (°/s) — 실측 아님, 넉넉히 느리게
STEPS_PER_DEG = 4096 / 360.0         # ST3215 SPD 단위 (look_brain 과 같음)
HEAD_MARGIN = 0.5                    # 가감속·멈춘 뒤 소리 여유 (s)


class HeadMute:
    """/pantilt/cmd [팬, 틸트, SPD, ACC] 로 '고개가 도는 중' 을 추정. 브리지처럼 팬 −180~180 (안 넘어감), 틸트 −30~90"""
    def __init__(self, fast_dps=FAST_DPS, margin=HEAD_MARGIN):
        self.fast_dps, self.margin = fast_dps, margin
        self.pos = None                 # 마지막 명령 자세 (모르면 None → 반 바퀴로 침)
        self.until = -1e9

    def cmd(self, t, pan, tilt, spd=0.0):
        pan, tilt = max(-180.0, min(180.0, pan)), max(-30.0, min(90.0, tilt))
        dps = spd / STEPS_PER_DEG if spd > 0 else self.fast_dps
        dist = 180.0 if self.pos is None else max(abs(pan - self.pos[0]), abs(tilt - self.pos[1]))
        self.pos = (pan, tilt)
        self.until = max(self.until, t + dist / dps + self.margin)

    def busy(self, t):
        return t < self.until


class MoveCapsule:
    """고개 캡슐 v3 (11-28 새벽 4 시): 방향만 지킴. 말소리 판단은 Silero 가 하니 서보 소리가 부름이 될 일은 없음 —
       남은 위험 = 고개가 도는 동안 자유 빔이 서보 쪽으로 끌림 → 그동안 잰 방향은 안 씀.
       열림  cmd(): 목표가 0.5° 넘게 바뀌면 (크기 상관없이 — 11-28 측정: 잔 보정 3° 도 0.7 s 소리)
             state(): 최근 LAG_S 안에 내 명령이 없는데 실측이 움직임 (손으로 돌림 등)
       닫힘  실측 움직임을 봤으면 STILL_S 동안 멈춤 / 못 봤으면 명령 뒤 LAG_S (실측이 1.2 s 늦게 옴, 작은 보정은 안 보일 수도)
             안전: MAX_OPEN_S"""
    EPS, STILL_S, LAG_S, MAX_OPEN_S, CMD_EPS = 0.3, 0.1, 1.5, 5.0, 0.5

    def __init__(self):
        self.pos = self.goal = None
        self.cmd_t = self.move_t = self.state_t = self.open_t = self.closed_t = -1e9
        self.is_open, self.opened = False, 0

    def _open(self, t):
        if not self.is_open:
            self.is_open, self.open_t = True, t
            self.opened += 1

    def cmd(self, t, pan, tilt):
        pan, tilt = max(-180.0, min(180.0, pan)), max(-30.0, min(90.0, tilt))
        if self.goal is None or max(abs(pan - self.goal[0]), abs(tilt - self.goal[1])) >= self.CMD_EPS:
            self.cmd_t = t
            self._open(t)
        self.goal = (pan, tilt)

    def state(self, t, pan, tilt):
        if self.pos is not None and max(abs(pan - self.pos[0]), abs(tilt - self.pos[1])) > self.EPS:
            self.move_t = t
            if t - self.cmd_t > self.LAG_S + 0.5:
                self._open(t)
        self.pos, self.state_t = (pan, tilt), t
        self.update(t)

    def update(self, t):
        if not self.is_open:
            return
        seen = self.move_t >= self.cmd_t
        if t - self.open_t >= self.MAX_OPEN_S \
                or (seen and t - self.move_t >= self.STILL_S and t - self.cmd_t >= 0.3) \
                or (not seen and t - self.cmd_t >= self.LAG_S):
            self.is_open, self.closed_t = False, t

    def busy(self, t):
        self.update(t)
        return self.is_open

    def alive(self, t):
        return t - self.state_t < 1.0


class SpeechCalls:
    """부름 v3 (11-28 새벽 4 시): Silero 가 '사람 말' 이라고 한 덩어리 하나 = 부름 하나. 방향 = 그 동안의 자유 빔 (고개 캡슐 밖)
       speech(t, p)  32 ms 조각마다 Silero 확률. P_ON 넘으면 말소리, 덩어리는 HANG_S 조용하면 끝
       beam(t, deg, muted)  0.1 s 마다 자유 빔. 말소리 중이고 캡슐 밖일 때만 모음
       check(t)  말소리 MIN_SPEECH_S 넘고 방향 MIN_DIRS 개 넘으면 → (팬, 칩) 한 번. 덩어리가 끝나야 다음
       11-28 '네리야' ≈ 0.5~0.7 s (beam_test), 서보 소리는 Silero 0.09 이하라 덩어리가 안 생김"""
    P_ON, HANG_S, MIN_SPEECH_S, MIN_DIRS, CHUNK_S = 0.5, 0.3, 0.25, 2, 0.032

    def __init__(self, offset=OFFSET):
        self.offset = offset
        self.in_seg, self.fired = False, False
        self.last_speech = self.seg_t0 = -1e9
        self.speech_s, self.dirs = 0.0, []
        self.segs = 0                  # 덩어리 수 (로그)
        self.last = None               # 마지막 부름 정보 (로그)

    def speech(self, t, p):
        if p >= self.P_ON:
            if not self.in_seg:
                self.in_seg, self.fired, self.seg_t0, self.speech_s, self.dirs = True, False, t, 0.0, []
                self.segs += 1
            self.last_speech = t
            self.speech_s += self.CHUNK_S
        elif self.in_seg and t - self.last_speech > self.HANG_S:
            self.in_seg = False

    def beam(self, t, deg, muted=False):
        if self.in_seg and t - self.last_speech <= 0.15 and not muted and deg is not None:
            self.dirs.append(deg)

    def check(self, t):
        if self.in_seg and not self.fired and self.speech_s >= self.MIN_SPEECH_S - 1e-9 and len(self.dirs) >= self.MIN_DIRS:
            self.fired = True
            m = cmed(self.dirs)
            self.last = (round(self.speech_s, 2), len(self.dirs), m)
            return to_pan(m, self.offset), m
        return None


# ===== v4 (11-29): "네리야" — Silero 말소리 덩어리 → SenseVoice 받아쓰기 → 글자 맞추기 =====
# 11-29 측정 (Pi 5, sherpa-onnx SenseVoice int8 2024-07-17, 스레드 2, beam_test.wav):
#   1.1 s 소리 → 86 ms. 언어 auto 로 한국어·영어 예제 거의 완벽 (2025-09-09 판은 광둥어 쪽이라 한국어에 한자가 섞임)
#   '네리야' 5 번 → auto: 내일 이야 / 내야 / 내리야 ×3, ko 고정: 내일이야 / 내리야 ×4 (네·내 는 발음이 같음)
#   서보 소리 (Silero 가 걸러서 원래 안 옴) → '왜?', '아.', 'Oh.', 'W.' 같은 짧은 헛말 → 맞추기를 엄격하게
ASR_LANGS = ("ko", "en")             # 받아쓰기로 받는 언어. auto 결과가 이 밖 (zh, yue, ja) 이면 한국어로 다시 (11-29 Jasper: 중국어 빼기)
#   11-29 실물 (밤, 작은 목소리): auto 가 6 번 다 zh/yue/en — '내啊。' '你莉啊。' 'Hey, 내.' '내려。' → 짧은 말은 언어 판단 단서가 적음
_CHO = "ㄱㄲㄴㄷㄸㄹㅁㅂㅃㅅㅆㅇㅈㅉㅊㅋㅌㅍㅎ"
_JUNG = "ㅏㅐㅑㅒㅓㅔㅕㅖㅗㅘㅙㅚㅛㅜㅝㅞㅟㅠㅡㅢㅣ"
_JONG = ["", "ㄱ", "ㄲ", "ㄳ", "ㄴ", "ㄵ", "ㄶ", "ㄷ", "ㄹ", "ㄺ", "ㄻ", "ㄼ", "ㄽ", "ㄾ", "ㄿ", "ㅀ", "ㅁ", "ㅂ", "ㅄ", "ㅅ", "ㅆ", "ㅇ", "ㅈ", "ㅊ", "ㅋ", "ㅌ", "ㅍ", "ㅎ"]
_SAME = {"ㅐ": "ㅔ", "ㅒ": "ㅖ", "ㅙ": "ㅞ"}     # 발음이 같은 모음 (네=내)


def jamo(text):
    """글자 → 비교용 기호 열 + 각 기호가 몇 번째 음절인지. 한글은 자모 (ㅐ→ㅔ), 영어는 소문자, 나머지는 버림.
       초성 ㅇ 은 소리는 없지만 남김 = 음절 경계 표시 (빼면 '내일이야' 가 '네리야' 와 한 글자 차이가 됨 — 11-29 시험)"""
    out, syl = [], []
    n, latin = 0, False
    for ch in text:
        c = ord(ch)
        if 0xAC00 <= c <= 0xD7A3:
            c -= 0xAC00
            cho, jung, jong = _CHO[c // 588], _JUNG[(c % 588) // 28], _JONG[c % 28]
            for j in [cho, _SAME.get(jung, jung)] + ([jong] if jong else []):
                out.append(j); syl.append(n)
            n += 1
            latin = False
        elif ch.isascii() and ch.isalpha():
            out.append(ch.lower()); syl.append(n)
            latin = True
        else:
            if latin:
                n += 1                   # 영어는 단어 하나 = 한 덩어리 (11-29: 'Hey' 가 3 음절로 세져 '앞쪽' 규칙에 걸림)
            latin = False
    return out, syl


WAKE_WORDS = ("네리야", "헤이 네리", "hey 네리")   # 11-29: '헤이 네리' → 'Hey 내리.' 로 받아써짐 (한·영 섞임도 인정). '네리' 혼자는 '내일' 이 돼서 안 씀


def wake_match(text, words=WAKE_WORDS, max_dist=1, max_start_syl=2):
    """받아쓴 글자에 깨우는 말이 있나. 자모 단위 편집 거리 (어디서 시작해도 됨) ≤ max_dist 이고,
       시작이 앞쪽 max_start_syl 음절 안 ('네리야, 이리 와' 처럼 부르는 말은 앞에 옴). → (맞음, 단어, 거리)"""
    t, syl = jamo(text)
    best = (False, None, 99)
    for w in words:
        p, _ = jamo(w)
        if not p or not t:
            continue
        # 부분 정렬: D[i][j] = p[:i] 를 t 의 어떤 위치에서 시작해 t[:j] 로 끝나게 맞춘 최소 거리, S = 시작 위치
        prev = [0] * (len(t) + 1)
        prev_s = list(range(len(t) + 1))
        for i in range(1, len(p) + 1):
            cur, cur_s = [i] + [0] * len(t), [0] * (len(t) + 1)
            for j in range(1, len(t) + 1):
                cands = [(prev[j - 1] + (p[i - 1] != t[j - 1]), prev_s[j - 1]), (prev[j] + 1, prev_s[j]), (cur[j - 1] + 1, cur_s[j - 1])]
                cur[j], cur_s[j] = min(cands)
            prev, prev_s = cur, cur_s
        for j in range(1, len(t) + 1):
            st = prev_s[j]
            start_syl = syl[st] if st < len(syl) else syl[-1]
            if prev[j] <= max_dist and start_syl < max_start_syl and prev[j] < best[2]:
                best = (True, w, prev[j])
    return best


class WakeSegments:
    """Silero 말소리 덩어리를 모아 받아쓰기로 넘김 (11-29). 덩어리 = P_ON 넘는 조각부터 HANG_S 조용할 때까지 (앞 PRE_S 포함)
       speech(t, p, chunk) → 끝난 덩어리 {"audio", "t0", "t1", "speech_s", "dirs"} 또는 None
       beam(t, deg, muted) → 지금 덩어리의 방향 (고개 캡슐 밖일 때만)
       MIN_SPEECH_S 보다 짧은 덩어리는 버림 (헛소리 방지), MAX_S 넘으면 끊어서 넘김"""
    P_ON, HANG_S, MIN_SPEECH_S, MAX_S, PRE_S, CHUNK_S = 0.5, 0.3, 0.25, 4.0, 0.2, 0.032

    def __init__(self):
        self.pre = []                  # 덩어리 밖일 때 최근 PRE_S 조각들
        self.cur = None
        self.last_speech = -1e9
        self.segs = 0

    def _finish(self, t):
        seg, self.cur = self.cur, None
        if seg["speech_s"] < self.MIN_SPEECH_S - 1e-9:
            return None
        import numpy as _np
        seg["audio"] = _np.concatenate(seg.pop("chunks"))
        seg["t1"] = t
        return seg

    def speech(self, t, p, chunk):
        out = None
        if p >= self.P_ON:
            if self.cur is None:
                self.cur = {"chunks": list(self.pre), "t0": t, "speech_s": 0.0, "dirs": []}
                self.pre = []
                self.segs += 1
            self.last_speech = t
            self.cur["speech_s"] += self.CHUNK_S
        if self.cur is not None:
            self.cur["chunks"].append(chunk)
            if t - self.last_speech > self.HANG_S or t - self.cur["t0"] > self.MAX_S:
                out = self._finish(t)
        else:
            self.pre = (self.pre + [chunk])[-int(self.PRE_S / self.CHUNK_S + 0.5):]
        return out

    def beam(self, t, deg, muted=False):
        if self.cur is not None and t - self.last_speech <= 0.15 and not muted and deg is not None:
            self.cur["dirs"].append(deg)


class HeadCapsule:
    """[11-28 새벽 실패, 기록용 — 안 씀] 칩 speech 는 서보 소리와 사람 목소리를 구분 못 함 → 말하는 동안 캡슐이 안 닫혀 귀가 막힘.
       고개 캡슐 v2 (11-28 새벽, Jasper: '내 소리가 멈출 때 닫혀야'). 고개 명령이 나가면 열고, 내 소리가 멈추면 닫음.
       열려 있는 동안 = 안 들음 (자기 소리). 소리는 칩의 speech 로 판단 — 짐작한 시간·속도 없음.
       11-28 측정 (/tmp/self_noise.py, 고개만 움직이고 사람 조용, 0.1 s 칸, logs/audio/self_noise.csv):
         명령 → 0.3 s 뒤 칩이 서보 소리를 '말소리' 로 판단 시작. 빠른 90° 1.5~1.8 s, 천천히 1.5 s, 잔 보정 3° 도 0.7 s (부름 기준 5 개 넘음)
         실측 각도 (/pantilt/state) 는 실제보다 늦음: 움직임이 1.2 s 에 처음 보이고, 소리가 끝난 뒤 0.3 s 더 '움직임'
         → v1 (2° 넘는 명령만 열고 작은 건 실측 움직임으로 엶) 은 잔 보정 소리를 한 번도 못 막음 (실측이 소리 끝난 뒤에 옴)
         서보 소리 방향은 자세·방향마다 다름 (85, 88, 274, 295, 296°) → 방향으로 고정해 거를 수 없음
       열림  cmd(): 명령 목표가 바뀌면 (브리지가 보내는 0.5° 이상) 크기와 상관없이 엶
             state(): 실측이 움직이는데 최근 LAG_S 안에 내 명령이 없으면 (설명 안 되는 움직임) 엶
       닫힘  sound() 로 칩 speech 를 받음. 아래가 다 맞을 때:
             ① 조용함이 QUIET_S (0.2 s = 2 칸, speech 깜빡임) 이어짐
             ② 이번 캡슐에서 내 소리를 들었거나, 들은 적 없이 NOSOUND_S 지남 (소리 시작이 0.3 s 라 0.6 s 면 '조용한 움직임')
             ③ 실측도 STILL_S 동안 안 움직임 (늦게 오는 실측이 아직 움직인다고 하면 기다림)
             안전: MAX_OPEN_S 넘게 열려 있으면 닫음 (누가 계속 말하면 그 말은 들어야 함)"""
    EPS, STILL_S, QUIET_S, NOSOUND_S, LAG_S, MAX_OPEN_S, CMD_EPS = 0.3, 0.1, 0.2, 0.6, 2.0, 5.0, 0.5

    def __init__(self):
        self.pos = None                 # 마지막 실측 (팬, 틸트)
        self.goal = None                # 마지막 명령
        self.cmd_t = self.move_t = self.state_t = -1e9
        self.open_t = self.closed_t = -1e9
        self.quiet_t = None             # 조용해지기 시작한 시각 (None = 지금 소리 있음)
        self.heard = False              # 이번 캡슐에서 내 소리 들음
        self.dirs = []                  # 이번 캡슐 동안 들린 방향 (로그용)
        self.is_open = False
        self.opened = 0
        self.last = None                # 마지막 캡슐 (열린 시각, 닫힌 시각, 들음, 방향 중앙값) — 로그

    def _open(self, t):
        if not self.is_open:
            self.is_open, self.open_t, self.heard, self.dirs = True, t, False, []
            self.opened += 1

    def _close(self, t):
        self.is_open, self.closed_t = False, t
        d = sorted(self.dirs)
        self.last = (self.open_t, t, self.heard, d[len(d) // 2] if d else None)

    def cmd(self, t, pan, tilt):
        pan, tilt = max(-180.0, min(180.0, pan)), max(-30.0, min(90.0, tilt))
        if self.goal is None or max(abs(pan - self.goal[0]), abs(tilt - self.goal[1])) >= self.CMD_EPS:
            self.cmd_t = t
            self._open(t)                        # 이미 열려 있으면 그대로 (연달은 명령 = 한 캡슐)
        self.goal = (pan, tilt)

    def state(self, t, pan, tilt):
        if self.pos is not None and max(abs(pan - self.pos[0]), abs(tilt - self.pos[1])) > self.EPS:
            self.move_t = t
            if t - self.cmd_t > self.LAG_S:
                self._open(t)                    # 내 명령으로 설명 안 되는 움직임
        self.pos, self.state_t = (pan, tilt), t

    def sound(self, t, speech, chip=None):
        """칩 값 한 번 (0.1 s). 열려 있으면 닫을지 판단"""
        if speech:
            self.quiet_t = None
            if self.is_open:
                self.heard = True
                if chip is not None:
                    self.dirs.append(chip)
        elif self.quiet_t is None:
            self.quiet_t = t
        if not self.is_open:
            return
        if t - self.open_t >= self.MAX_OPEN_S:
            self._close(t)
            return
        quiet = self.quiet_t is not None and t - self.quiet_t >= self.QUIET_S - 1e-9
        done = self.heard or t - self.cmd_t >= self.NOSOUND_S - 1e-9
        still = t - self.move_t >= self.STILL_S - 1e-9
        if quiet and done and still:
            self._close(t)

    def busy(self, t):
        return self.is_open

    def alive(self, t):
        """실측이 오고 있나 (옛 브리지면 False → HeadMute 짐작으로)"""
        return t - self.state_t < 1.0


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def cmed(a):
    """원형 중앙값 (0°/359° 가 붙어 있음)"""
    return min(a, key=lambda c: sum(abs(wrap(v - c)) for v in a))


def to_pan(chip, offset=OFFSET):
    return round(wrap(chip - offset), 1)


class Calls:
    def __init__(self, offset=OFFSET, win_s=WIN_S, run_n=RUN_N, agree=AGREE, quiet_s=QUIET_S):
        self.offset, self.win_s, self.run_n, self.agree, self.quiet_s = offset, win_s, run_n, agree, quiet_s
        self.run = []                  # 최근 말소리 [(t, 칩 각도)]
        self.armed = True              # 다음 부름을 받을 준비
        self.last_speech = -1e9

    def step(self, t, speech, chip, mute=False):
        """10 Hz 한 번. 부름이면 (팬, 칩 중앙값), 아니면 None"""
        if mute:
            return None             # 11-28: 막힌 동안 것만 안 모음. 예전엔 run = [] → '네-리-야' 중간 1° 보정에 앞부분이 지워짐 (연쇄)
        if speech:
            self.last_speech = t
            self.run.append((t, chip))
        elif t - self.last_speech >= self.quiet_s:
            self.armed = True
        self.run = [(tt, c) for tt, c in self.run if t - tt <= self.win_s]
        if not self.armed or len(self.run) < self.run_n:
            return None
        a = [c for _, c in self.run]
        m = cmed(a)
        if sum(abs(wrap(c - m)) <= self.agree for c in a) < self.run_n:
            return None
        self.armed, self.run = False, []
        return to_pan(m, self.offset), m
