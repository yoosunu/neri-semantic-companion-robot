#!/usr/bin/env python3
"""voice_node v4 — 부름 듣기 (11-27 v1 → 11-28 v3 → 11-29 v4 "네리야"). 판단은 voice.py (ROS 없음, tests/voice_sim.py).

  v4 (11-29): 부름 = "네리야" 라고 말한 덩어리. 받아쓰기는 언어 auto → 한국어·영어가 아니면 (zh/yue/ja) 한국어로 고정해 다시 (voice.ASR_LANGS). Silero 덩어리 (voice.WakeSegments) → SenseVoice 받아쓰기 (sherpa-onnx, 따로 도는 스레드)
    → voice.wake_match (자모, ㅐ=ㅔ, 한 글자 차이, 앞쪽) → 맞으면 voice/call (방향 = 그 덩어리 동안의 자유 빔, 캡슐 밖)
    받아쓴 글자는 전부 voice/text (나중에 대화가 받음). mode:=any 면 v3 처럼 아무 말이나 부름
    SenseVoice = sherpa-onnx-sense-voice-zh-en-ja-ko-yue-int8-2024-07-17 (~/models, 228 MB, 언어 auto — 한국어·영어 자동)

  v3 (11-28 beam_test, voice.py 머리말): 칩이 주는 '말소리' 판단·자동 빔은 로봇이 켜져 있으면 못 씀
    (서보 소리 = 말소리, 부름 4 번 중 3 번 놓침, 자동 빔은 기계 쪽에 붙잡힌 26°/354° 만 고름)
    → 말소리 = Silero VAD (칩이 정리한 음성인식 채널을 직접 들음), 방향 = 말소리 동안의 자유 빔 (AEC_AZIMUTH_VALUES[2])
  소리  arecord -D plughw:Array,0 16 kHz 2 채널 → ch1 (ASR) 를 512 샘플 (32 ms) 씩 Silero ONNX (Pi 5: 조각당 0.24 ms, 코어 0.8%)
  칩    USB 2886:001a (pyusb, /etc/udev/rules.d/99-respeaker.rules) 10 Hz — 자유 빔·자동 빔. 첫 바이트 = 상태 (64 = 아직 → 5 ms 뒤 다시)
  입력  pantilt/cmd, pantilt/state (브리지 v8.8 실측) → MoveCapsule: 고개가 도는 동안 잰 방향은 안 씀
        odom          바퀴가 움직이는 중 + mute_wheel s 방향 안 씀 (몸이 돌면 방향 기준이 바뀜)
  출력  voice/call    String JSON {"pan", "chip", "speech_s"}  부를 때마다. 팬 + = 오른쪽 (/pantilt/cmd 와 같음)
        voice/state   String JSON {"p", "free", "auto", "mute"}  10 Hz (p = 최근 0.1 s Silero 최대)
        voice/text    String JSON {"text", "lang", "wake", "dist", "ms", "dur", "pan"}  받아쓴 덩어리마다 (v4)
  파라미터  offset (32.0), model (~/silero_vad.onnx), device (plughw:Array,0), mute_wheel (0.5),
            mode (wake | any), asr_model (~/models/sherpa-onnx-sense-voice-…-2024-07-17), wake_words (voice.WAKE_WORDS: 네리야, 헤이 네리, hey 네리 — 쉼표로 여러 개), asr_threads (2)
  로그  CALL 팬 …° (칩 …°, 말소리 … s, 방향 … 개) / VOICE 10 s 마다: 말소리 덩어리 수, 부름 수, 방향 안 씀 %, Silero ms, 칩 못 읽음
  실행  Silero 는 onnxruntime 필요 → ~/yolo_venv/bin/python (run/look_test.sh)
"""
import json
import math
import queue
import os
import struct
import subprocess
import sys
import threading
import time

import numpy as np
import onnxruntime as ort
import rclpy
import usb.core
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray, String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import voice  # noqa: E402

VID, PID = 0x2886, 0x001A
CHUNK = 512                      # 32 ms @ 16 kHz (Silero 학습 단위)


class Silero:
    """Silero VAD ONNX (v5/6: input = 앞 64 샘플 + 512, state [2,1,128])"""
    def __init__(self, path):
        o = ort.SessionOptions()
        o.intra_op_num_threads = o.inter_op_num_threads = 1
        self.s = ort.InferenceSession(path, o, providers=["CPUExecutionProvider"])
        self.state = np.zeros((2, 1, 128), np.float32)
        self.ctx = np.zeros((1, 64), np.float32)
        self.sr = np.array(16000, np.int64)

    def __call__(self, chunk):
        c = chunk[None, :]
        out, self.state = self.s.run(None, {"input": np.concatenate([self.ctx, c], 1), "state": self.state, "sr": self.sr})
        self.ctx = c[:, -64:]
        return float(out[0][0])


class VoiceNode(Node):
    def __init__(self):
        super().__init__("voice")
        p = self.declare_parameter
        self.offset = float(p("offset", voice.OFFSET).value)
        self.mute_wheel = float(p("mute_wheel", 0.5).value)
        model = os.path.expanduser(p("model", "~/silero_vad.onnx").value)
        self.device = p("device", "plughw:Array,0").value
        self.vad = Silero(model)
        self.mode = p("mode", "wake").value
        self.wake_words = tuple(w.strip() for w in p("wake_words", ",".join(voice.WAKE_WORDS)).value.split(",") if w.strip())
        self.calls = voice.SpeechCalls(offset=self.offset)
        self.wseg = voice.WakeSegments()
        self.q = queue.Queue(maxsize=8)
        self.asr = None
        if self.mode == "wake":
            import sherpa_onnx
            d = os.path.expanduser(p("asr_model", "~/models/sherpa-onnx-sense-voice-zh-en-ja-ko-yue-int8-2024-07-17").value)
            t0 = time.time()
            th = int(p("asr_threads", 2).value)
            mk = lambda lang: sherpa_onnx.OfflineRecognizer.from_sense_voice(model=f"{d}/model.int8.onnx", tokens=f"{d}/tokens.txt",
                                                                             num_threads=th, use_itn=True, language=lang)
            self.asr = mk("auto")
            self.asr_ko = mk("ko")       # 11-29: 짧은 '네리야' 를 auto 가 zh/yue 로 판단 (내啊, 你莉啊) → 그러면 한국어로 다시
            self.get_logger().info(f"SenseVoice 읽음 ({time.time() - t0:.1f} s), 깨우는 말 {self.wake_words}")
            threading.Thread(target=self.transcribe, daemon=True).start()
        self.cap = voice.MoveCapsule()
        self.lock = threading.Lock()
        self.p_recent = 0.0
        self.dev, self.find_t, self.wheel_t = None, 0.0, -1e9
        self.n = {"tick": 0, "mute": 0, "call": 0, "bad": 0, "vad_ms": 0.0, "vad_n": 0, "segs0": 0}
        self.log_t = time.time()
        self.create_subscription(Float32MultiArray, "pantilt/cmd", self.on_head, 10)
        self.create_subscription(Float32MultiArray, "pantilt/state", self.on_head_state, 20)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.pub_call = self.create_publisher(String, "voice/call", 10)
        self.pub_state = self.create_publisher(String, "voice/state", 10)
        self.pub_text = self.create_publisher(String, "voice/text", 10)
        self.create_timer(0.1, self.tick)
        threading.Thread(target=self.listen, daemon=True).start()
        self.get_logger().info(f"VOICE v4 준비 (mode {self.mode}): Silero + {'SenseVoice ' if self.asr else ''}자유 빔, 정면 = 칩 {self.offset:.0f}°")

    # ---------- 소리 (따로 도는 스레드) ----------
    def listen(self):
        while rclpy.ok():
            cmd = ["arecord", "-q", "-D", self.device, "-f", "S16_LE", "-r", "16000", "-c", "2", "-t", "raw"]
            try:
                pr = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
            except OSError as e:
                self.get_logger().warn(f"arecord 실패: {e} — 2 s 뒤 다시")
                time.sleep(2.0)
                continue
            self.get_logger().info("소리 듣기 시작 (arecord)")
            need = CHUNK * 4                                    # 2 채널 × 2 바이트
            buf = b""
            while rclpy.ok():
                d = pr.stdout.read(need - len(buf))
                if not d:
                    break
                buf += d
                if len(buf) < need:
                    continue
                x = np.frombuffer(buf, dtype=np.int16).reshape(-1, 2)[:, 1].astype(np.float32) / 32768.0
                buf = b""
                t0 = time.time()
                prob = self.vad(x)
                with self.lock:
                    self.n["vad_ms"] += (time.time() - t0) * 1000
                    self.n["vad_n"] += 1
                    now = time.time()
                    self.calls.speech(now, prob)
                    seg = self.wseg.speech(now, prob, x) if self.asr else None
                    self.p_recent = max(self.p_recent, prob)
                if seg is not None:
                    try:
                        self.q.put_nowait(seg)
                    except queue.Full:
                        self.get_logger().warn("받아쓰기 밀림 — 덩어리 버림")
            pr.kill()
            self.get_logger().warn("arecord 끊김 — 2 s 뒤 다시")
            time.sleep(2.0)

    # ---------- 받아쓰기 (따로 도는 스레드, v4) ----------
    def transcribe(self):
        while rclpy.ok():
            seg = self.q.get()
            t0 = time.time()
            text, lang = self.decode(self.asr, seg["audio"])
            redo = lang not in voice.ASR_LANGS
            if redo:                                              # 중국어·광둥어·일본어 → 한국어로 고정해서 한 번 더
                first = f"{text} [{lang}]"
                text, lang = self.decode(self.asr_ko, seg["audio"])
            ms = (time.time() - t0) * 1000
            ok, word, dist = voice.wake_match(text, self.wake_words)
            dirs = seg["dirs"]
            pan = chip = None
            if ok and len(dirs) >= voice.SpeechCalls.MIN_DIRS:
                chip = voice.cmed(dirs)
                pan = voice.to_pan(chip, self.offset)
            self.pub_text.publish(String(data=json.dumps({"text": text, "lang": lang, "wake": ok, "dist": dist if ok else None,
                                                          "ms": round(ms), "dur": round(len(seg["audio"]) / 16000, 2), "pan": pan},
                                                         ensure_ascii=False)))
            if ok and pan is not None:
                self.n["call"] += 1
                self.pub_call.publish(String(data=json.dumps({"pan": pan, "chip": chip, "speech_s": round(seg["speech_s"], 2), "text": text},
                                                             ensure_ascii=False)))
                self.get_logger().info(f"WAKE '{text}' [{lang}] → 팬 {pan:+.0f}° (칩 {chip}°, 방향 {len(dirs)} 개, 받아쓰기 {ms:.0f} ms)")
            elif ok:
                self.get_logger().info(f"WAKE '{text}' [{lang}] 인데 방향 없음 (고개 도는 중이었음) → 안 돌아봄")
            else:
                self.get_logger().info(f"TEXT '{text}' [{lang}] ({len(seg['audio']) / 16000:.1f} s, {ms:.0f} ms)"
                                       + (f" ← 처음 '{first}' 를 한국어로 다시" if redo else ""))
            if ok and redo:
                self.get_logger().info(f"   (처음 '{first}' 를 한국어로 다시 받아써서 맞음)")

    def decode(self, rec, audio):
        s = rec.create_stream()
        s.accept_waveform(16000, audio)
        rec.decode_stream(s)
        return s.result.text, s.result.lang.strip("<|>")

    # ---------- 칩 ----------
    def ctrl(self, res, cmd, n):
        for _ in range(20):
            r = self.dev.ctrl_transfer(0xC0, 0, 0x80 | cmd, res, n + 1, 200).tobytes()
            if r[0] == 0:
                return r[1:n + 1]
            time.sleep(0.005)
        return None

    def beams(self):
        """(자유 빔, 자동 빔) 0~359 또는 None"""
        now = time.time()
        if self.dev is None:
            if now - self.find_t < 2.0:
                return None
            self.find_t = now
            self.dev = usb.core.find(idVendor=VID, idProduct=PID)
            if self.dev is None:
                self.get_logger().warn("마이크 (2886:001a) 못 찾음 — 2 s 뒤 다시")
                return None
        try:
            b = self.ctrl(33, 75, 16)
            if b is None:
                self.n["bad"] += 1
                return None
            az = struct.unpack('<4f', b)
            f = lambda r: None if math.isnan(r) else round(math.degrees(r)) % 360
            return f(az[2]), f(az[3])
        except (usb.core.USBError, struct.error) as e:
            self.get_logger().warn(f"마이크 읽기 실패: {e} — 다시 찾음")
            self.dev = None
            return None

    # ---------- 고개·바퀴 ----------
    def on_head(self, m):
        d = list(m.data)
        if len(d) >= 2:
            self.cap.cmd(time.time(), d[0], d[1])

    def on_head_state(self, m):
        d = list(m.data)
        if len(d) >= 2:
            self.cap.state(time.time(), d[0], d[1])

    def on_odom(self, m):
        if abs(m.twist.twist.linear.x) > 0.02 or abs(m.twist.twist.angular.z) > 0.05:
            self.wheel_t = time.time()

    # ---------- 0.1 s ----------
    def tick(self):
        bm = self.beams()
        now = time.time()
        mute = self.cap.busy(now) or now - self.wheel_t < self.mute_wheel
        self.n["tick"] += 1
        self.n["mute"] += mute
        free, auto = bm if bm else (None, None)
        with self.lock:
            self.calls.beam(now, free, mute)
            self.wseg.beam(now, free, mute)
            c = self.calls.check(now) if self.mode == "any" else None
            p_recent, self.p_recent = self.p_recent, 0.0
        if c:
            pan, chip = c
            self.n["call"] += 1
            sp, nd, _ = self.calls.last
            self.pub_call.publish(String(data=json.dumps({"pan": pan, "chip": chip, "speech_s": sp})))
            self.get_logger().info(f"CALL 팬 {pan:+.0f}° (칩 {chip}°, 말소리 {sp:.2f} s, 방향 {nd} 개)")
        self.pub_state.publish(String(data=json.dumps({"p": round(p_recent, 2), "free": free, "auto": auto, "mute": mute})))
        if now - self.log_t >= 10.0:
            k = max(1, self.n["tick"])
            ms = self.n["vad_ms"] / max(1, self.n["vad_n"])
            self.get_logger().info(f"VOICE 10 s: 말소리 덩어리 {self.calls.segs - self.n['segs0']}, 부름 {self.n['call']}, "
                                   f"방향 안 씀 {self.n['mute'] / k:.0%}, Silero {ms:.2f} ms × {self.n['vad_n']}, 칩 못 읽음 {self.n['bad']}")
            self.n = {"tick": 0, "mute": 0, "call": 0, "bad": 0, "vad_ms": 0.0, "vad_n": 0, "segs0": self.calls.segs}
            self.log_t = now


def main():
    rclpy.init()
    rclpy.spin(VoiceNode())


if __name__ == "__main__":
    main()
