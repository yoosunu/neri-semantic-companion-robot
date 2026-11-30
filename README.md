# NERI — Semantic Companion Robot

**N**ear **Y**ou, **R**emembering **I**nteractions — 사람 곁에서 상호작용을 기억하는 실내 동반 로봇을 지향합니다.

집 안을 스스로 돌아다니며 지도를 만들고, 가구·바닥 위 물체·사람을 알아보고 반응하는 ROS 2 바퀴형 로봇입니다.
Raspberry Pi 5 한 대(GPU 없음)에서 주행과 인식을 함께 돌리며, 인터넷 없이 동작합니다.

> 개인 졸업 프로젝트 · 2026.10~ 진행 중 · ROS 2 Jazzy / Ubuntu 24.04

![NERI 시스템 구조](docs/images/neri-architecture.png)

## 주요 기능

### 멀티 센서 SLAM 통합
- LiDAR와 Odometry(거리는 바퀴, 회전은 자이로)로 집 안 지도 작성과 위치 추정
- Vision·ToF로 바닥 위험과 물체를, LiDAR로 가구 다리를 잡아 장애물 층(costmap layer)으로 겹침. 가구가 옮겨지면 감지해 지도 갱신
- Whisker(IMU)로 LiDAR가 보지 못하는 접촉·끼임을 감지하고, 닿은 자리를 지도에 기록

### 실제 하드웨어에서 안정적인 주행
- UGV02와 직접 통신하는 C++ 브리지 — 바퀴, IMU, 팬틸트, 안전 정지
- 집 안에 맞춘 조용하고 정확한 저속 주행(PWM 직접 구동 "Crawl")
- 상황에 따라 주행 제어권 전환(Nav2 / Crawl / Whisker escape), 끼이면 스스로 탈출

### 경량화 · 최적화
- GPU 없이 Pi 5 CPU 하나로 주행과 인식을 함께 실행
- 비전은 필요할 때만 — 모드별로 인식 빈도를 조절하고, 무거운 모델은 '힐끗 볼 때'만 실행
- 호출어 — 가벼운 음성 감지(VAD)가 항상 듣고, 말이 끝났을 때만 로컬에서 받아쓰기

### 사람 인식과 반응
- 얼굴 검출·트래킹, 주인 인식, 얼굴과 몸을 한 사람으로 묶기
- 시선·고개 동작, 상태 머신(졸기·잠들기·깨우기), 부르는 방향 바라보기

## 문제 해결 기록

| 현상 | 원인 | 결과 | 문서 |
|---|---|---|---|
| 지도에서 같은 벽이 여러 겹으로 그려짐 | 스키드 스티어 회전 시 바퀴 미끄러짐 → 바퀴 기반 회전을 2.3~2.7배로 과대 추정 | 회전은 자이로·거리는 바퀴로 분리, 회전 오차 +135% → ±2% | [odom](docs/calibration/odom-2026-10-31.md) |
| 저속에서 가다 서다 덜컹거림 | 펌웨어 속도 PID가 저속에서 불안정 | PWM 직접 구동 모드 추가, 약 0.08 m/s 진동 지표 441 → 92 | [lowspeed](docs/calibration/lowspeed-2026-11-03.md) |
| 브리지가 죽었는데 로봇이 계속 달림 | 펌웨어 안전 타이머가 사용하던 명령(T:13)에서 갱신되지 않음 | 명령 형식 전환 + 타이머 설정, 크래시·멈춤 시 0.65 s 만에 스스로 정지 | [004](docs/debugging/004-robot-kept-moving-after-bridge-died.md) |
| 실물 Nav2 주행이 섰다 가기를 반복 | LiDAR 스캔이 안전 감시 허용 시간(0.2 s)보다 늘 늦게 도착 | 허용 시간 조정, 같은 목표에서 불필요한 정지 7 → 0회 | [003](docs/debugging/003-nav2-stop-go-jerk.md) |
| 시뮬레이션 지도가 0.9 m 사각형으로만 생김 | VM 렌더러에서 LiDAR 맨 위 행 깊이를 못 읽음 | 가설 8개를 하나씩 판정, 유효 빔 0 → 327/360 | [001](docs/debugging/001-slam-map-quality.md) |

측정 조건(반복 횟수, 바퀴를 띄운 시험 여부 등)은 각 문서에 적어 두었습니다. 전체 목록: [docs/debugging](docs/debugging/README.md), [docs/calibration](docs/calibration/).

## 하드웨어

| 부품 | 역할 |
|---|---|
| Raspberry Pi 5 (8 GB) | 메인 컴퓨터 — Ubuntu 24.04, ROS 2 Jazzy |
| Waveshare UGV02 (ESP32) | 6륜 스키드 스티어 차체 · 모터 · 엔코더 · IMU · 팬틸트 |
| RPLIDAR C1 | 2D 360° LiDAR |
| OV5647 160° 카메라 + 팬틸트 머리 | 얼굴·사물·바닥 인식, 시선 |
| VL53L5CX ToF | 근거리 깊이 |
| XVF3800 마이크 어레이 | 소리 방향 · 호출어 |

## 소프트웨어

ROS 2 Jazzy · SLAM Toolbox · Nav2(MPPI) · C++ / Python · OpenCV(YuNet, SFace) · YOLO26 / YOLOE(ONNX) · Silero VAD · sherpa-onnx · Gazebo Harmonic(초기 시뮬레이션)

## 폴더 구조

```text
nodes/      로봇에서 실제로 도는 코드 (perception · navigation · behavior · system) — nodes/README.md
src/        ROS 2 패키지: C++ UGV02 브리지, 메시지, bringup launch, URDF
run/        Pi에서 켜기·끄기 (run_explore.sh, look_test.sh, stop_all.sh …)
setup/      Pi·카메라·YOLO·워크스페이스 설치
config/     Nav2 · SLAM 설정, RViz
tests/      노드 판단 로직 시뮬레이션 (ROS 없이 실행)
tools/      실험·측정 도구 (lab · bench · mac)
docs/       설계, 보정, 디버깅 기록
sim/        초기 Gazebo 시뮬레이션 (참고용)
```

## 실행 (Pi)

```bash
bash setup/setup_pi.sh            # 최초 1회: 의존성
bash setup/setup_workspace.sh     # colcon 워크스페이스 빌드
bash run/run_explore.sh           # 자율 탐색 + 지도 작성
bash run/stop_all.sh              # 전부 끄기
```
