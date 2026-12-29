#!/bin/bash
# [Pi] 탐색 한 판 전부 한 번에 (12-15 Jasper: "매번 다 켜는 것 짜증"). 로봇을 집 주머니에 (앞이 바깥) 놓고 실행.
#   nav(브리지·라이다·SLAM·Nav2) → 위스커 끔 → ToF → 비전(카메라·고개·사령관·바닥·힐끗·이름표·물체·위험물) → 기다림 → explore
#   bash ~/semantic-companion-robot/run/explore_all.sh [지도이름=room]        끄기: bash ~/semantic-companion-robot/run/stop_all.sh
#   환경 변수: ODOM=lidar (12-20 라이다 odom, 자이로 배우기 안 켬) · VISION=0 (비전 안 켬) · WHISKER=1 (위스커 켜 둠) · WAIT=20 (비전 켜고 출발까지 초) · EXPLORE=0 (켜기만, 출발 안 함) · HB=10 (심박 초) · BAG=1 (녹화) · HEIGHTS=0 (높이 지도 안 켬)
#   진행: tmux capture-pane -pt explore | grep -v '^$' | tail -5     기록: logs/lab/explore/last.log, ~/scr_logs/<날짜>/
R=~/semantic-companion-robot
NAME=${1:-room}
LOGD=~/scr_logs/$(date +%Y-%m-%d); mkdir -p "$LOGD"; STAMP=$(date +%H%M)
say() { echo "[$(date +%H:%M:%S)] $*"; }

say "정리 중"
bash $R/run/stop_all.sh quiet; pkill -f camera_ros/camera_node 2>/dev/null

say "nav 켜는 중 (브리지 자이로 영점 3 s + SLAM·Nav2)"
tmux new -d -s nav "bash -ic 'ros2 launch scr_bringup nav.launch.py ugv_port:=/dev/ttyAMA0 odom_source:=${ODOM:-wheel} 2>&1 | tee -ia $LOGD/nav_$STAMP.log; exec bash'"
source ~/scr_ws/install/setup.bash
# 12-20: 가구·위험물 격자 (/semantic/grid) 를 floor_hazard 가 냄 → 이게 없으면 전역 비용지도가 안 나옴 ("no map received") → 비전과 상관없이 먼저 켬
tmux new -d -s hazard "bash -ic 'source ~/scr_ws/install/setup.bash; python3 -u $R/nodes/navigation/floor_hazard.py 2>&1 | tee -ia $LOGD/hazard_$STAMP.log; exec bash'"
for i in $(seq 1 60); do                                  # 고정 35 s 대신: 전역 비용지도가 나오면 준비 끝 (최대 60 s)
  sleep 1
  # 12-20: ros2 topic echo 가 Pi 에서 2 s 안에 못 끝나 매번 실패 → 3 분을 다 기다렸음. nav 화면에서 전역 비용지도의
  #   정적 층 (SLAM 지도) 이 들어왔는지로 봄. 12-20 저녁 가구 격자 층 되돌림 → 정적 층 하나
  [ "$(tmux capture-pane -J -pt nav -S -2000 | grep -a -c 'global_costmap.*Resizing static layer')" -ge 1 ] && break
done
say "nav 준비 (${i} s)"
# 12-16 Jasper: "부하가 자꾸 뒤통수 침 → 재는 도구를 늘 켜 두자". 10 s 마다 프로세스별 CPU → $LOGD/heartbeat.jsonl
tmux new -d -s hb "bash -ic 'source ~/scr_ws/install/setup.bash; python3 -u $R/nodes/system/heartbeat.py --period ${HB:-10}; exec bash'"
# 12-17: SLAM 이 브리지를 가르침 (움직일 때 자이로 쏠림 배우기 → /gyro/motion_fix). 기록 $LOGD/gyro_$STAMP.log
[ "${ODOM:-wheel}" = "lidar" ] || tmux new -d -s gyro "bash -ic 'source ~/scr_ws/install/setup.bash; python3 -u $R/nodes/system/gyro_learner.py 2>&1 | tee -ia $LOGD/gyro_$STAMP.log; exec bash'"

if [ "${WHISKER:-0}" = "0" ]; then
  pkill -f nodes/navigation/whisker.py; sleep 1
  say "위스커 끔 ($(pgrep -fc nodes/navigation/whisker.py)개 남음)"
fi

tmux new -d -s tof "bash -ic 'source ~/scr_ws/install/setup.bash && cd $R && ~/tof-venv/bin/python -u nodes/perception/tof_node.py; exec bash'"
say "ToF 켬"
# 12-29 ToF 높이 지도: 본 것을 높이까지 기억 → 전역 비용지도 height_layer, RViz /height_map/cloud. HEIGHTS=0 이면 안 켬
[ "${HEIGHTS:-1}" = "1" ] && tmux new -d -s heights "bash -ic 'source ~/scr_ws/install/setup.bash; python3 -u $R/nodes/perception/height_map.py 2>&1 | tee -ia $LOGD/height_$STAMP.log; exec bash'"

if [ "${VISION:-1}" = "1" ]; then
  tmux new -d -s cam "bash $R/run/cam_run.sh 640 480 10; exec bash"; sleep 5
  tmux new -d -s look "bash -ic 'source ~/scr_ws/install/setup.bash; python3 -u $R/nodes/behavior/look_at_person.py --ros-args -p scan:=false; exec bash'"
  tmux new -d -s exec "bash -ic 'source ~/scr_ws/install/setup.bash; python3 -u $R/nodes/behavior/executive.py --ros-args -p doze_after:=[3600.0,3600.0]; exec bash'"
  tmux new -d -s floor "bash -ic 'python3 -u $R/nodes/perception/floor_perception.py --ros-args -p stream_port:=8085; exec bash'"
  tmux new -d -s inspect "bash -ic 'source ~/scr_ws/install/setup.bash; ~/yolo_venv/bin/python -u $R/nodes/perception/glance_node.py --ros-args -p stream_port:=8086 -p yoloe_model:=$HOME/models/yoloe-26s-seg-home.onnx; exec bash'"
  tmux new -d -s labels "bash -ic 'source ~/scr_ws/install/setup.bash; python3 -u $R/nodes/perception/semantic_markers.py; exec bash'"
  tmux new -d -s room "bash -ic 'source ~/scr_ws/install/setup.bash; python3 -u $R/nodes/perception/room_memory.py; exec bash'"   # 12-20 밤: 이 집 물건 8 종 기억 (/room/objects, ~/scr_logs/<날짜>/room_objects_*.json)
  tmux new -d -s world "bash -ic 'source ~/scr_ws/install/setup.bash; python3 -u $R/nodes/navigation/world_model.py 2>&1 | tee -ia $LOGD/world_$STAMP.log; exec bash'"
  say "비전 켬 → ${WAIT:-20} s 기다림 (고개 돌려 보고 발닦개·침대를 칠할 시간)"
  sleep ${WAIT:-20}
fi

say "세션 $(tmux ls | wc -l)개 · $(tmux capture-pane -pt tof | grep -v '^$' | tail -1 | grep -o '[0-9.]* Hz' | head -1) ToF · 부하 $(cut -d' ' -f1 /proc/loadavg)"
[ "${BAG:-0}" = "1" ] && bash $R/run/record_bag.sh "$NAME"      # 12-28 BAG=1: 녹화하면서 (위 stop_all 뒤라 여기서 켬)
if [ "${EXPLORE:-1}" = "1" ]; then
  tmux new -d -s explore "bash -ic 'cd $R && python3 -u nodes/navigation/explore.py --out 1.40 --name $NAME 2>&1 | tee -ia $LOGD/explore_$STAMP.log; exec bash'"
  say "출발 (진행: tmux capture-pane -pt explore | grep -v '^\$' | tail -5)"
fi
