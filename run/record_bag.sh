#!/bin/bash
# [Pi] 12-20 밤: 주행 녹화 — ToF 원본 + 위치 + 라이다 (재구성할 때 ToF 가 본 낮은 물건을 지도 위에 다시 찍기용).
#   bash ~/semantic-companion-robot/run/record_bag.sh [이름=manual]      끄기: tmux send-keys -t bag C-c  (stop_all 도 끔)
#   저장: ~/scr_logs/<날짜>/bag_<이름>_<시각>/  — 공개 레포 밖 (rosbag 커밋 금지)
NAME=${1:-manual}
D=~/scr_logs/$(date +%F); mkdir -p "$D"
OUT="$D/bag_${NAME}_$(date +%H%M)"
tmux new -d -s bag "bash -ic 'source ~/scr_ws/install/setup.bash; ros2 bag record -o $OUT /tof/points /tf /tf_static /scan /odom /map; exec bash'"
sleep 3
echo "녹화 시작 → $OUT"
tmux capture-pane -pt bag | grep -v '^$' | tail -3
