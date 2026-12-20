#!/bin/bash
# [Pi] 12-20 밤: 지금 상태 한 번에 저장 — SLAM 지도 + 전역 costmap (라이다·ToF·가구·턱 다 합친 "피한 곳", 값 그대로) + 화면 기록.
#   bash ~/semantic-companion-robot/run/save_all.sh [이름=house]      로봇은 켜 둔 채로 (끄기 전에)
NAME=${1:-house}
STAMP=$(date +%H%M)
D=~/scr_logs/$(date +%F); mkdir -p "$D" ~/maps
source ~/scr_ws/install/setup.bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/${NAME}_${STAMP} --ros-args -p save_map_timeout:=10.0 2>&1 | grep -a "saved\|Failed\|ERROR" | head -3
ros2 run nav2_map_server map_saver_cli -t /global_costmap/costmap -f ~/maps/${NAME}_${STAMP}_costmap --mode raw --ros-args -p save_map_timeout:=10.0 2>&1 | grep -a "saved\|Failed\|ERROR" | head -3
P="$D/${NAME}_${STAMP}_panes"; mkdir -p "$P"
for s in $(tmux ls -F '#S' 2>/dev/null); do tmux capture-pane -J -pt $s -S -20000 > "$P/$s.txt"; done
echo "== 저장"; ls -1 ~/maps/${NAME}_${STAMP}* ; ls -1 "$D"/room_objects_*.json 2>/dev/null | tail -2; echo "화면 기록 → $P"
