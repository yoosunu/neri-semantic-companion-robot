#!/bin/bash
# [Pi] 고개 시험 (11-14 사령관 v1): 브리지(+LiDAR) → 카메라 → face_perception(보기) → look(고개) + executive(모드) + OLED. 주행 안 함.
#   bash ~/semantic-companion-robot/run/look_test.sh      끄기: bash ~/semantic-companion-robot/run/stop_all.sh
#   옵션: CAM="320 240 10" (카메라), DET_W=320 (검출 폭), EXEC_ARGS="-p doze_after:=[10.0,15.0]" (빨리 졸기 시험. 시간은 [최소,최대], 띄어쓰기 없이)
#   모드 수동: ros2 topic pub --once /neri/request std_msgs/msg/String "{data: sleep}"   (wake 도)
#   VOICE=0 이면 마이크 노드 안 켬 (11-27: 기본 켬. 부르면 돌아봄. 로그: tmux capture-pane -J -pt voice -S -200 | grep -E 'CALL|VOICE')
#     11-28 v3: Silero VAD (onnxruntime) → yolo_venv 파이썬. 모델 ~/silero_vad.onnx (VOICE_ARGS="-p model:=...")
#   GLANCE=1 (11-18 안경 쓰기): + floor_perception (바닥 후보, 스트림 8085) + glance_node (YOLO26→YOLOE 힐끗, 스트림 8086). 로그: tmux capture-pane -J -pt inspect -S -200 | grep GLANCE
R=~/semantic-companion-robot
bash $R/run/stop_all.sh quiet; pkill -f "camera_ros/camera_node" 2>/dev/null   # 남은 카메라 노드 (카메라는 한 번에 하나만)
tmux new -d -s robot "bash -ic 'ros2 launch scr_bringup robot.launch.py ugv_port:=/dev/ttyAMA0; exec bash'"
sleep 6
# 카메라: 640 (11-12 실측: 바닥에서 먼 얼굴은 640 검출이어야 잡힘. 검출은 face_perception 이 det_w 로)
tmux new -d -s cam "bash $R/run/cam_run.sh ${CAM:-640 480 10}; exec bash"
sleep 5
# 보기: OpenCV 4.8+ 필요 → yolo_venv 파이썬. scr_interfaces 는 ~/scr_ws 에서 (bash -ic 가 .bashrc 로 source)
tmux new -d -s face "bash -ic 'source ~/scr_ws/install/setup.bash; ~/yolo_venv/bin/python -u $R/nodes/perception/face_perception.py --ros-args -p det_w:=${DET_W:-640} 2> >(grep -v WARN >&2); exec bash'"
tmux new -d -s look "bash -ic 'source ~/scr_ws/install/setup.bash; python3 -u $R/nodes/behavior/look_at_person.py --ros-args ${LOOK_ARGS}; exec bash'"
tmux new -d -s exec "bash -ic 'source ~/scr_ws/install/setup.bash; python3 -u $R/nodes/behavior/executive.py --ros-args ${EXEC_ARGS}; exec bash'"
[ "${VOICE:-1}" = "1" ] && tmux new -d -s voice "bash -ic 'source ~/scr_ws/install/setup.bash; ~/yolo_venv/bin/python -u $R/nodes/perception/voice_node.py --ros-args ${VOICE_ARGS}; exec bash'"
tmux new -d -s oled "bash -ic 'python3 -u $R/nodes/behavior/status_display.py; exec bash'"
if [ "${GLANCE:-0}" = "1" ]; then
  tmux new -d -s floor "bash -ic 'python3 -u $R/nodes/perception/floor_perception.py --ros-args -p stream_port:=8085 ${FLOOR_ARGS}; exec bash'"
  tmux new -d -s inspect "bash -ic 'source ~/scr_ws/install/setup.bash; ~/yolo_venv/bin/python -u $R/nodes/perception/glance_node.py --ros-args -p stream_port:=8086 ${INSPECT_ARGS}; exec bash'"
fi
sleep 8
echo "--- 보기";  tmux capture-pane -J -pt face | grep -v '^$' | tail -2
echo "--- 고개";  tmux capture-pane -J -pt look | grep -v '^$' | tail -3
echo "--- 사령관"; tmux capture-pane -J -pt exec | grep -v '^$' | tail -3
[ "${VOICE:-1}" = "1" ] && { echo "--- 마이크"; tmux capture-pane -J -pt voice | grep -v '^$' | tail -2; }
[ "${GLANCE:-0}" = "1" ] && { echo "--- 바닥"; tmux capture-pane -J -pt floor | grep -v '^$' | tail -2; echo "--- 힐끗"; tmux capture-pane -J -pt inspect | grep -v '^$' | tail -2; }
echo "로그: tmux capture-pane -J -pt exec -S -300 | grep -E 'MODE|WAKE' ; tmux capture-pane -J -pt look -S -300 | grep -E 'EVENT|LOOK' | tail -20"
