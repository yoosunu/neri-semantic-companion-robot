#!/bin/bash
# 공통 ROS 2 환경. 다른 스크립트에서 `source "$SCRIPT_DIR/env.sh"` 로 사용.
source /opt/ros/jazzy/setup.bash
[ -f ~/turtlebot3_ws/install/setup.bash ] && source ~/turtlebot3_ws/install/setup.bash
[ -f ~/scr_ws/install/setup.bash ]        && source ~/scr_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger

# 12-14: 시뮬은 VM 안에서만. VM 이 집 Wi-Fi 에 바로 붙어 있어서(RViz 용 브리지) 시뮬 노드의 cmd_vel·Nav2 목표를
#   실물 Pi 가 받아 진짜 로봇이 움직였음. → 이 파일을 쓰는 것(시뮬)은 VM 밖으로 안 나가게.
#   실물 보기는 tools/mac/rviz.sh (이 파일을 안 씀 → 기본 도메인, SUBNET 그대로)
export ROS_DOMAIN_ID=${SIM_DOMAIN_ID:-42}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# 12-14: Gazebo 끼리의 통신(gz-transport)도 VM 안에서만. ROS 도메인과 별개로 기본은 모든 네트워크에 멀티캐스트로 찾음
#   (시뮬 중 Mac Wi-Fi 가 두 번 끊김 — 원인 확정 아님, 후보 줄이기)
export GZ_IP=127.0.0.1

# 12-07: ROS 노드 로그를 레포 logs/ros/ 에 (VM 안 ~/.ros/log 는 Mac 에서 안 보여서 Claude 가 못 읽음). logs/ 는 커밋 안 됨.
export ROS_LOG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/logs/ros"
mkdir -p "$ROS_LOG_DIR"

# GUI(Gazebo/RViz)를 SSH 터미널(VS Code Remote-SSH)에서 실행해도 VM 화면에 뜨게 한다.
# Ubuntu 24.04 데스크톱은 Wayland + Xwayland(:0). SSH 세션에는 DISPLAY와 화면 접근 권한(XAUTHORITY)이 없으므로,
# VM에 로그인된 데스크톱 세션의 Xwayland 인증 파일(로그인할 때마다 이름이 바뀜)을 찾아 연결한다.
# 이미 DISPLAY가 있는 경우(VM 창의 터미널)는 건드리지 않는다.
if [ -z "$DISPLAY" ]; then
  _xauth="$(ls -t /run/user/$(id -u)/.mutter-Xwaylandauth.* 2>/dev/null | head -n1)"
  if [ -n "$_xauth" ]; then
    export DISPLAY=:0
    export XAUTHORITY="$_xauth"
  fi
  unset _xauth
fi
