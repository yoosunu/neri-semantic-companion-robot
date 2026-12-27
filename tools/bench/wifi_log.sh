#!/bin/bash
# [Pi] 12-27 Wi-Fi 상태 1 초마다 기록 → ~/scr_logs/<날짜>/wifi_<시각>.csv
#   목적: 로봇이 멈춘 시각과 Wi-Fi(붙은 공유기·신호·핑)를 맞춰 보기 (new_1227b 10:06 멈춤, 10:08 공유기 갈아탐).
#   tmux new -d -s wifi "bash ~/semantic-companion-robot/tools/bench/wifi_log.sh"   끄기: tmux kill-session -t wifi
#   열: epoch(심박 t 와 같은 단위), 시각, BSSID(붙은 공유기), 신호 dBm, 송신 속도 Mbit/s,
#       공유기 핑 ms, VM 핑 ms (ROS_STATIC_PEERS 첫 주소, 없으면 빈칸). 핑 실패 = "x"
D=~/scr_logs/$(date +%Y-%m-%d); mkdir -p "$D"; F="$D/wifi_$(date +%H%M).csv"
GW=$(ip route | awk '/^default/{print $3; exit}')
VM=$(echo "${ROS_STATIC_PEERS:-}" | cut -d';' -f1)
echo "epoch,time,bssid,signal_dbm,tx_mbit,gw_ping_ms,vm_ping_ms" > "$F"; echo "기록: $F"
p() { [ -z "$1" ] && return; ping -c1 -W1 "$1" 2>/dev/null | grep -oE 'time=[0-9.]+' | cut -d= -f2 || true; }
while true; do
  L=$(iw dev wlan0 link 2>/dev/null)
  B=$(echo "$L" | awk '/Connected to/{print $3}'); [ -z "$B" ] && B="none"
  S=$(echo "$L" | awk '/signal:/{print $2}')
  R=$(echo "$L" | awk '/tx bitrate:/{print $3}')
  G=$(p "$GW"); [ -n "$GW" ] && [ -z "$G" ] && G="x"
  V=$(p "$VM"); [ -n "$VM" ] && [ -z "$V" ] && V="x"
  echo "$(date +%s),$(date +%H:%M:%S),$B,$S,$R,$G,$V" >> "$F"; sleep 1
done
