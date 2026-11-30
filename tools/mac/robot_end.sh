#!/bin/bash
# [Mac] 주행 끝: Pi 전부 끄기(보고서 생길 때까지 기다림) → 로그·보고서 가져오기 → 최신 보고서 열기. 한 줄로.
#   bash tools/mac/robot_end.sh            (Pi 주소: tools/mac/local.env 의 PI_HOST, 커밋 안 됨)
#   PI_HOST=<user>@<pi-host>.local bash tools/mac/robot_end.sh
set -uo pipefail
[ -f "$(dirname "$0")/local.env" ] && . "$(dirname "$0")/local.env"   # PI_HOST=<user>@<pi-ip>
export PI_HOST="${PI_HOST:?PI_HOST 를 tools/mac/local.env 나 환경변수로 지정}"
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
echo "Pi 끄는 중 (최대 30초)…"
ssh -o ConnectTimeout=8 "$PI_HOST" 'bash ~/semantic-companion-robot/run/stop_all.sh' || echo "→ Pi 에 못 붙음 (주소·전원 확인)"
bash "$REPO/tools/mac/robot_pull.sh"
