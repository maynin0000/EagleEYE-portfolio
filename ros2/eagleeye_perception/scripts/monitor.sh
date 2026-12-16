#!/bin/bash
# 센서 모니터 실행기 — 환경 설정과 뒷정리를 한 번에 한다.
#
#   윈도우 PowerShell 에서:
#     wsl -d Ubuntu-22.04 bash /mnt/c/.../ros2/eagleeye_perception/scripts/monitor.sh
#
# 이 스크립트가 있는 이유는 둘이다.
#   1) source 세 줄을 매번 손으로 치면 하나 빠뜨렸을 때 원인이 안 보인다
#   2) 이전 실행이 9090 을 물고 남는 일이 실제로 있었다. Ctrl+C 를 눌러도
#      프로세스가 안 죽고 소켓만 붙잡고 있으면, 새로 띄운 쪽은 MORAI 가
#      붙어도 데이터를 못 받는다. 화면에는 "대기 중" 만 나와서 원인을
#      알 수가 없다. 그래서 띄우기 전에 반드시 치운다.
# set -u 는 쓰지 않는다. ROS 의 setup.bash 가 미정의 변수를 참조해서
# (AMENT_TRACE_SETUP_FILES) 바로 죽는다.

PORT="${PORT:-9090}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/../.." && pwd)"          # ros2/ 워크스페이스 루트

echo "── 이전 실행 정리 (:$PORT) ─────────────────────────────"
pids="$(ss -ltnp "sport = :$PORT" 2>/dev/null \
        | grep -o 'pid=[0-9]*' | cut -d= -f2 | sort -u)"
if [ -n "$pids" ]; then
    echo "   $PORT 을 물고 있던 프로세스: $pids → 정리"
    # shellcheck disable=SC2086
    kill -9 $pids 2>/dev/null
    sleep 1
else
    echo "   없음"
fi

echo "── 환경 ────────────────────────────────────────────────"
source /opt/ros/humble/setup.bash
[ -f "$HOME/morai_ws/install/setup.bash" ] && source "$HOME/morai_ws/install/setup.bash"
cd "$WS" || exit 1
source install/setup.bash
export PYTHONUNBUFFERED=1
echo "   워크스페이스 $WS"
echo "   morai_ros2_msgs $(ros2 interface list 2>/dev/null | grep -c morai_ros2_msgs) 개"

echo "── 시작 ────────────────────────────────────────────────"
echo "   뜬 뒤 MORAI Sensor Settings 에서 센서를 Disconnect → Connect"
echo
exec ros2 run eagleeye_perception sensor_monitor "$@"
