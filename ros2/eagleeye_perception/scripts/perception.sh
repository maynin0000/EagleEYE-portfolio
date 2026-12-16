#!/bin/bash
# 인지 스택 실행기 — 브리지와 인지 노드를 순서대로 띄운다.
#
#   윈도우 PowerShell 에서:
#     wsl -d Ubuntu-22.04 bash /mnt/c/.../ros2/eagleeye_perception/scripts/perception.sh
#
# 순서가 정해져 있다. 브리지가 9090 을 열고 MORAI 가 거기 붙어야 /eagleeye/*
# 가 흐르고, 그제서야 인지 노드가 볼 것이 생긴다. 반대로 띄우면 인지 노드는
# 아무것도 못 받은 채 "센서 없음" 만 찍는데, 화면만 봐서는 인지가 고장난
# 것인지 센서가 안 오는 것인지 구분이 안 된다.
# set -u 는 쓰지 않는다. ROS 의 setup.bash 가 미정의 변수를 참조해서
# (AMENT_TRACE_SETUP_FILES) 바로 죽는다.

PORT="${PORT:-9090}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/../.." && pwd)"          # ros2/ 워크스페이스 루트
BRIDGE_PID=""

cleanup() {
    # 우리가 띄운 브리지만 거둔다. 원래 떠 있던 것은 다른 창의 것이므로
    # 여기서 죽이면 그쪽 화면이 이유 없이 멎는다.
    [ -n "$BRIDGE_PID" ] && kill "$BRIDGE_PID" 2>/dev/null
}
trap cleanup EXIT

echo "── 이전 실행 정리 ──────────────────────────────────────"
# 인지 노드만 치운다. 둘이 같이 떠 있으면 /perception/pose 를 양쪽에서
# 발행해서, 주행 쪽에서는 값이 두 지점 사이를 번갈아 튀는 것으로 보인다.
old="$(pgrep -f 'lib/eagleeye_perception/perception_node' 2>/dev/null)"
if [ -n "$old" ]; then
    echo "   이전 인지 노드: $old → 정리"
    # shellcheck disable=SC2086
    kill $old 2>/dev/null
    sleep 1
else
    echo "   없음"
fi
# $PORT 을 쥔 프로세스는 **죽이지 않는다.** monitor.sh 는 자기가 그 포트를
# 열어야 하니 치우지만, 여기서 그것은 브리지 — 이 스크립트가 먹여 살리려는
# 데이터 공급원이다. 전에 monitor.sh 의 정리 블록을 그대로 옮겨 왔다가
# 제가 띄운 브리지를 죽여 놓고 "센서가 안 들어온다" 를 한참 들여다봤다.

echo "── 환경 ────────────────────────────────────────────────"
source /opt/ros/humble/setup.bash
[ -f "$HOME/morai_ws/install/setup.bash" ] && source "$HOME/morai_ws/install/setup.bash"
cd "$WS" || exit 1
# eagleeye_msgs 가 이 워크스페이스에서 빌드되지 않는 경우가 있다. 리포 경로에
# 한글이 들어가면 rosidl(CMake)이 .idl 생성 단계에서 깨진다. 그때는 ASCII
# 경로에 따로 빌드해 얹는다. 리포를 ASCII 경로로 옮기면 이 줄은 필요 없다.
[ -f "$HOME/eagleeye_msgs_ws/install/setup.bash" ] && source "$HOME/eagleeye_msgs_ws/install/setup.bash"
source install/setup.bash
export PYTHONUNBUFFERED=1
# 경로에 한글이 들어가면 CycloneDDS 가 설정 파일을 조용히 무시한다. 홈 아래
# 복사본을 쓴다. ParticipantIndex 는 두 프로세스가 각자 코드에서 선언하므로
# (브리지 5 · 인지 8) 같은 URI 를 물려받아도 겹치지 않는다.
[ -f "$HOME/.config/eagleeye/cyclonedds.xml" ] && export CYCLONEDDS_URI="file://$HOME/.config/eagleeye/cyclonedds.xml"
# **RMW 를 반드시 못박는다.** 비워 두면 Humble 기본값 fastrtps 로 떨어지고,
# 그 순간 위에서 잡은 CYCLONEDDS_URI 는 조용히 무시된다. fastrtps 는 멀티캐스트
# 디스커버리를 쓰는데 WSL mirrored 모드에서는 그게 막혀 있어서, 브리지와 인지
# 노드가 서로를 못 본다. 증상이 고약하다 — 브리지는 rosbridge(TCP)로 MORAI 에서
# 잘 받고 있어서 "수신 gps 414 ..." 를 찍는데, 인지 노드는 "센서 미수신" 만 찍는다.
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
echo "   워크스페이스 $WS"
echo "   morai_ros2_msgs $(ros2 interface list 2>/dev/null | grep -c morai_ros2_msgs) 개"

echo "── 브리지 ──────────────────────────────────────────────"
owner="$(ss -ltnp "sport = :$PORT" 2>/dev/null | sed -n 2p)"
if [ -n "$owner" ]; then
    # 계기판이나 모니터가 이미 띄워 둔 브리지다. 하나 더 띄워 봐야 bind 에서
    # 죽고, MORAI 는 어차피 한 곳에만 붙는다. 그대로 얹어 쓴다.
    echo "   $PORT 점유 중 — 그대로 쓴다: $owner"
else
    ros2 run eagleeye_perception sensor_bridge &
    BRIDGE_PID=$!
    echo "   sensor_bridge 시작 pid $BRIDGE_PID"
    sleep 2
    # 포트를 못 잡았으면 여기서 이미 죽어 있다. 모르고 넘어가면 인지 노드가
    # 센서 하나 못 받는 채로 도는데, 원인은 스크롤 위로 사라진 뒤다.
    if ! kill -0 "$BRIDGE_PID" 2>/dev/null; then
        echo "   브리지가 바로 죽었다. 위 로그를 볼 것"
        BRIDGE_PID=""
        exit 1
    fi
fi

echo "── 시작 ────────────────────────────────────────────────"
echo "   MORAI Sensor Settings 에서 센서를 Disconnect → Connect"
echo "   확인: ros2 topic echo /perception/pose"
echo
# exec 을 쓰지 않는다. 우리가 띄운 브리지를 거두려면 이 셸이 살아 있어야 한다.
ros2 run eagleeye_perception perception_node "$@"
