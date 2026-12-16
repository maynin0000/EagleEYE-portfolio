#!/bin/bash
# MORAI 경계 노드 실행기 — 환경을 맞추고 morai_io_node 하나만 띄운다.
#
#   윈도우 PowerShell 에서:
#     wsl -d Ubuntu-22.04 bash /mnt/c/.../ros2/eagleeye_morai_io/scripts/morai_io.sh
#
#   파라미터를 덮어쓸 때는 뒤에 그대로 붙인다. --ros-args 는 이 스크립트가 붙여 둔다.
#     ... morai_io.sh -p control.transport:=ros2
#
# 띄우는 순서는 perception.sh → morai_io.sh → decision.sh → control.sh 다.
#
# **제어권을 이 노드가 쥔다.** 뜨면서 AUTO_MODE · 기어 D · 시뮬 Start 를 걸고, /control/cmd 가
# 오기 전까지는 제동을 보낸다. 끝낼 때(Ctrl+C) 제동 → 기어 P · KEYBOARD 로 돌려준다. 그래서
# 제어 노드는 몇 번을 다시 띄워도 기어가 풀리지 않는다.
#
# **차를 옮길 때는 이 노드를 띄우기 전에 옮긴다**(scripts/place_on_route.py --go). 옮기면 기어가
# P 로 서는데, 기어 D 는 이 노드가 뜰 때만 건다.
#
# set -u 는 쓰지 않는다. ROS 의 setup.bash 가 미정의 변수를 참조해서 바로 죽는다.

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG="$(cd "$HERE/.." && pwd)"            # eagleeye_morai_io/
WS="$(cd "$PKG/.." && pwd)"              # ros2/  — 워크스페이스 루트
NODE_PATTERN='lib/eagleeye_morai_io/morai_io_node'

echo "── 이전 실행 정리 ──────────────────────────────────────"
# 두 대가 같이 떠 있으면 둘 다 ControlVehicle 을 80 Hz 로 밀어 넣어 차가 두 명령 사이를 오간다.
# 이전 노드는 SIGTERM 을 받으면 제동 → 기어 P · KEYBOARD 반납을 마치고 끝난다. 반납에 1 초
# 남짓 걸리므로 기다렸다가, 5 초가 지나도 남아 있으면 강제로 거둔다.
old="$(pgrep -f "$NODE_PATTERN" 2>/dev/null)"
if [ -n "$old" ]; then
    echo "   이전 MORAI 경계 노드: $old → 정리(반납까지 기다린다)"
    # shellcheck disable=SC2086
    kill $old 2>/dev/null
    for _ in $(seq 10); do
        pgrep -f "$NODE_PATTERN" >/dev/null 2>&1 || break
        sleep 0.5
    done
    if pgrep -f "$NODE_PATTERN" >/dev/null 2>&1; then
        echo "   5 초 안에 안 끝났다 — 강제 종료. 기어 P · KEYBOARD 반납을 못 했을 수 있다"
        pkill -9 -f "$NODE_PATTERN"
    fi
else
    echo "   없음"
fi

echo "── 환경 ────────────────────────────────────────────────"
source /opt/ros/humble/setup.bash
# MORAI 메시지 타입. 이것을 쓰는 패키지는 이 패키지 하나다(상위 노드는 MORAI 를 모른다).
[ -f "$HOME/morai_ws/install/setup.bash" ] && source "$HOME/morai_ws/install/setup.bash"
# eagleeye_msgs 는 리포 경로(한글)에서 rosidl 이 깨져 ASCII 경로에 따로 빌드한다(eagleeye_msgs/README.md).
[ -f "$HOME/eagleeye_msgs_ws/install/setup.bash" ] && source "$HOME/eagleeye_msgs_ws/install/setup.bash"
if [ ! -f "$WS/install/setup.bash" ]; then
    echo "   $WS/install 이 없다 — colcon build --packages-select eagleeye_common eagleeye_morai_io"
    exit 1
fi
source "$WS/install/setup.bash"
export PYTHONUNBUFFERED=1
# 한글 경로의 cyclonedds.xml 은 조용히 무시된다. 홈 아래 복사본을 쓴다. RMW 를 비워 두면
# fastrtps 로 떨어져 이 설정이 통째로 무시되고 노드끼리 서로를 못 본다(control.sh 주석).
[ -f "$HOME/.config/eagleeye/cyclonedds.xml" ] && export CYCLONEDDS_URI="file://$HOME/.config/eagleeye/cyclonedds.xml"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
echo "   RMW $RMW_IMPLEMENTATION"

echo "── 사전 점검 ───────────────────────────────────────────"
# ① MORAI 메시지. convert.py 가 모듈 최상단에서 import 한다.
if python3 -c 'from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus, ObjectStatusList' 2>/dev/null; then
    echo "   MORAI 메시지       있음 (~/morai_ws)"
else
    echo "   MORAI 메시지 없음 — ~/morai_ws 를 빌드해 둘 것. morai_io_node 는 import 단계에서 죽는다"
    exit 1
fi
# ② eagleeye_msgs — ControlCmd 가 없는 옛 빌드면 import 단계에서 죽는다.
if python3 -c 'from eagleeye_msgs.msg import ControlCmd, TrackedObjectArray, TrafficLightArray' 2>/dev/null; then
    echo "   eagleeye_msgs      있음 (ControlCmd · TrackedObjectArray · TrafficLightArray)"
else
    echo "   eagleeye_msgs 에 ControlCmd · TrafficLightArray 가 없다 — ASCII 워크스페이스에 다시 복사해 빌드할 것"
    echo "     ~/eagleeye_msgs_ws/src/eagleeye_msgs   (eagleeye_msgs/README.md)"
    exit 1
fi
# ③ DDS 번호(dds_env) · 교차로 제어기 목록(traffic_light)을 eagleeye_common 에서 가져온다. 없으면 import 단계에서 죽는다.
if ! python3 -c 'import eagleeye_common.dds_env, eagleeye_common.traffic_light' 2>/dev/null; then
    echo "   eagleeye_common 을 import 하지 못했다 — colcon build --packages-select eagleeye_common"
    exit 1
fi
# ④ gRPC. 없어도 노드는 뜨지만 **차는 움직이지 않는다** — 제어권 인수(AUTO_MODE) · 기어 D ·
#    시뮬 Start · 주행 명령이 전부 gRPC 다. 로그에는 'gRPC 모듈 없음' 경고 한 줄이 기동 직후
#    스쳐 지나가므로 여기서 먼저 잡는다.
pkgdir="$(python3 -c 'import eagleeye_morai_io as m, os; print(os.path.dirname(m.__file__))' 2>/dev/null)"
if [ -z "$pkgdir" ]; then
    echo "   eagleeye_morai_io 를 import 하지 못했다 — colcon build --packages-select eagleeye_morai_io"
    exit 1
fi
if python3 -c 'import grpc' 2>/dev/null; then
    echo "   grpcio             있음"
else
    echo "   grpcio 없음 — pip3 install grpcio protobuf. 없으면 차가 안 움직인다"
fi
if [ -d "$pkgdir/vendor/morai" ]; then
    echo "   gRPC 스텁          있음"
else
    echo "   gRPC 스텁 없음: $pkgdir/vendor/morai — colcon build --packages-select eagleeye_morai_io"
    echo "   (setup.py 의 vendor 설치 주석). 이대로면 제어권 인수 · 주행 명령이 전부 실패한다"
fi
# ⑤ 빌드 신선도 — 소스 파일마다 제 설치본과 초 단위로 댄다(control.sh ③).
case "$pkgdir" in
    "$WS/install/"*)
        stale="$(cd "$PKG/eagleeye_morai_io" && find . -name '*.py' -not -path './vendor/*' \
                 | while read -r f; do
                       [ "$(stat -c %Y "$f")" -gt "$(stat -c %Y "$pkgdir/$f" 2>/dev/null || echo 0)" ] \
                           && { echo "${f#./}"; break; }
                   done)"
        if [ -n "$stale" ]; then
            echo "   빌드가 소스보다 낡았다 ($stale) — colcon build --packages-select eagleeye_morai_io"
        fi
        ;;
esac

EXE="$WS/install/eagleeye_morai_io/lib/eagleeye_morai_io/morai_io_node"
if [ ! -x "$EXE" ]; then
    echo "   $EXE 가 없다 — colcon build --packages-select eagleeye_morai_io"
    exit 1
fi

echo "── 시작 ────────────────────────────────────────────────"
PARAMS="${PARAMS:-$WS/install/eagleeye_morai_io/share/eagleeye_morai_io/config/morai_io.yaml}"
[ -f "$PARAMS" ] || PARAMS="$PKG/config/morai_io.yaml"
echo "   파라미터 $PARAMS"
echo
echo "   5 초마다 상태 줄 — [grpc] 제어 명령 N Hz · gRPC 송신 N Hz …"
echo "     '제동 중 — 제어 명령을 아직 못 받았다' → control.sh 가 안 떴다"
echo "     '제동 중 — 제어 명령 끊김'             → 제어 노드가 죽었거나 멈췄다"
echo "     gRPC 송신 80 Hz 미만 · 실패            → 시뮬레이터 gRPC 지연. 조향이 덜 먹는다"
echo "     신호 조회 0 Hz · 실패                → 신호 상태가 안 나가 제어 노드가 신호 교차로마다 선다"
echo
# exec 으로 넘긴다. Ctrl+C 가 노드에 바로 닿아야 종료 경로(제동 → 기어 P · KEYBOARD 반납)가 돈다.
exec "$EXE" --ros-args --params-file "$PARAMS" "$@"
