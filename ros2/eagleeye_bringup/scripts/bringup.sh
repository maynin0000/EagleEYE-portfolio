#!/bin/bash
# 순찰 통합 실행기 — 프로파일 하나를 DDS 환경 · 사전 점검과 함께 ros2 launch 로 띄운다(명세 §3.3-(2)).
#
#   윈도우 PowerShell 에서 창마다 하나씩, 이 순서로:
#     wsl -d Ubuntu-22.04 bash /mnt/c/.../ros2/eagleeye_bringup/scripts/bringup.sh perception
#       → 브리지를 새로 띄웠으면 MORAI Sensor Settings 에서 센서 Disconnect → Connect
#     wsl -d Ubuntu-22.04 bash /mnt/c/.../ros2/eagleeye_bringup/scripts/bringup.sh common
#     wsl -d Ubuntu-22.04 bash /mnt/c/.../ros2/eagleeye_bringup/scripts/bringup.sh patrol [start_link:=<링크>]
#
#   뒤에 붙인 인자는 ros2 launch 인자로 그대로 넘긴다(name:=value). 인자 목록 —
#     ros2 launch eagleeye_bringup <프로파일>.launch.py --show-args
#
# **DDS 환경은 여기서 맞춘다.** launch 파일에서 RMW · CYCLONEDDS_URI 를 세팅하면 늦다. 노드는 기동 때
# 각자 ParticipantIndex 를 선언하므로(eagleeye_common/dds_env.py) 같은 URI 를 물려받아도 겹치지 않는다.
#
# **끄기는 Ctrl+C.** launch 가 노드마다 SIGINT 를 보낸다. patrol 을 내리면 경계 노드가 0.5 초 뒤 제동하고,
# common 을 내리면 제동 → 기어 P · KEYBOARD 반납까지 마친다. 5 초 안에 안 끝난 노드에는 launch 가 SIGTERM 을 보낸다.
#
# 같은 프로파일을 다시 부르면 이전 것을 먼저 내린다. perception 은 인지 노드만 바꾸고 브리지는 둔다 —
# 브리지를 다시 띄우면 MORAI 센서를 다시 붙여야 한다.
# 노드 하나만 따로 볼 때는 패키지별 스크립트(perception.sh · morai_io.sh · decision.sh · control.sh)를 쓴다.
#
# set -u 는 쓰지 않는다. ROS 의 setup.bash 가 미정의 변수를 참조해서 바로 죽는다.

PROFILE="$1"
case "$PROFILE" in
    perception|common|patrol) shift ;;
    *)
        echo "사용법: bringup.sh perception|common|patrol [name:=value ...]"
        echo "  순서 — perception(→ MORAI 센서 Connect) → common → patrol"
        exit 2 ;;
esac

PORT="${PORT:-9090}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/../.." && pwd)"          # ros2/  — 워크스페이스 루트
REPO="$(cd "$WS/.." && pwd)"

# 패턴에 맞는 프로세스에 신호를 보내고 사라질 때까지 기다린다 — $1 패턴 · $2 신호 · $3 초.
# 시간 안에 안 사라지면 1 을 돌려준다.
stop_and_wait() {
    local pids
    pids="$(pgrep -f "$1" 2>/dev/null)"
    [ -n "$pids" ] || return 0
    echo "   이전 실행 정리: $(echo $pids) ← $1"
    # shellcheck disable=SC2086
    kill -"$2" $pids 2>/dev/null
    for _ in $(seq $(( $3 * 2 ))); do
        pgrep -f "$1" >/dev/null 2>&1 || return 0
        sleep 0.5
    done
    return 1
}

echo "── 이전 실행 정리 ($PROFILE) ───────────────────────────"
case "$PROFILE" in
    perception)
        # 인지 노드만 내린다. 이전 perception launch 가 브리지를 쥐고 있으면 그 launch 는 브리지와 함께 남는다.
        stop_and_wait 'lib/eagleeye_perception/perception_node' INT 5 || {
            echo "   인지 노드가 5 초 안에 안 끝났다 — 강제 종료"
            pkill -9 -f 'lib/eagleeye_perception/perception_node'; }
        ;;
    common)
        # 두 대가 같이 떠 있으면 둘 다 ControlVehicle 을 80 Hz 로 밀어 넣어 차가 두 명령 사이를 오간다.
        # launch 에 SIGINT 를 보내면 launch 가 노드에 전하고, 노드는 반납(제동 1 초 → 기어 P · KEYBOARD)을 마친다.
        stop_and_wait 'eagleeye_bringup common.launch.py' INT 15 \
            || echo "   이전 common launch 가 15 초 안에 안 끝났다"
        stop_and_wait 'lib/eagleeye_morai_io/morai_io_node' TERM 5 || {
            echo "   MORAI 경계 노드가 5 초 안에 안 끝났다 — 강제 종료. 기어 P · KEYBOARD 반납을 못 했을 수 있다"
            pkill -9 -f 'lib/eagleeye_morai_io/morai_io_node'; }
        ;;
    patrol)
        # 두 대가 같이 떠 있으면 제어 노드가 두 지령을 번갈아 받고 /control/cmd 도 둘이 낸다.
        stop_and_wait 'eagleeye_bringup patrol.launch.py' INT 10 \
            || echo "   이전 patrol launch 가 10 초 안에 안 끝났다"
        for n in eagleeye_decision/decision_node eagleeye_control/control_node; do
            stop_and_wait "lib/$n" INT 5 || {
                echo "   $n 가 5 초 안에 안 끝났다 — 강제 종료"
                pkill -9 -f "lib/$n"; }
        done
        ;;
esac

echo "── 환경 ────────────────────────────────────────────────"
source /opt/ros/humble/setup.bash
# MORAI 메시지 — 브리지 · 인지(GPS · 레이더) · 경계 노드가 import 한다.
[ -f "$HOME/morai_ws/install/setup.bash" ] && source "$HOME/morai_ws/install/setup.bash"
# eagleeye_msgs 는 리포 경로(한글)에서 rosidl 이 깨져 ASCII 경로에 따로 빌드한다(eagleeye_msgs/README.md).
[ -f "$HOME/eagleeye_msgs_ws/install/setup.bash" ] && source "$HOME/eagleeye_msgs_ws/install/setup.bash"
if [ ! -f "$WS/install/setup.bash" ]; then
    echo "   $WS/install 이 없다 — ros2/ 에서 colcon build"
    exit 1
fi
source "$WS/install/setup.bash"
export PYTHONUNBUFFERED=1
export EAGLEEYE_AI_ROOT="${EAGLEEYE_AI_ROOT:-$REPO/ai}"
export PYTHONPATH="$EAGLEEYE_AI_ROOT/src${PYTHONPATH:+:$PYTHONPATH}"
# 한글 경로의 cyclonedds.xml 은 조용히 무시된다. 홈 아래 복사본을 쓴다. RMW 를 비워 두면 fastrtps 로
# 떨어져 이 설정이 통째로 무시되고 노드끼리 서로를 못 본다(control.sh 주석).
[ -f "$HOME/.config/eagleeye/cyclonedds.xml" ] && export CYCLONEDDS_URI="file://$HOME/.config/eagleeye/cyclonedds.xml"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
echo "   워크스페이스 $WS"
echo "   RMW $RMW_IMPLEMENTATION · CYCLONEDDS_URI ${CYCLONEDDS_URI:-없음 — ~/.config/eagleeye/cyclonedds.xml 을 둘 것}"

echo "── 사전 점검 ───────────────────────────────────────────"
FAIL=0

need() {  # $1 파이썬 import 문 · $2 없을 때 안내. 없으면 띄우지 않는다
    python3 -c "$1" 2>/dev/null || { echo "   $2"; FAIL=1; }
}

# 설치본이 소스보다 낡았는지 — 소스 파일마다 제 설치본과 초 단위로 댄다(control.sh ③).
# 고치고 colcon build 를 안 한 채 띄우면 예전 코드가 돌아 "고쳤는데 그대로다" 를 한참 들여다보게 된다.
check_fresh() {
    local pkg dir stale
    for pkg in "$@"; do
        dir="$(python3 -c "import $pkg as m, os; print(os.path.dirname(m.__file__))" 2>/dev/null)"
        if [ -z "$dir" ]; then
            echo "   $pkg 를 import 하지 못했다 — colcon build --packages-select $pkg"
            FAIL=1
            continue
        fi
        case "$dir" in "$WS/install/"*) ;; *) continue ;; esac   # --symlink-install 이면 소스를 그대로 읽는다
        stale="$(cd "$WS/$pkg" && find "$pkg" launch -name '*.py' -not -path '*/vendor/*' 2>/dev/null \
                 | while read -r f; do
                       case "$f" in
                           launch/*) inst="$WS/install/$pkg/share/$pkg/$f" ;;
                           *)        inst="$(dirname "$dir")/$f" ;;
                       esac
                       [ "$(stat -c %Y "$f")" -gt "$(stat -c %Y "$inst" 2>/dev/null || echo 0)" ] \
                           && { echo "$f"; break; }
                   done)"
        [ -n "$stale" ] && echo "   빌드가 소스보다 낡았다 ($pkg/$stale) — colcon build --packages-select $pkg"
    done
}

EXTRA=()
case "$PROFILE" in
    perception)
        need 'from morai_ros2_msgs.msg import GPSMessage, RadarDetections' \
             'MORAI 메시지 없음 — ~/morai_ws 를 빌드해 둘 것. 브리지 · 인지 노드는 import 단계에서 죽는다'
        need 'from eagleeye_msgs.msg import TrackedObjectArray' \
             'eagleeye_msgs 없음 — ASCII 워크스페이스에 빌드해 둘 것(eagleeye_msgs/README.md)'
        check_fresh eagleeye_common eagleeye_perception eagleeye_bringup
        if printf '%s\n' "$@" | grep -q '^camera_fusion:=true$'; then
            need 'import cv2, numpy, torch, ultralytics, eagleeye_ai' \
                 '실시간 융합 의존성 없음 — eagleeye_perception/scripts/setup_camera_fusion.sh 실행'
            python3 -c 'import torch; assert torch.cuda.is_available()' 2>/dev/null \
                || { echo "   CUDA PyTorch를 사용할 수 없다 — 5Hz 융합 기동을 중단한다"; FAIL=1; }
        fi
        if printf '%s\n' "$@" | grep -q '^anomaly:=true$'; then
            need 'import yaml, torch, eagleeye_ai.anomaly.streaming' \
                 'TCN 런타임 의존성 없음 — PyYAML·PyTorch와 ai 패키지 설치 필요'
            check_fresh eagleeye_anomaly
            checkpoint_arg="$(printf '%s\n' "$@" | sed -n 's/^anomaly_checkpoint:=//p' | tail -n 1)"
            if [ -z "$checkpoint_arg" ] || [ ! -f "$checkpoint_arg" ]; then
                echo '   anomaly_checkpoint:=/absolute/path/model.pt 가 필요하다'
                FAIL=1
            fi
        fi
        owner="$(ss -ltnp "sport = :$PORT" 2>/dev/null | sed -n 2p)"
        if printf '%s\n' "$@" | grep -q '^bridge:='; then
            echo "   브리지 — 인자로 정했다"
        elif [ -n "$owner" ]; then
            echo "   $PORT 점유 중 — 떠 있는 브리지를 그대로 쓴다(bridge:=false). MORAI 센서를 다시 붙이지 않아도 된다"
            EXTRA+=('bridge:=false')
        else
            echo "   $PORT 비어 있음 — 브리지를 새로 띄운다. 뜬 뒤 MORAI Sensor Settings 에서 센서 Disconnect → Connect"
        fi
        ;;
    common)
        need 'from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus, Lamps, ObjectStatusList' \
             'MORAI 메시지 없음 — ~/morai_ws 를 빌드해 둘 것. 경계 노드는 import 단계에서 죽는다'
        need 'from eagleeye_msgs.msg import ControlCmd, TrackedObjectArray' \
             'eagleeye_msgs 에 ControlCmd 가 없다 — ASCII 워크스페이스에 다시 빌드할 것'
        python3 -c 'import grpc' 2>/dev/null \
            || echo "   grpcio 없음 — pip3 install grpcio protobuf. 노드는 뜨지만 차가 안 움직인다"
        check_fresh eagleeye_common eagleeye_morai_io eagleeye_bringup
        ;;
    patrol)
        need 'from eagleeye_msgs.msg import ControlCmd, FollowTarget, PatrolState, TrackedObjectArray' \
             'eagleeye_msgs 없음(또는 ControlCmd 가 없는 옛 빌드) — ASCII 워크스페이스에 다시 빌드할 것'
        check_fresh eagleeye_common eagleeye_decision eagleeye_control eagleeye_bringup
        if [ -z "$EAGLEEYE_MGEO_DIR" ]; then
            for d in "$WS/data/MgeoData" "$REPO/morai/MGeoData"; do
                if [ -d "$d" ]; then export EAGLEEYE_MGEO_DIR="$d"; break; fi
            done
        fi
        echo "   MGeo ${EAGLEEYE_MGEO_DIR:-못 찾음 — ros2/data/MgeoData · morai/MGeoData 를 두거나 EAGLEEYE_MGEO_DIR 로 지정}"
        pgrep -f 'lib/eagleeye_morai_io/morai_io_node' >/dev/null 2>&1 \
            || echo "   MORAI 경계 노드가 없다 — /control/cmd 를 받을 곳이 없어 차가 안 움직인다. common 을 먼저 띄울 것"
        ;;
esac

if [ "$FAIL" -ne 0 ]; then
    echo "   사전 점검 실패 — 띄우지 않는다"
    exit 1
fi

echo "── 시작 ────────────────────────────────────────────────"
echo "   ros2 launch eagleeye_bringup $PROFILE.launch.py $* ${EXTRA[*]}"
# exec 으로 넘긴다. Ctrl+C 가 launch 에 바로 닿아야 노드마다 종료 경로(제동 · 반납)가 돈다.
exec ros2 launch eagleeye_bringup "$PROFILE.launch.py" "$@" "${EXTRA[@]}"
