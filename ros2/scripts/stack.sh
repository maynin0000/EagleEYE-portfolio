#!/bin/bash
# 스택 전체 실행기 — (빌드) · DDS 환경 · 사전 점검 뒤 순찰 통합 launch + 관리 페이지를 한 번에 띄운다 (S15P21A205-136).
#
#   bash ros2/scripts/stack.sh [--build] [name:=value ...]
#
#   bash ros2/scripts/stack.sh --build route_code:=ROUTE_A comm:=false video:=false   # 빌드부터
#   bash ros2/scripts/stack.sh route_code:=ROUTE_A comm:=false video:=false           # 빌드 없이
#   bash ros2/scripts/stack.sh scenario:=false                                        # 관리 페이지 빼고
#   bash ros2/scripts/stack.sh route_code:=ROUTE_A suspect_transport:=grpc demo_hint:=true   # 시연 — 큐가 SUSPECT 추적을 건다
#
#   윈도우에서는  wsl -d Ubuntu-22.04 bash /mnt/c/.../ros2/scripts/stack.sh ...
#
# 띄우는 것은 `eagleeye_scenario/launch/stack.launch.py` 하나다 — 순찰 통합 launch(eagleeye_bringup/eagleeye.launch.py:
# 인지 · MORAI 경계 · 판단 · 제어 · 관제 연동 · 영상)와 관리 페이지(scenario.launch.py)를 고치지 않고 묶는다. 맵 기본은
# 상암이다. 인자 목록 — `ros2 launch eagleeye_scenario stack.launch.py --show-args`
#
# **bringup.sh 를 대신하지 않는다.** 환경 · 사전 점검은 그쪽(프로파일 셋)과 같은 것을 한 번에 한다. 판단 · 제어만 고쳐
# 다시 띄우는 식의 일은 여전히 `eagleeye_bringup/scripts/bringup.sh <프로파일>` 이 낫다 — 로그가 창마다 갈린다.
#
# --build
#   리포 경로가 ASCII    eagleeye_msgs 는 ros2/ 에서 --symlink-install 없이 먼저, 나머지 eagleeye_* 는 --symlink-install 로.
#                        (메시지는 생성 코드라 링크로 얻는 것이 없고, 일반 빌드 위에 링크 빌드를 얹으면 죽는다)
#   리포 경로에 한글     rosidl 이 깨진다(eagleeye_msgs/README.md). eagleeye_msgs 는 정의가 바뀌었을 때만
#                        ~/eagleeye_msgs_ws 에 복사해 빌드하고, 나머지는 --packages-ignore eagleeye_msgs 로 빌드해
#                        메시지를 그 워크스페이스에서 받는다. **한쪽만 쓴다** — ros2/install 에 옛 eagleeye_msgs 가 남아
#                        있으면 나중에 source 하는 그쪽이 새 정의를 가린다
#   파이썬만 고쳤으면 다시 빌드하지 않아도 반영된다(--symlink-install) — 노드만 재시작한다. /mnt/c 위라 처음에는 몇 분 걸린다
#   MORAI 메시지   빌드하지 않는다. ~/ros2_ws 또는 ~/morai_ws 에 한 번 만들어 둔다(docs/환경세팅-WSL2-ROS2.md)
#
# **끄기는 Ctrl+C 한 번.** launch 가 노드마다 SIGINT 를 보낸다 — 경계 노드가 제동 → 기어 P · KEYBOARD 반납까지 마친다.
# 창을 그냥 닫으면 MORAI 가 마지막 지령을 쥐고 차가 계속 굴러간다.
#
# set -u 는 쓰지 않는다. ROS 의 setup.bash 가 미정의 변수를 참조해서 바로 죽는다.

BUILD=0
ARGS=()
for a in "$@"; do
    case "$a" in
        --build) BUILD=1 ;;
        -h|--help) sed -n '2,30p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *:=*) ARGS+=("$a") ;;
        *) echo "모르는 인자: $a — --build 또는 name:=value 만 받는다"; exit 2 ;;
    esac
done

PORT="${PORT:-9090}"            # 센서 브리지
WEB_PORT=8820                   # 관리 페이지 — web_port:= 로 바꿨으면 그것
for a in "${ARGS[@]}"; do case "$a" in web_port:=*) WEB_PORT="${a#web_port:=}" ;; esac; done
SCENARIO=true
for a in "${ARGS[@]}"; do case "$a" in scenario:=*) SCENARIO="${a#scenario:=}" ;; esac; done
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/.." && pwd)"             # ros2/ — 워크스페이스 루트
REPO="$(cd "$WS/.." && pwd)"
MSGS_WS="${EAGLEEYE_MSGS_WS:-$HOME/eagleeye_msgs_ws}"

# 패턴에 맞는 프로세스에 신호를 보내고 사라질 때까지 기다린다 — $1 패턴 · $2 신호 · $3 초 (bringup.sh 와 같다).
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

echo "── 이전 실행 정리 ──────────────────────────────────────"
# launch 에 먼저 SIGINT — launch 가 노드에 전하고, 경계 노드는 반납(제동 1 초 → 기어 P · KEYBOARD)을 마친다.
# 두 벌이 같이 떠 있으면 제어 · 경계 노드가 둘씩 지령을 밀어 넣어 차가 두 명령 사이를 오간다(bringup.sh common).
for pat in 'eagleeye_scenario stack.launch.py' 'eagleeye_bringup eagleeye.launch.py' \
           'eagleeye_bringup patrol.launch.py' 'eagleeye_bringup common.launch.py' \
           'eagleeye_bringup perception.launch.py' 'eagleeye_scenario scenario.launch.py'; do
    stop_and_wait "$pat" INT 15 || echo "   $pat 가 15 초 안에 안 끝났다"
done
# launch 없이 따로 띄운 노드. 브리지는 두지 않는다 — 브리지를 다시 띄우면 MORAI 센서를 다시 붙여야 한다(아래 9090).
for n in eagleeye_decision/decision_node eagleeye_control/control_node eagleeye_comm/comm_node \
         eagleeye_perception/perception_node eagleeye_morai_io/morai_io_node \
         eagleeye_scenario/scenario_node eagleeye_scenario/suspect_driver; do
    stop_and_wait "lib/$n" INT 5 || {
        echo "   $n 가 5 초 안에 안 끝났다 — 강제 종료"
        pkill -9 -f "lib/$n"; }
done

echo "── 환경 ────────────────────────────────────────────────"
source /opt/ros/humble/setup.bash
# MORAI 메시지 — 두 자리 중 있는 쪽. ~/ros2_ws 는 ~/.ros_env 가, ~/morai_ws 는 bringup.sh 가 쓴다.
for d in "$HOME/ros2_ws" "$HOME/morai_ws"; do
    [ -f "$d/install/setup.bash" ] && source "$d/install/setup.bash"
done
[ -f "$MSGS_WS/install/setup.bash" ] && source "$MSGS_WS/install/setup.bash"
export PYTHONUNBUFFERED=1
export EAGLEEYE_AI_ROOT="${EAGLEEYE_AI_ROOT:-$REPO/ai}"
export PYTHONPATH="$EAGLEEYE_AI_ROOT/src${PYTHONPATH:+:$PYTHONPATH}"
# 한글 경로의 cyclonedds.xml 은 조용히 무시된다. 홈 아래 복사본을 쓴다(bringup.sh 와 같다).
[ -f "$HOME/.config/eagleeye/cyclonedds.xml" ] && export CYCLONEDDS_URI="file://$HOME/.config/eagleeye/cyclonedds.xml"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
if [ -z "$EAGLEEYE_MGEO_DIR" ]; then
    for d in "$WS/data/MgeoData" "$REPO/morai/MGeoData"; do
        if [ -d "$d" ]; then export EAGLEEYE_MGEO_DIR="$d"; break; fi
    done
fi
echo "   워크스페이스 $WS"
echo "   RMW $RMW_IMPLEMENTATION · CYCLONEDDS_URI ${CYCLONEDDS_URI:-없음 — ~/.config/eagleeye/cyclonedds.xml 을 둘 것}"
echo "   MGeo ${EAGLEEYE_MGEO_DIR:-못 찾음 — ros2/data/MgeoData · morai/MGeoData 를 두거나 EAGLEEYE_MGEO_DIR 로 지정}"

if [ "$BUILD" -eq 1 ]; then
    echo "── 빌드 ────────────────────────────────────────────────"
    python3 -c 'import morai_ros2_msgs' 2>/dev/null || {
        echo "   MORAI 메시지(morai_ros2_msgs)가 없다 — ~/ros2_ws 에 한 번 만들어 둔다:"
        echo "     git clone -b 26.R1 https://github.com/MORAI-Autonomous/MORAI-ROS2_morai_msgs.git ~/ros2_ws/src/morai_msgs"
        echo "     cd ~/ros2_ws && colcon build && source install/setup.bash"
        exit 1; }

    # ros2/ 의 eagleeye_* 파이썬 패키지 전부. reference/ 같은 참고 코드는 넣지 않는다. eagleeye_msgs 는 아래에서 따로.
    PKGS=()
    for d in "$WS"/eagleeye_*/; do
        p="$(basename "$d")"
        [ "$p" = eagleeye_msgs ] && continue
        [ -f "$d/package.xml" ] && PKGS+=("$p")
    done
    if ! printf '%s' "$WS" | LC_ALL=C grep -q '[^ -~]'; then
        # ASCII 경로 — 같은 워크스페이스에서. **--symlink-install 없이 따로 빌드한다.** 생성 코드라 링크로 얻는 것이
        # 없고, 일반 빌드가 남긴 build/eagleeye_msgs 위에 링크 빌드를 얹으면 ament_cmake_python 이 폴더를 링크로
        # 못 바꿔 죽는다(2026-09-26 실측 — "failed to create symbolic link … Is a directory"). 전에 링크로 빌드한
        # 흔적이 있으면 그쪽을 비우고 다시 빌드한다 — 반대 방향도 같은 이유로 섞이지 않게.
        if grep -qs 'AMENT_CMAKE_SYMLINK_INSTALL:BOOL=1' "$WS/build/eagleeye_msgs/CMakeCache.txt"; then
            echo "   eagleeye_msgs — 링크 빌드 흔적을 비운다 (build/eagleeye_msgs · install/eagleeye_msgs)"
            rm -rf "$WS/build/eagleeye_msgs" "$WS/install/eagleeye_msgs"
        fi
        echo "   eagleeye_msgs"
        (cd "$WS" && colcon build --packages-select eagleeye_msgs) \
            || { echo "   eagleeye_msgs 빌드 실패 — 위 로그 · $WS/log/latest_build"; exit 1; }
        source "$WS/install/setup.bash"
    else
        # 한글 경로 — eagleeye_msgs 는 ASCII 워크스페이스에서, 정의가 바뀌었을 때만. 산출물(__pycache__)은 대지 않는다.
        if [ ! -f "$MSGS_WS/install/setup.bash" ] \
           || ! diff -rq -x '__pycache__' "$WS/eagleeye_msgs" "$MSGS_WS/src/eagleeye_msgs" >/dev/null 2>&1; then
            echo "   eagleeye_msgs → $MSGS_WS (리포 경로에 한글 · 정의가 바뀌었거나 처음이다)"
            mkdir -p "$MSGS_WS/src"
            rsync -a --delete --exclude '__pycache__' "$WS/eagleeye_msgs/" "$MSGS_WS/src/eagleeye_msgs/"
            (cd "$MSGS_WS" && colcon build --packages-select eagleeye_msgs) || { echo "   eagleeye_msgs 빌드 실패"; exit 1; }
            source "$MSGS_WS/install/setup.bash"
        else
            echo "   eagleeye_msgs — $MSGS_WS 에서 바뀐 것 없음, 건너뛴다"
        fi
        [ -d "$WS/install/eagleeye_msgs" ] && echo "   경고: $WS/install/eagleeye_msgs 가 남아 있다 — $MSGS_WS 의" \
            "새 정의를 가린다. 지운다: rm -rf $WS/install/eagleeye_msgs $WS/build/eagleeye_msgs"
    fi
    # 나머지 — eagleeye_msgs 는 워크스페이스에서 빼고(--packages-ignore) 위에서 source 한 설치본을 쓴다.
    #
    # **일반 빌드 흔적이 남은 패키지는 그 패키지의 build · install 을 비운다.** 그 위에 링크 빌드를 얹으면 데이터 파일
    # 링크가 꼬여 죽는다(2026-09-26 실측 eagleeye_perception — "No such file or directory: …/launch/perception.launch.py").
    # 흔적은 둘 중 하나다 — setuptools 가 남긴 build/<pkg>/build, 또는 링크 설치의 표지(egg-link)가 없는 설치본.
    # 한 번 비우면 다음부터는 링크 빌드라 다시 걸리지 않는다.
    #
    # **사람이 만든 것이 든 폴더는 비우지 않는다.** 링크 설치에서 관리 페이지 프리셋은 build/eagleeye_scenario/presets
    # 에 쌓인다(runtime/app.py 가 __file__ 을 풀지 않고 쓴다 — egg-link 가 build/ 를 가리킨다). 거기 파일이 있으면
    # 건너뛰고 알리기만 한다 — 그 패키지가 빌드에서 죽으면 손으로 옮긴 뒤 비운다.
    for p in "${PKGS[@]}"; do
        copied=0
        [ -d "$WS/build/$p/build" ] && copied=1
        if [ -d "$WS/install/$p" ] && ! ls "$WS/install/$p"/lib/python3*/site-packages/*.egg-link >/dev/null 2>&1; then
            copied=1
        fi
        [ "$copied" -eq 1 ] || continue
        kept="$(find "$WS/build/$p" "$WS/install/$p" -path '*/presets/*' -type f 2>/dev/null | head -n 1)"
        if [ -n "$kept" ]; then
            echo "   $p — 일반 빌드 흔적이 있지만 사람이 만든 파일이 있어 그대로 둔다 ($(dirname "$kept"))"
            continue
        fi
        echo "   $p — 일반 빌드 흔적을 비운다 (build/$p · install/$p)"
        rm -rf "$WS/build/$p" "$WS/install/$p"
    done
    echo "   ${PKGS[*]}"
    (cd "$WS" && colcon build --symlink-install --packages-select "${PKGS[@]}" --packages-ignore eagleeye_msgs) \
        || { echo "   빌드 실패 — 위 로그 · $WS/log/latest_build"; exit 1; }
fi

if [ ! -f "$WS/install/setup.bash" ]; then
    echo "   $WS/install 이 없다 — --build 를 붙여 다시 부른다"
    exit 1
fi
source "$WS/install/setup.bash"

echo "── 사전 점검 ───────────────────────────────────────────"
FAIL=0

need() {  # $1 파이썬 import 문 · $2 없을 때 안내. 없으면 띄우지 않는다
    python3 -c "$1" 2>/dev/null || { echo "   $2"; FAIL=1; }
}

# 설치본이 소스보다 낡았는지 — bringup.sh check_fresh 와 같다. --symlink-install 이면 소스를 그대로 읽어 건너뛴다.
check_fresh() {
    local pkg dir stale
    for pkg in "$@"; do
        dir="$(python3 -c "import $pkg as m, os; print(os.path.dirname(m.__file__))" 2>/dev/null)"
        if [ -z "$dir" ]; then
            echo "   $pkg 를 import 하지 못했다 — --build 를 붙여 다시 부른다"
            FAIL=1
            continue
        fi
        case "$dir" in "$WS/install/"*) ;; *) continue ;; esac
        stale="$(cd "$WS/$pkg" && find "$pkg" launch -name '*.py' -not -path '*/vendor/*' 2>/dev/null \
                 | while read -r f; do
                       case "$f" in
                           launch/*) inst="$WS/install/$pkg/share/$pkg/$f" ;;
                           *)        inst="$(dirname "$dir")/$f" ;;
                       esac
                       [ "$(stat -c %Y "$f")" -gt "$(stat -c %Y "$inst" 2>/dev/null || echo 0)" ] \
                           && { echo "$f"; break; }
                   done)"
        [ -n "$stale" ] && echo "   빌드가 소스보다 낡았다 ($pkg/$stale) — --build 를 붙여 다시 부른다"
    done
}

need 'from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus, GPSMessage, RadarDetections' \
     'MORAI 메시지 없음 — ~/ros2_ws 또는 ~/morai_ws 에 만들어 둘 것(--build 가 방법을 알려 준다)'
need 'from eagleeye_msgs.msg import ControlCmd, FollowTarget, PatrolState, TrackedObjectArray' \
     'eagleeye_msgs 없음(또는 옛 빌드) — --build 를 붙여 다시 부른다'
python3 -c 'import grpc' 2>/dev/null \
    || echo "   grpcio 없음 — pip3 install grpcio protobuf. 노드는 뜨지만 차가 안 움직인다"
check_fresh eagleeye_common eagleeye_perception eagleeye_morai_io eagleeye_decision eagleeye_control \
            eagleeye_comm eagleeye_bringup eagleeye_scenario

EXTRA=()
owner="$(ss -ltnp "sport = :$PORT" 2>/dev/null | sed -n 2p)"
if printf '%s\n' "${ARGS[@]}" | grep -q '^bridge:='; then
    echo "   브리지 — 인자로 정했다"
elif [ -n "$owner" ]; then
    echo "   $PORT 점유 중 — 떠 있는 브리지를 그대로 쓴다(bridge:=false). MORAI 센서를 다시 붙이지 않아도 된다"
    EXTRA+=('bridge:=false')
else
    echo "   $PORT 비어 있음 — 브리지를 새로 띄운다. 뜬 뒤 MORAI Sensor Settings 에서 센서 Disconnect → Connect"
fi

# MORAI gRPC(7789) — 경계 노드의 파라미터 파일 기본은 127.0.0.1 인데, **WSL NAT 모드에서는 127.0.0.1 이 Windows 에
# 닿지 않는다.** 그러면 제어권 인수 · 제어 송신 · 신호 조회가 전부 UNAVAILABLE 로 실패하고 차가 안 움직인다
# (2026-09-26 실측 — "gRPC 송신 0 Hz 실패 399 · 신호 조회 실패 18150"). 관리 페이지는 게이트웨이를 스스로 찾지만
# (sim/client.py) 경계 노드는 그렇지 않다. 그래서 여기서 두드려 보고 닿는 쪽을 grpc_endpoint:= 로 넘긴다.
# 게이트웨이 주소는 WSL 을 재시작할 때마다 바뀔 수 있어 적어 두지 않는다. 인자로 주면 그것을 쓴다.
reachable() { timeout 2 bash -c "</dev/tcp/$1/$2" 2>/dev/null; }
if printf '%s\n' "${ARGS[@]}" | grep -q '^grpc_endpoint:='; then
    echo "   MORAI gRPC — 인자로 정했다"
elif reachable 127.0.0.1 7789; then
    echo "   MORAI gRPC 127.0.0.1:7789 응답"
else
    gw="$(ip route show default 2>/dev/null | awk '{print $3; exit}')"
    if [ -n "$gw" ] && reachable "$gw" 7789; then
        echo "   MORAI gRPC $gw:7789 응답 (WSL 게이트웨이 — 127.0.0.1 은 닿지 않는다) → grpc_endpoint:=$gw:7789"
        EXTRA+=("grpc_endpoint:=$gw:7789")
    else
        echo "   MORAI gRPC 7789 에 닿지 않는다 (127.0.0.1 · 게이트웨이 ${gw:-없음}) — MORAI 를 켜고 맵을 로드했는지 본다."
        echo "     노드는 뜨지만 차가 안 움직인다. 주소를 알면 grpc_endpoint:=<IP>:7789"
    fi
fi

# 관제 표시 모의 AI — 관리 페이지(scenario_node)가 참값으로 주변 차량 속도 · 점수 · 의심/확정 단계를 내고 comm 이 관제로 보낸다
# (eagleeye_scenario runtime/demo_monitor.py · eagleeye_comm demo_monitor.py). 판단 · 제어는 이 값을 받지 않는다.
#   bash ros2/scripts/stack.sh route_code:=ROUTE_A suspect_transport:=grpc demo_hint:=true demo_monitor:=true
DEMO_MONITOR="$(printf '%s\n' "${ARGS[@]}" | sed -n 's/^demo_monitor:=//p' | tail -n 1)"
if [ "$DEMO_MONITOR" = true ]; then
    if printf '%s\n' "${ARGS[@]}" | grep -Eq '^monitor_(cameras|ai):=true$'; then
        echo "   demo_monitor:=true 와 monitor_cameras · monitor_ai 를 같이 주면 주변 차량 정보를 두 곳에서 채운다 — 하나만"
        FAIL=1
    fi
    [ "$SCENARIO" = true ] \
        || { echo "   demo_monitor:=true 는 관리 페이지가 프레임을 낸다 — scenario:=false 와 같이 쓸 수 없다"; FAIL=1; }
    printf '%s\n' "${ARGS[@]}" | grep -q '^comm:=false$' \
        && { echo "   demo_monitor:=true 인데 comm:=false — 관제로 보낼 곳이 없다"; FAIL=1; }
    printf '%s\n' "${ARGS[@]}" | grep -q '^demo_hint:=true$' \
        || echo "   경고: demo_hint:=true 가 없다 — 관제 점수 · 의심/확정은 가지만 SUSPECT 추적은 걸리지 않는다"
    echo "   관제 모의 AI — 주변 차량 속도 · 점수를 참값으로 만든다. 차량 큐 「AI 의심 · 확정 (모의)」 가 단계를 올린다"
fi

if [ "$SCENARIO" = true ]; then
    # 옛 관리 페이지(scenario_web --dry-run 등)가 포트를 쥐고 있으면 새 노드의 웹 서버가 못 뜬다.
    web_owner="$(ss -ltnp "sport = :$WEB_PORT" 2>/dev/null | sed -n 2p)"
    if [ -n "$web_owner" ]; then
        echo "   관리 페이지 포트 $WEB_PORT 를 다른 프로세스가 쥐고 있다 — 내리거나 web_port:= 로 바꾼다"
        echo "     $web_owner"
        FAIL=1
    fi
    echo "   관리 페이지 http://127.0.0.1:$WEB_PORT/ — 순찰 스택과 함께면 운용 모드를 '실제 시연' 으로 둔다"
    # 관제 연동(관리 페이지 `관제 연동` 카드) 준비 — 없어도 띄운다. 연동만 못 켠다.
    python3 -c 'import socketio' 2>/dev/null \
        || echo "   관제 연동 — python-socketio 없음. 쓰려면 pip3 install \"python-socketio[client]\" (comm 노드도 같은 것을 쓴다)"
    if [ -z "$EAGLEEYE_OPERATOR_ID" ] || [ -z "$EAGLEEYE_OPERATOR_PASSWORD" ]; then
        echo "   관제 연동 — 운용자 계정 없음. 쓰려면 export EAGLEEYE_OPERATOR_ID=... EAGLEEYE_OPERATOR_PASSWORD=..."
    fi
fi

if [ "$FAIL" -ne 0 ]; then
    echo "   사전 점검 실패 — 띄우지 않는다"
    exit 1
fi

echo "── 시작 ────────────────────────────────────────────────"
echo "   ros2 launch eagleeye_scenario stack.launch.py ${ARGS[*]} ${EXTRA[*]}"
# exec 으로 넘긴다. Ctrl+C 가 launch 에 바로 닿아야 노드마다 종료 경로(제동 · 반납)가 돈다.
exec ros2 launch eagleeye_scenario stack.launch.py "${ARGS[@]}" "${EXTRA[@]}"
