#!/bin/bash
# 제어 노드 실행기 — 환경을 맞추고 control_node 하나만 띄운다.
#
#   윈도우 PowerShell 에서:
#     wsl -d Ubuntu-22.04 bash /mnt/c/.../ros2/eagleeye_control/scripts/control.sh
#
#   파라미터를 덮어쓸 때는 뒤에 그대로 붙인다. --ros-args 는 이 스크립트가 붙여 둔다.
#     ... control.sh -p control.rate_hz:=20.0 -p use_gt:=true
#
# 띄우는 순서는 perception.sh → morai_io.sh → decision.sh → control.sh 다.
#
# **시뮬레이터로 명령을 보내지 않는다.** 이 노드는 /control/cmd 만 내고, 제어권 인수 ·
# gRPC 송신은 morai_io.sh(eagleeye_morai_io) 몫이다. 그쪽이 안 떠 있으면 명령을 받을 곳이
# 없어 차가 움직이지 않는다. 이 노드를 내리면 morai_io_node 가 0.5 초 뒤 제동한다.
#
# **판단 노드도 띄우지 않는다.** decision.sh(eagleeye_decision) 몫이다. 이 노드는
# 판단 노드가 PATROL 을 내기 전까지 제동한 채 서 있다. 순찰 경로 인자(map_name ·
# start_link)는 decision.sh 에 준 것과 같게 준다.
#
# **인지 스택은 띄우지 않는다.** sensor_bridge 와 perception_node 는
# perception.sh 몫이다. 나눠 둔 이유는 재시작 주기가 다르기 때문이다 — 주행은
# 제어값을 고쳐 가며 몇 분에 한 번씩 다시 띄우는데, 브리지를 같이 내렸다
# 올리면 그때마다 MORAI Sensor Settings 에서 센서를 Disconnect → Connect 로
# 다시 붙여야 한다. 제어 노드는 9090 을 열지 않으므로 브리지가 떠 있는 채로
# 몇 번을 다시 띄워도 포트가 겹치지 않는다.
#
# set -u 는 쓰지 않는다. ROS 의 setup.bash 가 미정의 변수를 참조해서
# (AMENT_TRACE_SETUP_FILES) 바로 죽는다.

PORT="${PORT:-9090}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG="$(cd "$HERE/.." && pwd)"            # eagleeye_control/
WS="$(cd "$PKG/.." && pwd)"              # ros2/  — 워크스페이스 루트
REPO="$(cd "$WS/.." && pwd)"

echo "── 이전 실행 정리 ──────────────────────────────────────"
# 제어 노드만 치운다. 두 대가 같이 떠 있으면 둘 다 /control/cmd 를 내서 차가 두 명령
# 사이를 오간다.
old="$(pgrep -f 'lib/eagleeye_control/control_node' 2>/dev/null)"
if [ -n "$old" ]; then
    echo "   이전 제어 노드: $old → 정리"
    # shellcheck disable=SC2086
    kill $old 2>/dev/null
    sleep 1
else
    echo "   없음"
fi
# **$PORT 을 쥔 프로세스는 죽이지 않는다.** 그건 sensor_bridge 이고, 인지가
# 먹고 사는 데이터 공급원이다. 제어 노드는 그 포트를 쓰지 않으므로 치울 이유도
# 없다. monitor.sh 의 정리 블록은 자기가 그 포트를 열어야 해서 죽이는 것이니
# 여기로 옮겨 오면 안 된다.
owner="$(ss -ltnp "sport = :$PORT" 2>/dev/null | sed -n 2p)"
if [ -n "$owner" ]; then
    echo "   $PORT 점유 중(sensor_bridge) — 건드리지 않는다"
else
    echo "   $PORT 비어 있음 — 센서 브리지가 없다. 인지 결과가 안 오면 제동한 채 서 있는다"
fi

echo "── 환경 ────────────────────────────────────────────────"
source /opt/ros/humble/setup.bash
cd "$WS" || exit 1
# eagleeye_msgs 가 이 워크스페이스에서 빌드되지 않는 경우가 있다. 리포 경로에
# 한글이 들어가면 rosidl(CMake)이 .idl 생성 단계에서 깨진다. 그때는 ASCII
# 경로에 따로 빌드해 얹는다. 리포를 ASCII 경로로 옮기면 이 줄은 필요 없다.
[ -f "$HOME/eagleeye_msgs_ws/install/setup.bash" ] && source "$HOME/eagleeye_msgs_ws/install/setup.bash"
if [ ! -f install/setup.bash ]; then
    # 없는 파일을 source 하면 셸은 경고 한 줄만 내고 계속 간다. 그 상태로
    # 아래를 밀고 가면 "패키지가 없다" 로 끝나서 원인이 한 단계 멀어진다.
    echo "   $WS/install 이 없다 — colcon build --packages-select eagleeye_common eagleeye_control"
    exit 1
fi
source install/setup.bash
export PYTHONUNBUFFERED=1
# 경로에 한글이 들어가면 CycloneDDS 가 설정 파일을 조용히 무시한다. 홈 아래
# 복사본을 쓴다. ParticipantIndex 는 파일에 5 로 박혀 있지만 제어 노드가
# 기동할 때 dds_env 로 7 을 인라인 선언하므로 브리지(5)·인지(8)와 겹치지 않는다.
[ -f "$HOME/.config/eagleeye/cyclonedds.xml" ] && export CYCLONEDDS_URI="file://$HOME/.config/eagleeye/cyclonedds.xml"
# **RMW 를 반드시 못박는다.** 비워 두면 Humble 기본값 fastrtps 로 떨어지고,
# 그 순간 위에서 잡은 CYCLONEDDS_URI 는 조용히 무시된다. fastrtps 는 멀티캐스트
# 디스커버리를 쓰는데 WSL mirrored 모드에서는 그게 막혀 있어서 노드가 서로를
# 못 본다. 증상이 고약하다 — 인지 노드는 pose 를 잘 찍고 있는데 제어 노드는
# "인지 미수신" 만 찍는다.
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
echo "   워크스페이스 $WS"
echo "   RMW $RMW_IMPLEMENTATION"

# ── HD맵(MGeo) ──
# route.py 가 조상 디렉터리를 훑어 data/MgeoData · morai/MGeoData 를 스스로
# 찾으므로 보통은 이 블록 없이도 뜬다. 그래도 여기서 못박는다 — 어느 디렉터리를
# 쓰는지 기동 로그에 남겨야 "경로 생성 실패" 가 났을 때 맵 문제인지 링크 문제인지
# 바로 갈린다. 맵을 따로 둔 사람은 EAGLEEYE_MGEO_DIR 로 덮어쓰면 된다.
if [ -z "$EAGLEEYE_MGEO_DIR" ]; then
    for d in "$WS/data/MgeoData" "$REPO/morai/MGeoData"; do
        if [ -d "$d" ]; then export EAGLEEYE_MGEO_DIR="$d"; break; fi
    done
fi
if [ -n "$EAGLEEYE_MGEO_DIR" ]; then
    echo "   MGeo $EAGLEEYE_MGEO_DIR"
else
    echo "   MGeo 를 못 찾았다 — ros2/data/MgeoData 나 morai/MGeoData 를 두고"
    echo "        다시 실행하거나 EAGLEEYE_MGEO_DIR 로 직접 지정할 것"
fi

echo "── 사전 점검 ───────────────────────────────────────────"
# ① eagleeye_msgs. control_node 는 모듈 최상단에서 import 하므로, 없으면
#    주행 로직이 한 줄도 돌기 전에 ImportError 로 죽는다.
#    노드가 하는 것과 같은 import 로 본다. `ros2 interface list` 는 3.8 초가
#    걸려(2026-09-13 실측, python import 는 0.7 초) 기동을 늦췄다.
if python3 -c 'from eagleeye_msgs.msg import ControlCmd, FollowTarget, PatrolState, TrackedObjectArray, TrafficLightArray' 2>/dev/null; then
    echo "   eagleeye_msgs      있음 (ControlCmd · FollowTarget · PatrolState · TrackedObjectArray · TrafficLightArray)"
else
    echo "   eagleeye_msgs 없음(또는 TrafficLightArray 가 없는 옛 빌드) — control_node 는 import 단계에서 죽는다."
    echo "   리포 경로(한글)에서 빌드가 깨지면 ASCII 경로에 따로 빌드해 얹는다:"
    echo "     ~/eagleeye_msgs_ws/install/setup.bash   (eagleeye_msgs/README.md)"
    exit 1
fi
# 순찰 경로 · 방향지시 구간 · 신호 정지선 · DDS 번호를 eagleeye_common 에서 가져온다. 없으면 import 단계에서 죽는다.
if ! python3 -c 'import eagleeye_common.route, eagleeye_common.traffic_light, eagleeye_common.turn_signal' 2>/dev/null; then
    echo "   eagleeye_common 을 import 하지 못했다 — colcon build --packages-select eagleeye_common"
    exit 1
fi

# ② 명령을 받을 곳. /control/cmd 는 morai_io_node 가 받아 시뮬레이터로 보낸다. 없어도 이
#    노드는 멀쩡히 뜨고 상태 줄에 thr 도 찍히는데 차만 안 움직여서, 원인이 한 단계 멀어진다.
if pgrep -f 'lib/eagleeye_morai_io/morai_io_node' >/dev/null 2>&1; then
    echo "   morai_io_node      떠 있음"
else
    echo "   morai_io_node 없음 — /control/cmd 를 받을 곳이 없어 차가 움직이지 않는다. morai_io.sh 를 먼저 띄울 것"
fi

pkgdir="$(python3 -c 'import eagleeye_control as m, os; print(os.path.dirname(m.__file__))' 2>/dev/null)"
if [ -z "$pkgdir" ]; then
    echo "   eagleeye_control 를 import 하지 못했다 — colcon build 부터 할 것"
    exit 1
fi

# ③ 빌드 신선도. 소스를 고치고 colcon build 를 안 한 채 띄우면 예전 코드가
#    돌면서 "고쳤는데 그대로다" 를 한참 들여다보게 된다.
#    --symlink-install 로 빌드하면 import 되는 것이 소스 파일 자체라 비교할
#    대상이 없다. 그때는 건너뛴다 — 낡을 일이 없다.
#    **소스 파일마다 제 설치본과 비교한다.** colcon(setuptools)은 복사할 때 mtime 을
#    소스 그대로 옮긴다. 설치본 control_node.py 하나를 기준으로 삼던 때는 그보다
#    나중에 고친 다른 소스가 있으면 방금 빌드했어도 '낡았다' 가 떴다(2026-09-13
#    확인 — 설치본과 소스 mtime 이 같았다).
case "$pkgdir" in
    "$WS/install/"*)
        # 초 단위로 댄다. /mnt/c 의 mtime 은 100 ns 단위인데 설치본으로 옮기며 잘려서,
        # -nt 로 대면 방금 빌드한 파일도 소스 쪽이 근소하게 새것으로 나왔다.
        stale="$(cd "$PKG/eagleeye_control" && find . -name '*.py' -not -path './vendor/*' \
                 | while read -r f; do
                       [ "$(stat -c %Y "$f")" -gt "$(stat -c %Y "$pkgdir/$f" 2>/dev/null || echo 0)" ] \
                           && { echo "${f#./}"; break; }
                   done)"
        if [ -n "$stale" ]; then
            echo "   빌드가 소스보다 낡았다 ($stale) — colcon build --packages-select eagleeye_control"
        fi
        ;;
esac

echo "── 시작 ────────────────────────────────────────────────"
# 파라미터는 설치본 share 를 먼저 본다. ros2 launch 가 읽는 것과 같은 파일이라
# 둘이 갈리지 않는다. 빌드 전이면 소스 쪽으로 물러선다.
PARAMS="${PARAMS:-$WS/install/eagleeye_control/share/eagleeye_control/config/control.yaml}"
[ -f "$PARAMS" ] || PARAMS="$PKG/config/control.yaml"
echo "   파라미터 $PARAMS"
echo
echo "   차가 안 움직이면 노드가 매초 찍는 상태 줄부터 본다. 무엇을 보고 도는지"
echo "   앞머리에 나온다 — [위치 인지·객체 인지·판단 PATROL] …"
echo "     '경로 없음'      → 괄호 안에 이유가 같이 나온다(MGeo 경로 · 링크 없음)"
echo "     '자차 위치 없음' → /perception/pose 가 안 온다(perception.sh)"
echo "     '객체 정보 없음' → /perception/tracks 가 안 온다. **객체 출처가 있어야 제어가 시작된다**"
echo "     '판단 …'         → 판단 노드(decision.sh)가 안 떴거나 HOLD · ABORT 를 내고 있다"
echo "     '신호 적 1.6 m'  → 신호 교차로 정지선 앞에서 기다린다. '신호 상태 미수신' 이면 신호 교차로마다 선다(morai_io.sh)"
echo "     thr 는 나가는데 차가 서 있음 → morai_io.sh 상태 줄의 '제어 명령 N Hz · gRPC 송신 N Hz'"
echo
# exec 으로 넘긴다. Ctrl+C 가 노드에 바로 닿는다. 제어권 반납(기어 P · KEYBOARD)은
# morai_io_node 몫이라 이 노드는 끝날 때 제동 한 번만 내고, 그것마저 못 내도
# morai_io_node 가 /control/cmd 끊김으로 제동한다. 이 스크립트는 자식 프로세스를
# 따로 띄우지 않으므로 perception.sh 와 달리 거둘 것이 없다.
# `ros2 run` 을 거치지 않고 설치된 실행 파일을 바로 띄운다. ros2 CLI 기동만 2.2 초였다
# (2026-09-13 실측). 실행 파일은 colcon 이 만든 파이썬 진입점이라 환경은 같다.
exec "$WS/install/eagleeye_control/lib/eagleeye_control/control_node" \
    --ros-args --params-file "$PARAMS" "$@"
