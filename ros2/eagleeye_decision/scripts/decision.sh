#!/bin/bash
# 판단 노드 실행기 — 환경을 맞추고 decision_node 하나만 띄운다.
#
#   윈도우 PowerShell 에서:
#     wsl -d Ubuntu-22.04 bash /mnt/c/.../ros2/eagleeye_decision/scripts/decision.sh -p map_name:=R_KR_PG_K-City
#
# 띄우는 순서는 perception.sh → morai_io.sh → decision.sh → control.sh 다. 제어 노드는 판단 노드가
# PATROL 을 내기 전까지 제동한 채 서 있으므로, 순서가 바뀌어도 차가 먼저 나가지는 않는다.
#
# **순찰 경로 인자는 control.sh 에 준 것과 같게 준다**(map_name · start_link). 경로가
# 다르면 제어는 멀쩡히 따라가는데 판단이 이탈로 ABORT 한다.
#
# ABORT 뒤에는 선 채로 3 초 뒤 RETURN 으로 경로에 다시 붙는다. 복귀가 안 되면(30 m 넘게 떨어짐 · 90 초 초과 ·
# 3 번 실패) ABORT 가 남는다 — 그때는 차를 경로 위에 두고 이 스크립트를 다시 띄운다.
#
# set -u 는 쓰지 않는다. ROS 의 setup.bash 가 미정의 변수를 참조해서 바로 죽는다.

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG="$(cd "$HERE/.." && pwd)"            # eagleeye_decision/
WS="$(cd "$PKG/.." && pwd)"              # ros2/  — 워크스페이스 루트
REPO="$(cd "$WS/.." && pwd)"

echo "── 이전 실행 정리 ──────────────────────────────────────"
# 두 대가 같이 떠 있으면 제어 노드가 두 지령을 번갈아 받는다.
old="$(pgrep -f 'lib/eagleeye_decision/decision_node' 2>/dev/null)"
if [ -n "$old" ]; then
    echo "   이전 판단 노드: $old → 정리"
    # shellcheck disable=SC2086
    kill $old 2>/dev/null
    sleep 1
else
    echo "   없음"
fi

echo "── 환경 ────────────────────────────────────────────────"
source /opt/ros/humble/setup.bash
# eagleeye_msgs 는 리포 경로(한글)에서 rosidl 이 깨져 ASCII 경로에 따로 빌드한다(eagleeye_msgs/README.md).
[ -f "$HOME/eagleeye_msgs_ws/install/setup.bash" ] && source "$HOME/eagleeye_msgs_ws/install/setup.bash"
if [ ! -f "$WS/install/setup.bash" ]; then
    echo "   $WS/install 이 없다 — colcon build --packages-select eagleeye_common eagleeye_decision"
    exit 1
fi
source "$WS/install/setup.bash"
export PYTHONUNBUFFERED=1
# 한글 경로의 cyclonedds.xml 은 조용히 무시된다. 홈 아래 복사본을 쓴다. RMW 를 비워 두면
# fastrtps 로 떨어져 이 설정이 통째로 무시되고 노드끼리 서로를 못 본다(control.sh 주석).
[ -f "$HOME/.config/eagleeye/cyclonedds.xml" ] && export CYCLONEDDS_URI="file://$HOME/.config/eagleeye/cyclonedds.xml"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
if [ -z "$EAGLEEYE_MGEO_DIR" ]; then
    for d in "$WS/data/MgeoData" "$REPO/morai/MGeoData"; do
        if [ -d "$d" ]; then export EAGLEEYE_MGEO_DIR="$d"; break; fi
    done
fi
echo "   RMW $RMW_IMPLEMENTATION"
echo "   MGeo ${EAGLEEYE_MGEO_DIR:-못 찾음 — ros2/data/MgeoData 를 두거나 EAGLEEYE_MGEO_DIR 로 지정}"

echo "── 사전 점검 ───────────────────────────────────────────"
if python3 -c 'from eagleeye_msgs.msg import PatrolState, FollowTarget, TrackedObjectArray, AnomalyScore, SuspectEvent' 2>/dev/null; then
    echo "   eagleeye_msgs      PatrolState · FollowTarget · TrackedObjectArray · AnomalyScore · SuspectEvent 있음"
else
    echo "   eagleeye_msgs 에 PatrolState · FollowTarget · TrackedObjectArray · AnomalyScore · SuspectEvent 가 없다 — ASCII 워크스페이스에 다시 복사해 빌드할 것"
    echo "     ~/eagleeye_msgs_ws/src/eagleeye_msgs   (eagleeye_msgs/README.md)"
    exit 1
fi
# 순찰 경로 코드를 eagleeye_common 에서 가져온다. 없으면 import 단계에서 죽는다.
if ! python3 -c 'import eagleeye_common.route' 2>/dev/null; then
    echo "   eagleeye_common 을 import 하지 못했다 — colcon build --packages-select eagleeye_common"
    exit 1
fi
# 빌드 신선도. 소스를 고치고 빌드를 안 한 채 띄우면 예전 코드가 돈다. 초 단위로 댄다(control.sh ③).
pkgdir="$(python3 -c 'import eagleeye_decision as m, os; print(os.path.dirname(m.__file__))' 2>/dev/null)"
case "$pkgdir" in
    "$WS/install/"*)
        for f in "$PKG"/eagleeye_decision/*.py; do
            if [ "$(stat -c %Y "$f")" -gt "$(stat -c %Y "$pkgdir/$(basename "$f")" 2>/dev/null || echo 0)" ]; then
                echo "   빌드가 소스보다 낡았다 ($(basename "$f")) — colcon build --packages-select eagleeye_decision"
                break
            fi
        done
        ;;
esac

EXE="$WS/install/eagleeye_decision/lib/eagleeye_decision/decision_node"
if [ ! -x "$EXE" ]; then
    echo "   $EXE 가 없다 — colcon build --packages-select eagleeye_decision"
    exit 1
fi

echo "── 시작 ────────────────────────────────────────────────"
PARAMS="${PARAMS:-$WS/install/eagleeye_decision/share/eagleeye_decision/config/decision.yaml}"
[ -f "$PARAMS" ] || PARAMS="$PKG/config/decision.yaml"
echo "   파라미터 $PARAMS"
# exec 으로 넘긴다. Ctrl+C 가 노드에 바로 닿는다.
exec "$EXE" --ros-args --params-file "$PARAMS" "$@"
