# EagleEye ROS 2 환경 — 터미널에서 `source` 해서 쓴다.
#
#   source /mnt/c/.../ros2/eagleeye_perception/scripts/env.sh
#   ros2 topic list
#
# 실행기(각 패키지 scripts/*.sh)는 자기 안에서 같은 일을 하므로 이걸
# 따로 부를 필요가 없다. 이 파일은 **사람이 CLI 로 들여다볼 때** 쓴다.
#
# 인자로 ParticipantIndex 를 준다. 기본 13 — 노드 번호(브리지 5 · 계기판 6 · 제어 7 ·
# 인지 8 · 기록기 9 · 판단 10 · MORAI 경계 12, eagleeye_common/dds_env.py)와 겹치지 않는
# 측정용 자리다. 겹치면 rmw_create_node 에서 죽는데 메시지에 포트 충돌이라는 단서가 없다.
#
#   source env.sh 14      ← 창을 두 개 열 때 두 번째

_EE_INDEX="${1:-13}"
_EE_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_EE_WS="$(cd "$_EE_HERE/../.." && pwd)"

source /opt/ros/humble/setup.bash
[ -f "$HOME/morai_ws/install/setup.bash" ] && source "$HOME/morai_ws/install/setup.bash"
# eagleeye_msgs 를 ASCII 경로에 따로 빌드한 경우(리포 경로에 한글이 있으면
# rosidl 이 깨진다). 리포를 ASCII 경로로 옮기면 이 줄은 필요 없다.
[ -f "$HOME/eagleeye_msgs_ws/install/setup.bash" ] && source "$HOME/eagleeye_msgs_ws/install/setup.bash"
source "$_EE_WS/install/setup.bash"

# 비워 두면 Humble 기본값 fastrtps 로 떨어지고 CYCLONEDDS_URI 가 조용히
# 무시된다. 그러면 노드가 서로를 못 본다.
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [ -f "$HOME/.config/eagleeye/cyclonedds.xml" ]; then
    export CYCLONEDDS_URI="file://$HOME/.config/eagleeye/cyclonedds.xml,<CycloneDDS><Domain><Discovery><ParticipantIndex>${_EE_INDEX}</ParticipantIndex></Discovery></Domain></CycloneDDS>"
fi

echo "EagleEye 환경 — ParticipantIndex ${_EE_INDEX}"
echo "  센서 토픽은 BEST_EFFORT 다. 기본값(RELIABLE)으로 구독하면 매칭이 안 된다:"
echo "    ros2 topic hz /perception/pose --qos-reliability best_effort"

unset _EE_INDEX _EE_HERE _EE_WS
