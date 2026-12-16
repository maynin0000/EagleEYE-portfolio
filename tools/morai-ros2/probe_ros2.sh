#!/usr/bin/env bash
# MORAI SIM 이 ROS 2 네이티브로 무엇을 내보내는지 확인한다.
#
# 쓰는 곳: 센서 Comm Type 을 ROS2 로 바꾼 뒤, 코드를 쓰기 전에 여기서 판정한다.
#   /radar/scan 이 보이고 hz 가 잡히면 -> 레코더 노드를 만든다.
#   토픽이 아예 없으면 -> 이 빌드의 plain Radar(type 6) 에 publisher 가 없다는
#   뜻이고(UDP 전 포트 스윕 0 건과 합치는 결론), Radar4D / DelphiRadar 로
#   센서를 교체해야 한다.
#
# 실행:  wsl -d Ubuntu-22.04 -- bash /mnt/c/.../tools/morai-ros2/probe_ros2.sh
set +e
. "$HOME/.ros_env" 2>/dev/null

echo "=== 환경 ==="
echo "  ROS_DISTRO=$ROS_DISTRO  RMW=$RMW_IMPLEMENTATION  DOMAIN=$ROS_DOMAIN_ID"
echo "  CYCLONEDDS_URI=$CYCLONEDDS_URI"

# 데몬은 이전 실행의 discovery 결과를 캐시한다. 매번 새로 본다.
ros2 daemon stop >/dev/null 2>&1

echo
echo "=== 참여자(노드) ==="
timeout 12 ros2 node list 2>/dev/null | sed 's/^/  /' || true
[ -z "$(timeout 12 ros2 node list 2>/dev/null)" ] && echo "  (없음)"

echo
echo "=== 전체 토픽 ==="
TOPICS=$(timeout 15 ros2 topic list 2>/dev/null)
if [ -z "$TOPICS" ]; then
  echo "  (없음 - MORAI 가 ROS2 네이티브로 아무것도 안 내보내고 있다)"
else
  echo "$TOPICS" | sed 's/^/  /'
fi

# /rosout, /parameter_events 는 ROS 자체 토픽이라 MORAI 출력이 아니다.
MORAI=$(echo "$TOPICS" | grep -vE '^/(rosout|parameter_events)$')

echo
echo "=== 레이더 후보 ==="
RADAR=$(echo "$MORAI" | grep -iE 'radar|scan')
if [ -n "$RADAR" ]; then
  echo "$RADAR" | sed 's/^/  /'
elif [ -z "$MORAI" ]; then
  # MORAI 토픽이 하나도 없다 = 레이더만의 문제가 아니다.
  echo "  판정 불가 - MORAI 토픽이 전혀 없다."
  echo "    먼저 확인: 시뮬레이터 실행 중인가 / Network Setting 의 ROS2 네이티브가"
  echo "    켜져 있는가 / Domain ID 가 $ROS_DOMAIN_ID 와 같은가."
else
  # 다른 MORAI 토픽은 보이는데 레이더만 없다 = publisher 부재로 판정.
  echo "  *** 없음 (다른 MORAI 토픽은 보임) - 이 빌드의 Radar 에 publisher 가"
  echo "      없다는 뜻이다. Radar4D / DelphiRadar 로 센서 교체가 필요하다. ***"
fi

echo
echo "=== MORAI 토픽별 타입 · 주기 · 첫 샘플 ==="
for t in $MORAI; do
  ty=$(timeout 8 ros2 topic type "$t" 2>/dev/null | head -1)
  hz=$(timeout 9 ros2 topic hz "$t" 2>/dev/null | grep -m1 'average rate' | awk '{print $3}')
  printf '  %-28s %-42s %s Hz\n' "$t" "${ty:-?}" "${hz:-측정불가}"
done

echo
echo "=== /radar/scan 샘플 한 건 ==="
if echo "$MORAI" | grep -qx '/radar/scan'; then
  timeout 15 ros2 topic echo --once /radar/scan 2>&1 | head -40 | sed 's/^/  /'
else
  echo "  (/radar/scan 없음 - 건너뜀)"
fi
