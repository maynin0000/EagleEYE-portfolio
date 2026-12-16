#!/usr/bin/env bash
# 느린 앞차 추월을 시뮬레이터에서 확인한다 (S15P21A205-140). WSL 에서 실행.
#
#   bash ros2/scripts/sim_overtake.sh              # 20 km/h 앞차를 150 m 앞에
#   bash ros2/scripts/sim_overtake.sh 0 120        # 세워 둔 차를 120 m 앞에
#   bash ros2/scripts/sim_overtake.sh 30 200       # 30 km/h 앞차를 200 m 앞에
#
# 두 대를 먼저 놓고 노드를 **같이** 띄운다. 노드가 뜨는 동안 두 대 다 크리핑
# (1.8 m/s)으로 굴러가므로 간격은 유지된다. wp 887 은 긴 직선이다.
#
# 실측 (2026-09-16, 60 km/h 설정):
#   20 km/h 앞차  지시등 1.89 s(30 m) -> 59 km/h 로 차선 변경, 제동 0, 추종오차 0.06 m
#   정지 차량     53 km/h 로 비껴감, 옆으로 3.00 m (차폭 감안 1.11 m), 제동 0
# set -u 는 쓰지 않는다 - /opt/ros/humble/setup.bash 가 미정의 변수를 읽는다.
. "$HOME/.ros_env"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$REPO" || exit 1
LEAD_KMH=${1:-20}
GAP=${2:-150}
START=${3:-887}
SCENARIO="/tmp/morai_slow_lead.json"

pgrep -f "[m]orai_standard_node" >/dev/null && { echo "노드가 이미 돈다 — 중단"; exit 1; }
rm -f /tmp/ov_ego1.log /tmp/ov_ego2.log
echo "{\"planning\": {\"velocity_profile\": {\"max_velocity\": ${LEAD_KMH}.0}}}" > "$SCENARIO"

echo "== 배치: ego1 wp $START, ego2 +$GAP m =="
env -u MORAI_SCENARIO timeout 180 python3 ros2/scripts/place_ego.py --index "$START" --actor 2 --offset "$GAP" 2>&1 | tail -1
env -u MORAI_SCENARIO timeout 180 python3 ros2/scripts/place_ego.py --index "$START" 2>&1 | tail -1

if [ "$LEAD_KMH" = "0" ]; then
    echo "== 앞차(ego2)는 붙잡아 세워 둔다 =="
    setsid nohup python3 ros2/scripts/hold_ego.py --actor 2 > /tmp/ov_hold.log 2>&1 < /dev/null & disown
else
    echo "== 앞차(ego2) ${LEAD_KMH} km/h 로 출발 =="
    setsid nohup env MORAI_SCENARIO="$SCENARIO" MORAI_TRACE=0 \
        bash ros2/scripts/drive_ego2.sh > /tmp/ov_ego2.log 2>&1 < /dev/null & disown
fi

echo "== 뒷차(ego1) 출발 =="
setsid nohup env -u MORAI_SCENARIO bash "$HOME/drive.sh" > /tmp/ov_ego1.log 2>&1 < /dev/null & disown
for _ in $(seq 1 90); do grep -q "\[기록\]" /tmp/ov_ego1.log && break; sleep 1; done
RUN=$(grep -o "runs/[0-9_]*" /tmp/ov_ego1.log | head -1)
TRACE="$REPO/ros2/$RUN/trace.csv"
echo "ego1 기록 $RUN"

# 추월 한 판(대기 -> 지시등 -> 옮김 -> 유지 -> 복귀 -> 대기)이 끝나면 멈춘다.
# 기동 **도중에** 노드를 끄면 차가 차선 변경하다 서 버리므로 대기 상태에서만 끝낸다.
returned=0
for i in $(seq 1 60); do
    sleep 2
    [ -f "$TRACE" ] || continue
    last=$(tail -1 "$TRACE")
    state=$(echo "$last" | cut -d, -f21)
    printf "  [%3ds] v=%s 기동=[%s]\n" "$((i * 2))" "$(echo "$last" | cut -d, -f5)" "$state"
    grep -q ",return," "$TRACE" && returned=1
    [ "$returned" = 1 ] && [ -z "$state" ] && { sleep 3; break; }
done

pkill -INT -f "[m]orai_standard_node"
pkill -f "[h]old_ego.py"
for _ in $(seq 1 20); do pgrep -f "[m]orai_standard_node" >/dev/null || break; sleep 0.5; done
echo "== 끝 =="
python3 ros2/scripts/trace_report.py "$REPO/ros2/$RUN"
