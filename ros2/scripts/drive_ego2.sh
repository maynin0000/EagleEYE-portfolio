#!/usr/bin/env bash
# 두 번째 Ego(앞차)로 주행한다. WSL 에서 실행한다.
#
#   bash ros2/scripts/drive_ego2.sh
#   MORAI_AVOID=0 bash ros2/scripts/drive_ego2.sh    # 회피 없이
#
# 1번 Ego 로 달리려면 ~/drive.sh (리맵 한 줄) 를 쓴다.
#
# 코드 수정 없이 리맵만으로 붙는다. 노드가 쓰는 토픽 이름이 전부 절대 경로라
# --ros-args -r 로 갈아끼울 수 있다. 두 번째 Ego 부터는 MORAI 가 /ego_N/ 접두사를
# 자동으로 붙여 주는데, 제어 토픽만 이름이 다르다.
#   1번 Ego  : 제어 토픽 이름을 Network Settings 에서 사람이 정한다 (여기서는 /ctrl_cmd)
#   2번 이후 : /ego_2/dafault_topic — MORAI 기본 이름이고 오타(dafault)까지 그대로다
#
# 발행 토픽(global_path·local_path·odom·lamps)도 같이 옮긴다. 안 옮기면 두 대를
# 동시에 띄웠을 때 서로 덮어써서 어느 차의 경로인지 알 수 없다.
#
# 실측 2026-09-14: 이 리맵만으로 ego_2 가 1번 Ego 와 같은 품질로 달렸다
# (975 m, 횡이탈 평균 0.03 최대 0.34 m, 정지 0 회, 조향 포화 0%).
. "$HOME/.ros_env"
export PYTHONUNBUFFERED=1

exec ros2 run morai_standard morai_standard_node --ros-args \
  -r /ctrl_cmd_0:=/ego_2/dafault_topic \
  -r /ego_vehicle_status:=/ego_2/ego_vehicle_status \
  -r /object_status:=/ego_2/object_status \
  -r /traffic_light_status:=/ego_2/traffic_light_status \
  -r /traffic_light_control:=/ego_2/traffic_light_control \
  -r /lamps:=/ego_2/lamps \
  -r /global_path:=/ego_2/global_path \
  -r /local_path:=/ego_2/local_path \
  -r /odom:=/ego_2/odom
