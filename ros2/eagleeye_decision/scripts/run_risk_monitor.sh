#!/usr/bin/env bash
set -eo pipefail

cd /mnt/c/Users/SSAFY/Desktop/특화프로젝트/S15P21A205/ros2
source /opt/ros/humble/setup.bash
source "$HOME/morai_ws/install/setup.bash"
source "$HOME/eagleeye_msgs_ws/install/setup.bash"
source install/local_setup.bash
set -u
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI

exec ros2 run eagleeye_decision decision_node --ros-args \
  -p risk_only:=true \
  -p map_name:=R_KR_PR_Sangam_NoBuildings \
  -p mgeo_dir:=/mnt/c/Users/SSAFY/Desktop/특화프로젝트/S15P21A205/morai/MGeoData
