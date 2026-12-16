#!/usr/bin/env bash
set -e

exec >>/tmp/eagleeye-camera-tracks.log 2>&1
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source /opt/ros/humble/setup.bash
source "$HOME/morai_ws/install/setup.bash"
source "$HOME/eagleeye_msgs_ws/install/setup.bash"
source install/local_setup.bash

export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI

echo "camera_tracks starting $(date --iso-8601=seconds)"
exec ros2 run eagleeye_perception camera_tracks --ros-args -p device:=cuda:0
