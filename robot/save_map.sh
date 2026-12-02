#!/usr/bin/env bash
# Runs INSIDE container. usage: save_map.sh NAME [--finish]
source ~/.zshrc >/dev/null 2>&1 || true
source /opt/ros/humble/setup.bash
M=$HOME/anish/maps; N="$1"; mkdir -p "$M"
[ -z "$N" ] && { echo "usage: save_map.sh NAME [--finish]"; exit 1; }
if [ "$2" = "--finish" ]; then
  ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}" | tail -1
fi
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState "{filename: '$M/$N.pbstream', include_unfinished_submaps: true}" | tail -1
ros2 run nav2_map_server map_saver_cli -f "$M/$N" --ros-args -p map_subscribe_transient_local:=true 2>&1 | grep -iE "saved|error|fail" | tail -2
ls -la "$M/$N".*
