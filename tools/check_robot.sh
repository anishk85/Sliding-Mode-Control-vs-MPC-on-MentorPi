#!/usr/bin/env bash
# Run on laptop once MentorPi is up on same WiFi. Verifies ROS2 link + topic names.
source /opt/ros/humble/setup.bash
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}  (must match robot)"
ros2 daemon stop >/dev/null 2>&1; ros2 daemon start >/dev/null 2>&1
echo "--- topics ---"; timeout 5 ros2 topic list -t | grep -Ei 'odom|cmd_vel|imu|scan|motor|controller' || echo "NO ROBOT TOPICS: check domain id / network / robot docker"
for t in /odom /odom_raw /controller/cmd_vel /cmd_vel /imu; do
  timeout 4 ros2 topic hz $t 2>/dev/null | grep -m1 average && echo "  ^ $t"
done
