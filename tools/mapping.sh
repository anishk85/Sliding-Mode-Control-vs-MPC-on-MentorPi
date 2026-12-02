#!/usr/bin/env bash
# SLAM server (slam_toolbox) on robot, on top of hardware bringup.
# usage: mapping.sh start        -> ensure hardware, start slam_toolbox, wait /map
#        mapping.sh rviz         -> open rviz on laptop
#        mapping.sh save NAME    -> save map on robot + copy to laptop maps/
#        mapping.sh stop         -> stop slam_toolbox only (hardware keeps running)
#        mapping.sh logs
source "$(dirname "$0")/lib.sh"

case "$1" in
  start)
    hw_up || exit 1
    if rpgrep "slam_toolbox_node"; then
      echo "slam_toolbox already running"
    else
      rbg "ros2 launch $SLAM_LAUNCH scan_topic:=scan_raw enable_save:=true" slam
      echo "slam_toolbox starting"
    fi
    wait_topic /map 30 && echo "MAPPING READY -> run: mapping.sh rviz   and   teleop.sh --no-hw"
    ;;
  rviz)
    exec rviz2 -d "$HERE/rviz/slam.rviz"
    ;;
  save)
    [ -z "$2" ] && { echo "usage: mapping.sh save NAME"; exit 1; }
    rexec "ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/slam/maps/$2 --ros-args -p map_subscribe_transient_local:=true" | tail -3
    mkdir -p "$HERE/maps"
    ssh -n -o BatchMode=yes "$ROBOT" "docker cp $C:/home/ubuntu/ros2_ws/src/slam/maps/$2.pgm /tmp/ && docker cp $C:/home/ubuntu/ros2_ws/src/slam/maps/$2.yaml /tmp/" \
      && scp -q "$ROBOT:/tmp/$2.pgm" "$ROBOT:/tmp/$2.yaml" "$HERE/maps/" && echo "saved: robot ~/ros2_ws/src/slam/maps/$2.*  laptop $HERE/maps/$2.*"
    ;;
  stop)
    ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C pkill -f 'slam_base.launch.py|slam_toolbox_node'"; echo "slam stopped (hardware still up)"
    ;;
  logs)
    rlog slam
    ;;
  *) sed -n '2,7p' "$0" ;;
esac
