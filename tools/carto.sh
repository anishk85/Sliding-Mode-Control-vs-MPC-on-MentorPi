#!/usr/bin/env bash
# Cartographer (lidar + IMU fusion + SLAM) on MentorPi.
# usage: carto.sh install          install cartographer_ros on robot via laptop internet (ssh SOCKS tunnel)
#        carto.sh check            frames / IMU rate / packages sanity check
#        carto.sh start [noimu] [--bg]  hardware + Cartographer mapping; stays in terminal, Ctrl-C stops it
#        carto.sh rviz             view on laptop
#        carto.sh save NAME        save .pbstream + pgm/yaml map (robot + laptop)
#        carto.sh localize NAME [--bg]  saved map + click-to-localize; Ctrl-C stops it
#        carto.sh stop             stop Cartographer (hardware stays up)
#        carto.sh logs
source "$(dirname "$0")/lib.sh"
RDIR=$CA/cartographer
MAPS=$CA/maps
PROXY=socks5h://127.0.0.1:1080

push_cfg() {
  rpush $CA/cartographer "$HERE/robot/cartographer" mentorpi_2d.lua mentorpi_2d_noimu.lua mentorpi_2d_localization.lua carto.launch.py initpose_node.py
  rpush $CA/tools "$HERE/robot" save_map.sh
}

carto_stop() {
  local c
  for c in "pkill -INT -f '[c]arto.launch.py'" "pkill -9 -f '[c]artographer_node'" "pkill -9 -f '[c]artographer_occupancy'" "pkill -f '[i]nitpose_node.py'"; do
    timeout 10 ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C $c" </dev/null >/dev/null 2>&1
  done
  echo "Cartographer stopped (hardware still up)"
}

ekf_tf_off() {   # Cartographer must own odom->base_footprint; Hiwonder EKF also publishes it -> kill EKF
  ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C pkill -f ekf_node" && echo "Hiwonder EKF stopped (Cartographer owns TF now)" || true
}

case "$1" in
  install)
    wait_robot
    echo "syncing robot clock to laptop (robot has no NTP; apt rejects future-dated repos)"
    ssh -n -o BatchMode=yes "$ROBOT" "sudo date -s @$(date +%s) >/dev/null && date"
    echo "opening reverse SOCKS tunnel: robot 127.0.0.1:1080 -> laptop internet"
    ssh -o BatchMode=yes -o ExitOnForwardFailure=yes -f -N -R 1080 "$ROBOT" || { echo "tunnel failed"; exit 1; }
    echo "refreshing ROS apt key (old one expired 2025-06)"
    ssh -n -o BatchMode=yes "$ROBOT" "docker exec -u root $C bash -c 'curl -sSL --socks5-hostname 127.0.0.1:1080 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key | gpg --batch --yes --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg'"
    APT="apt-get -o Acquire::http::Proxy=$PROXY -o Acquire::https::Proxy=$PROXY"
    ssh -n -o BatchMode=yes "$ROBOT" "docker exec -u root $C bash -c '$APT update -q && DEBIAN_FRONTEND=noninteractive $APT install -y -q ros-humble-cartographer-ros'" 2>&1 | tail -15
    pkill -f "^ssh .*-R 1080"
    rexec "ros2 pkg prefix cartographer_ros" && echo "cartographer_ros INSTALLED"
    ;;
  check)
    hw_up || exit 1
    rexec "ros2 pkg prefix cartographer_ros 2>&1 | head -1"
    echo "--- IMU rate + frame (Cartographer wants >= ~50 Hz, frame must exist in TF)"
    rexec "timeout 5 ros2 topic hz /imu 2>/dev/null | grep -m1 average; timeout 4 ros2 topic echo /imu --once --field header.frame_id"
    echo "--- lidar"
    rexec "timeout 5 ros2 topic hz /scan_raw 2>/dev/null | grep -m1 average; timeout 4 ros2 topic echo /scan_raw --once --field header.frame_id; timeout 4 ros2 topic echo /scan_raw --once --field range_max"
    echo "--- TF base_footprint -> imu_link / lidar"
    rexec "timeout 4 ros2 run tf2_ros tf2_echo base_footprint imu_link 2>&1 | grep -m1 Translation"
    rexec "timeout 4 ros2 run tf2_ros tf2_echo base_footprint lidar_frame 2>&1 | grep -m1 -E 'Translation|Invalid'"
    ;;
  start)
    hw_up || exit 1
    push_cfg
    rexec "ros2 pkg prefix cartographer_ros >/dev/null 2>&1" || { echo "cartographer not installed: carto.sh install"; exit 1; }
    rexec "pkill -f '[s]lam_toolbox_node'" >/dev/null 2>&1
    ekf_tf_off
    CFG=mentorpi_2d.lua; [ "$2" = noimu ] && CFG=mentorpi_2d_noimu.lua
    rbg "ros2 launch $RDIR/carto.launch.py config:=$CFG" carto
    echo "Cartographer ($CFG) starting"
    wait_topic /map 30 && echo "READY. drive: joy_teleop.py   view: smc.sh rviz   save: carto.sh save NAME"
    is_bg "$@" || rfg carto carto_stop
    ;;
  localize)
    [ -z "$2" ] && { echo "usage: carto.sh localize NAME"; exit 1; }
    hw_up || exit 1; push_cfg; ekf_tf_off
    carto_stop >/dev/null
    rbg "ros2 launch $RDIR/carto.launch.py load_state:=$MAPS/$2.pbstream" carto
    wait_topic /map 30 && echo "localizing on $2 -> RViz '2D Pose Estimate' to set robot pose"
    is_bg "$@" || rfg carto carto_stop
    ;;
  rviz)
    exec rviz2 -d "$HERE/rviz/slam.rviz"
    ;;
  save)
    [ -z "$2" ] && { echo "usage: carto.sh save NAME [--finish]"; exit 1; }
    rpush $CA/tools "$HERE/robot" save_map.sh
    ssh -n -o BatchMode=yes "$ROBOT" "docker exec -u ubuntu $C bash $CA/tools/save_map.sh $2 $3"
    mkdir -p "$HERE/maps"
    rpull "$MAPS/$2.*" "$HERE/maps" && ls -la "$HERE/maps/$2".*
    ;;
  stop)
    carto_stop
    ;;
  logs)
    rlog carto
    ;;
  *) sed -n '2,11p' "$0" ;;
esac
