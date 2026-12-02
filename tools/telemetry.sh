#!/usr/bin/env bash
# Odom / fusion telemetry. Test script runs ON robot; results pulled to laptop.
# usage: telemetry.sh test {static|push|line|strafe|rotate|square} [--speed 0.1] [--force]
#        telemetry.sh bag start NAME | bag stop      full rosbag on robot (all sensors)
#        telemetry.sh pull                           copy robot ~/anish/telemetry + bags -> laptop
#        telemetry.sh analyze FILE.csv               plots + error table
#        telemetry.sh ekf                            show what robot EKF fuses
source "$(dirname "$0")/lib.sh"
DATA="$HERE/telemetry"
BAG_TOPICS="/odom /odom_raw /odom_rf2o /imu /imu_corrected /ros_robot_controller/imu_raw /scan_raw /controller/cmd_vel /ros_robot_controller/set_motor /ros_robot_controller/battery /tf /tf_static"

case "$1" in
  test)
    shift
    hw_up || exit 1
    rpush $CA/tools "$HERE/tools" odom_test.py
    if ! rpgrep "rf2o"; then
      echo "starting rf2o laser odometry on robot (for comparison)"
      rbg "ros2 launch /home/ubuntu/ros2_ws/src/driver/controller/launch/rf2o_laser_odometry.launch.py" rf2o
      sleep 5
    fi
    ssh -t "$ROBOT" "docker exec -it -u ubuntu -w /home/ubuntu $C /bin/zsh -c 'source ~/.zshrc >/dev/null 2>&1; python3 $CA/tools/odom_test.py $*'"
    "$0" pull
    f=$(ls -t "$DATA"/*.csv 2>/dev/null | head -1); [ -n "$f" ] && python3 "$HERE/tools/analyze_odom.py" "$f"
    ;;
  bag)
    if [ "$2" = start ]; then
      rbg "mkdir -p $CA/bags && ros2 bag record -o $CA/bags/${3:-run_$(date +%H%M%S)} $BAG_TOPICS" bag
      echo "bag recording on robot -> ~/anish/bags/${3}"
    else
      ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C pkill -INT -f 'ros2 bag record'"; echo "bag stopped"
    fi
    ;;
  pull)
    mkdir -p "$DATA"
    rpull "$CA/telemetry" "$DATA" 2>/dev/null; rpull "$CA/bags" "$DATA" 2>/dev/null
    echo "pulled -> $DATA"; ls -t "$DATA" | head
    ;;
  analyze)
    python3 "$HERE/tools/analyze_odom.py" "$2"
    ;;
  ekf)
    rexec "grep -vE \"^\\s*#|^\\s*\$\" ~/ros2_ws/src/driver/controller/config/ekf.yaml | grep -E \"odom[0-9]|imu[0-9]|frame|frequency|two_d\""
    ;;
  *) sed -n '2,8p' "$0" ;;
esac
