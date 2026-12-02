#!/usr/bin/env bash
# MentorPi control from laptop. Everything heavy runs ON the robot; laptop = rviz + teleop + commands.
# usage: mp.sh {status|slam|bringup|stop|logs|rviz|teleop|savemap NAME|maps|shell|s|watch}
#        mp.sh {vault-init|unlock|lock|vault}   private encrypted ~/anish folder
source "$(dirname "$0")/lib.sh"

case "$1" in
  status)
    ssh -n -o BatchMode=yes "$ROBOT" "systemctl is-active start_node.service; docker exec $C bash -c 'ps aux | grep -E \"ros2 launch|slam_toolbox|smc\" | grep -v grep | cut -c1-160'"
    ros2 daemon stop >/dev/null 2>&1; ros2 daemon start >/dev/null 2>&1; sleep 3
    echo "--- topics seen from laptop (domain $ROS_DOMAIN_ID)"; ros2 topic list | grep -E 'odom$|scan_raw|^/map$|controller/cmd_vel'
    ;;
  up)        # after robot reboot: wait for robot, start hardware + SLAM, verify
    echo -n "waiting for robot "; until ping -c1 -W1 192.168.149.1 >/dev/null 2>&1; do echo -n .; sleep 2; done; echo " ok"
    echo -n "waiting for container "; until ssh -o BatchMode=yes -o ConnectTimeout=3 "$ROBOT" "docker exec $C true" 2>/dev/null; do echo -n .; sleep 3; done; echo " ok"
    "$0" slam
    echo -n "waiting for topics "
    for i in $(seq 1 30); do
      sleep 2; echo -n .
      t=$(timeout 4 ros2 topic list --no-daemon 2>/dev/null)
      if grep -q '^/odom$' <<<"$t" && grep -q '^/scan_raw$' <<<"$t" && grep -q '^/map$' <<<"$t"; then
        echo " ok"; echo "READY: /odom /scan_raw /map up. Now: mp.sh rviz  |  mp.sh teleop"; exit 0
      fi
    done
    echo " TIMEOUT"; echo "check: mp.sh logs slam"; exit 1
    ;;
  hw)        # hardware only (motors, odom, imu, lidar); stays in terminal, Ctrl-C stops hardware
    hw_up || exit 1
    is_bg "$@" || rfg hw "stop_all; echo hardware stopped"
    ;;
  slam)      # stop default bringup, start bringup+slam_toolbox
    stop_all
    rbg "ros2 launch slam slam.launch.py" slam
    echo "SLAM starting on robot (slam_toolbox starts ~10 s after base). Log: mp.sh logs slam"
    ;;
  bringup)   # back to factory default bringup (no slam)
    stop_all
    ssh -n -o BatchMode=yes "$ROBOT" "sudo systemctl start start_node.service"
    echo "default bringup restarted"
    ;;
  stop)
    stop_all; echo "all ROS on robot stopped"
    ;;
  watch)     # what the ROBOT receives: cmd_vel in, motor rps out to board
    ssh -t "$ROBOT" "docker exec -it -u ubuntu $C /bin/zsh -c 'source ~/.zshrc >/dev/null 2>&1; \
      ros2 topic echo /controller/cmd_vel --csv & ros2 topic echo /ros_robot_controller/set_motor --flow-style; wait'"
    ;;
  vault-init)   # ONE TIME: create encrypted store, move existing ~/shared/anish into it, leave unlocked
    wait_robot
    ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C test -e $ENC/gocryptfs.conf" && { echo "vault already exists"; exit 1; }
    echo "Choose vault password. If forgotten, data is LOST (laptop backup: robot_backup/)."
    if [ -n "$VAULT_PASS" ]; then P1=$VAULT_PASS; P2=$VAULT_PASS; else read -rsp "password: " P1 </dev/tty; echo; read -rsp "again: " P2 </dev/tty; echo; fi
    [ "$P1" = "$P2" ] && [ ${#P1} -ge 6 ] || { echo "mismatch or < 6 chars"; exit 1; }
    printf '%s' "$P1" | ssh -o BatchMode=yes "$ROBOT" "docker exec -i -u ubuntu $C bash -c '
      set -e; umask 077; PF=\$(mktemp); cat > \$PF; trap \"rm -f \$PF\" EXIT
      mkdir -p $ENC && gocryptfs -init -q -passfile \$PF $ENC </dev/null >/dev/null 2>&1
      [ -L $CA ] && rm $CA; mkdir -p $CA
      gocryptfs -q -passfile \$PF $ENC $CA </dev/null >/dev/null 2>&1
      mountpoint -q $CA || { echo MOUNT FAILED; exit 1; }
      if [ -d /home/ubuntu/shared/anish ]; then
        cp -a /home/ubuntu/shared/anish/. $CA/
        a=\$(find /home/ubuntu/shared/anish | wc -l); b=\$(find $CA | wc -l)
        echo \"copied \$b of \$a entries\"
        if [ \"\$a\" = \"\$b\" ]; then rm -rf /home/ubuntu/shared/anish; echo \"plaintext copy removed\"; else echo \"COUNT MISMATCH - plaintext kept\"; fi
      fi
      echo \"vault ready + UNLOCKED at ~/anish\"'"
    unset P1 P2
    ssh -n -o BatchMode=yes "$ROBOT" "rm -f /home/pi/anish"
    ;;
  unlock)
    wait_robot
    if vault_open; then echo "already unlocked"; exit 0; fi
    if [ -n "$VAULT_PASS" ]; then P1=$VAULT_PASS; else read -rsp "vault password: " P1 </dev/tty; echo; fi
    printf '%s' "$P1" | ssh -o BatchMode=yes "$ROBOT" "docker exec -i -u ubuntu $C bash -c '
      umask 077; PF=\$(mktemp); cat > \$PF; trap \"rm -f \$PF\" EXIT
      [ -L $CA ] && rm $CA; mkdir -p $CA
      gocryptfs -q -passfile \$PF $ENC $CA </dev/null >/dev/null 2>&1'"
    unset P1
    vault_open && echo "unlocked: ~/anish" || echo "WRONG PASSWORD or mount failed"
    ;;
  lock)
    ssh -n -o BatchMode=yes "$ROBOT" "docker exec -u ubuntu $C bash -c 'fusermount -u $CA 2>/dev/null || { echo \"busy (something running from ~/anish) - lazy unmount\"; fusermount -uz $CA; }'"
    vault_open && echo "STILL OPEN" || echo "locked"
    ;;
  vault)
    vault_open && echo "unlocked (readable by anyone logged in as pi while open)" || echo "locked"
    ;;
  lidar)     # restart ONLY the lidar driver (after USB drop / "Queue waiting for data: scan")
    ssh -n -o BatchMode=yes "$ROBOT" "docker exec -u ubuntu $C bash -c 'source ~/ros2_ws/.robotrc >/dev/null 2>&1; P=\$(pgrep -f \"[o]radar_lidar/lib/oradar_lidar/oradar_scan\"); [ -z \"\$P\" ] && { echo \"lidar driver not running - start hardware\"; exit 1; }; CMD=\$(tr \"\\\\0\" \" \" < /proc/\$P/cmdline); kill \$P; sleep 1; setsid nohup \$CMD > $RLOG/lidar.log 2>&1 < /dev/null & sleep 6; grep -m1 -iE \"succ|error|fail\" $RLOG/lidar.log'"
    rexec "timeout 6 ros2 topic hz /scan_raw 2>/dev/null | grep -m1 average || echo 'NO SCANS - check lidar USB cable'"
    ;;
  killall)   # stop EVERYTHING: all ROS on robot (hardware, Cartographer, SMC, bags, log viewers) + laptop tools
    echo "robot: sending stop + killing all ROS ..."
    timeout 5 ros2 topic pub --times 3 /smc/estop std_msgs/msg/Empty >/dev/null 2>&1
    stop_all
    for p in "[r]os2 bag record" "[t]ail -n" "[r]os2 launch" "[r]os2 topic" "[r]os2 run"; do
      timeout 8 ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C pkill -9 -f '$p'" >/dev/null 2>&1
    done
    echo "laptop: closing teleop / rviz / log viewers ..."
    pkill -f "[j]oy_teleop.py" 2>/dev/null; pkill -f "tools/[t]eleop.py" 2>/dev/null; pkill -x rviz2 2>/dev/null
    pkill -f "[d]ocker exec MentorPi bash -c tail" 2>/dev/null
    left=$(timeout 10 ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C bash -c 'ps -eo stat,cmd | grep -E \"[r]os_robot_controller|[o]radar_scan|[c]artographer_node|[s]mc_node|[o]dom_publisher\" | grep -vc ^Z'" 2>/dev/null)
    echo "done. ROS processes left on robot: ${left:-?} (0 = clean; <defunct> zombies are harmless)"
    ;;
  noboot)    # disable factory bringup at boot (so driver doesn't send motor type)
    ssh -n -o BatchMode=yes "$ROBOT" "sudo systemctl disable start_node.service" && echo "boot bringup DISABLED (re-enable: mp.sh boot)"
    ;;
  boot)
    ssh -n -o BatchMode=yes "$ROBOT" "sudo systemctl enable start_node.service" && echo "boot bringup enabled"
    ;;
  logs)
    rlog "${2:-hw}" "${3:-40}"
    ;;
  rviz)
    rviz2 -d "$HERE/rviz/slam.rviz"
    ;;
  teleop)    # hold-to-move, s/space stop, slow defaults
    python3 "$HERE/tools/teleop.py"
    ;;
  s|halt)    # emergency stop from any terminal: kills SMC run + zero velocity
    timeout 3 ros2 topic pub --times 5 /smc/estop std_msgs/msg/Empty >/dev/null 2>&1 &
    timeout 2 ros2 topic pub -r 20 /controller/cmd_vel geometry_msgs/msg/Twist '{}' >/dev/null 2>&1
    echo "STOP sent (SMC e-stop + zero cmd)"
    ;;
  savemap)
    [ -z "$2" ] && { echo "usage: mp.sh savemap NAME"; exit 1; }
    rexec "ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/slam/maps/$2 --ros-args -p map_subscribe_transient_local:=true"
    mkdir -p "$HERE/maps"
    ssh -n -o BatchMode=yes "$ROBOT" "docker cp $C:/home/ubuntu/ros2_ws/src/slam/maps/$2.pgm /tmp/ && docker cp $C:/home/ubuntu/ros2_ws/src/slam/maps/$2.yaml /tmp/"
    scp -q "$ROBOT:/tmp/$2.pgm" "$ROBOT:/tmp/$2.yaml" "$HERE/maps/" && echo "map saved on robot + copied to $HERE/maps/$2.*"
    ;;
  maps)
    rexec "ls ~/ros2_ws/src/slam/maps"
    ;;
  shell)
    ssh -t "$ROBOT" "docker exec -it -u ubuntu -w /home/ubuntu $C /bin/zsh"
    ;;
  *)
    sed -n '2,3p' "$0"
    ;;
esac
