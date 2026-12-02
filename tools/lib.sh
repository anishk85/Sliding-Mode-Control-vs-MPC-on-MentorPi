# shared helpers for MentorPi scripts (source me)
ROBOT=pi@192.168.149.1
C=MentorPi
# Private project folder = gocryptfs vault, only usable INSIDE the container while unlocked:
ENC=/home/ubuntu/shared/anish_enc   # encrypted store (host: /home/pi/docker/tmp/anish_enc) - unreadable without password
CA=/home/ubuntu/anish               # plaintext mount point (only while unlocked: mp.sh unlock)
RLOG=/tmp/anish_logs                # logs (non-private, inside container, cleared on reboot)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$HERE/env.sh" >/dev/null
HW_LAUNCH=/home/ubuntu/ros2_ws/src/slam/launch/include/robot.launch.py
SLAM_LAUNCH=/home/ubuntu/ros2_ws/src/slam/launch/include/slam_base.launch.py

rexec() { ssh -n -o BatchMode=yes "$ROBOT" "docker exec -u ubuntu -w /home/ubuntu $C bash -c 'export ROS_DOMAIN_ID=91 need_compile=False MACHINE_TYPE=MentorPi_Mecanum LIDAR_TYPE=MS200; unset ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION; source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/local_setup.bash 2>/dev/null; source ~/third_party_ros2/third_party_ws/install/local_setup.bash 2>/dev/null; [ -f $CA/ros2_ws/install/local_setup.bash ] && source $CA/ros2_ws/install/local_setup.bash 2>/dev/null; $*'" </dev/null; }   # light env (Hiwonder .robotrc sometimes hangs for minutes)
rbg()   { ssh -n -o BatchMode=yes "$ROBOT" "docker exec -d -u ubuntu -w /home/ubuntu $C /bin/zsh -c 'source ~/.zshrc >/dev/null 2>&1; mkdir -p $RLOG; $1 > $RLOG/$2.log 2>&1'"; }
rpgrep() { ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C pgrep -f '$1'" >/dev/null 2>&1; }

vault_open() { ssh -n -o BatchMode=yes "$ROBOT" "docker exec -u ubuntu $C mountpoint -q $CA" 2>/dev/null; }
need_vault() { vault_open || { echo "private folder LOCKED - run: mp.sh unlock"; exit 1; }; }

# copy laptop files INTO vault:  rpush DEST_DIR_IN_CONTAINER LOCAL_SRC_DIR name...   (names relative to SRC_DIR, dirs ok)
rpush() { local d="$1" src="$2"; shift 2; need_vault
  tar czf - --exclude=__pycache__ -C "$src" "$@" \
    | ssh -o BatchMode=yes "$ROBOT" "docker exec -i -u ubuntu $C bash -c 'mkdir -p $d && tar xzf - --warning=no-timestamp -C $d'"; }
# copy vault files to laptop:  rpull 'GLOB_IN_CONTAINER' LOCAL_DIR
rpull() { need_vault; mkdir -p "$2"
  ssh -n -o BatchMode=yes "$ROBOT" "docker exec -u ubuntu $C bash -c 'cd \$(dirname $1) && tar czf - \$(basename $1)'" | tar xzf - -C "$2"; }
rlog() { ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C tail -n ${2:-40} -f $RLOG/$1.log"; }

wait_robot() {
  echo -n "robot "; until ping -c1 -W1 192.168.149.1 >/dev/null 2>&1; do echo -n .; sleep 2; done
  until ssh -o BatchMode=yes -o ConnectTimeout=3 "$ROBOT" "docker exec $C true" 2>/dev/null; do echo -n .; sleep 3; done; echo " ok"
}

wait_topic() {  # wait_topic /odom 40
  echo -n "waiting $1 "
  for i in $(seq 1 "${2:-30}"); do
    timeout 4 ros2 topic list --no-daemon 2>/dev/null | grep -qx "$1" && { echo " ok"; return 0; }
    echo -n .; sleep 2
  done
  echo " TIMEOUT"; return 1
}

BATT_MIN_MV=7200
battery_ok() {  # prints voltage, fails if below BATT_MIN_MV (or unreadable)
  local mv
  mv=$(rexec "timeout 5 ros2 topic echo /ros_robot_controller/battery --once --field data" 2>/dev/null | grep -oE '^[0-9]+' | head -1)
  [ -z "$mv" ] && { echo "battery: unreadable (driver not up?)"; return 1; }
  echo "battery: ${mv} mV (min $BATT_MIN_MV)"
  [ "$mv" -ge "$BATT_MIN_MV" ] || { echo "BATTERY LOW - charge before driving (beeping/runaway risk)"; return 1; }
}

stop_all() {   # stop factory bringup + all ROS nodes in ONE robot call (Hiwonder ~/.stop_ros.sh kills its own shell and hangs)
  echo "  stopping old ROS processes on robot ..."
  timeout 10 ssh -n -o BatchMode=yes "$ROBOT" "sudo systemctl stop start_node.service" >/dev/null 2>&1
  timeout 20 ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C bash -c 'for p in [r]obot.launch.py [b]ringup.launch.py [c]arto.launch.py [s]mc.launch.py [n]av.launch.py [t]rack.launch.py [r]os_robot_controller [o]dom_publisher [o]radar_scan [e]kf_node [a]pply_calib [c]omplementary_filter [j]oystick_control [j]oy_node [r]obot_state_publisher [j]oint_state_publisher [s]tatic_transform_publisher [a]urora930 [c]artographer_ [i]nitpose_node [s]mc_node [s]mc_nav [s]mc_track [i]nit_pose; do pkill -9 -f \$p; done; exit 0'" >/dev/null 2>&1
  sleep 1
}

hw_up() {  # start hardware bringup (motors, odom/EKF, imu, lidar) unless already running
  wait_robot
  if rpgrep "robot.launch.py|slam.launch.py"; then
    echo "hardware already running"
  else
    echo "starting hardware bringup (stopping factory bringup + apps)"
    stop_all
    rbg "ros2 launch $HW_LAUNCH" hw
    echo "  hardware launching (8 s) ..."
    sleep 8   # Hiwonder joystick_control busy-loops at 100% CPU without a robot-side gamepad; we use the laptop DS4
    ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C pkill -9 -f '[j]oystick_control'; docker exec $C pkill -9 -f '[j]oy_node'" 2>/dev/null
  fi
  wait_topic /odom_raw 40 && wait_topic /scan_raw 20   # /odom_raw always exists (/odom dies when EKF is off)
}

# rfg NAME STOP_FUNCTION : stay in foreground showing robot log; Ctrl-C runs STOP_FUNCTION (stops it on robot)
# pass --bg to the calling command to skip this (old detached behaviour)
rfg() {
  local name="$1" stopf="$2"
  echo "--- live robot log: $name   (Ctrl-C here = stop $name on robot) ---"
  ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C bash -c 'tail -n 15 -F $RLOG/$name.log 2>/dev/null | grep --line-buffered -vE \"configuration_file_resolver|aurora|Queue waiting\"'" </dev/null &
  RFG_PID=$!
  trap "kill $RFG_PID 2>/dev/null; ssh -n -o BatchMode=yes $ROBOT \"docker exec $C pkill -f '[t]ail -n 15 -F $RLOG/$name.log'\" 2>/dev/null; echo; echo '[Ctrl-C] stopping $name on robot ...'; $stopf; exit 0" INT TERM
  wait $RFG_PID
}
is_bg() { [[ " $* " == *" --bg "* ]]; }
