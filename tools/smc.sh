#!/usr/bin/env bash
# SMC experiments on robot (needs: mp.sh unlock, carto.sh localize lab1 or carto.sh start).
# usage: smc.sh deploy                      push + build smc_controller into ~/anish
#        smc.sh load [k:=v ...] [--bg]      start node (idle), stays in terminal; Ctrl-C = e-stop + unload. args: controller:=smc|pi traj:=figure8|circle|square|line
#                                           size:=0.5 period:=30.0 heading:=fixed|tangent laps:=2.0 run_name:=x
#        smc.sh write ANISH [letter_h:=0.5]  write text on the floor (then: smc.sh navgo)
#        smc.sh nav [k:=v]                  SMC + automatic relocalization + A* return + CBF; navgo / navstop
#        smc.sh track [k:=v]                CONTROLLER-ONLY disturbance test (no A*/rejoin); trackgo / trackstop
#        smc.sh navpause / navresume        optional operator hold/resume (not needed for automatic recovery)
#        smc.sh go                          begin trajectory from CURRENT pose
#        smc.sh stop                        stop trajectory (node stays loaded)
#        smc.sh estop                       emergency stop (also: joystick CIRCLE, mp.sh s)
#        smc.sh unload                      kill node
#        smc.sh logs                        live node log
#        smc.sh pull                        copy run CSVs -> laptop runs/
#        smc.sh plot [run.csv ...]          plots + metrics (default: latest run)
#        smc.sh ident                       step test (robot moves <=0.3 m, returns) -> recommended ff_gain/delay_comp
#        smc.sh rviz                        map + robot + green reference + red actual path + yellow target
source "$(dirname "$0")/lib.sh"
RUNS="$HERE/runs"
smc_stop() {
  rexec "ros2 topic pub --times 3 /smc/estop std_msgs/msg/Empty; ros2 topic pub --times 3 /controller/cmd_vel geometry_msgs/msg/Twist" >/dev/null 2>&1
  timeout 10 ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C pkill -INT -f '[s]mc.launch.py'" >/dev/null 2>&1
  sleep 1
  timeout 10 ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C pkill -9 -f '[s]mc_node'" >/dev/null 2>&1
  echo "SMC e-stopped + unloaded"
}

case "$1" in
  deploy)
    "$HERE/tools/deploy.sh"
    ;;
  load)
    shift; need_vault
    rexec "ros2 node list 2>/dev/null | grep -q smc_controller" && { echo "already loaded (smc.sh unload first)"; exit 1; }
    rexec "ros2 node list 2>/dev/null | grep -q smc_nav" && { echo "navigation already loaded; close its terminal first"; exit 1; }
    rexec "ros2 node list 2>/dev/null | grep -q carto_initpose" || { echo "Frozen-map localization required: carto.sh localize lab1"; exit 1; }
    ARGS=$(echo " $* " | sed 's/ --bg / /')
    rbg "source $CA/ros2_ws/install/setup.zsh; ros2 launch smc_controller smc.launch.py $ARGS" smc
    sleep 4
    echo "loaded. robot on floor, ~2 m clear -> in ANOTHER terminal: smc.sh go"
    is_bg "$@" || rfg smc smc_stop
    ;;
  nav)      # SMC + A* rejoin + recoveries + CBF (obstacles / pushes). stays open, Ctrl-C = e-stop + unload
    shift; need_vault
    rexec "ros2 node list 2>/dev/null | grep -Eq 'smc_nav|smc_controller|smc_track'" && { echo "a controller is already loaded; close its terminal first (clean restart: mp.sh killall)"; exit 1; }
    rexec "ros2 node list 2>/dev/null | grep -q carto_initpose" || { echo "Frozen-map localization required: carto.sh localize lab1"; exit 1; }
    ARGS=$(echo " $* " | sed 's/ --bg / /')
    if timeout 10 ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C pgrep -f 'lib/smc_controller/[s]mc_nav'" >/dev/null 2>&1; then
      echo "smc_nav already running -> unloading it first (only ONE controller may drive)"
      timeout 10 ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C pkill -INT -f '[n]av.launch.py'" >/dev/null 2>&1; sleep 1
      timeout 10 ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C pkill -9 -f 'lib/smc_controller/[s]mc_nav'" >/dev/null 2>&1; sleep 1
    fi
    rbg "source $CA/ros2_ws/install/setup.zsh; ros2 launch smc_controller nav.launch.py $ARGS" nav
    sleep 4; echo "loaded smc_nav. -> in ANOTHER terminal: smc.sh navgo"
    nav_stop() {
      rexec "ros2 topic pub --times 3 /smc/estop std_msgs/msg/Empty; ros2 topic pub --times 3 /controller/cmd_vel geometry_msgs/msg/Twist" >/dev/null 2>&1
      timeout 10 ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C pkill -INT -f '[n]av.launch.py'" >/dev/null 2>&1; sleep 1
      timeout 10 ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C pkill -9 -f 'lib/smc_controller/[s]mc_nav'" >/dev/null 2>&1; echo "smc_nav e-stopped + unloaded"; }
    is_bg "$@" || rfg nav nav_stop
    ;;
  track)    # CONTROLLER-ONLY disturbance tests: no A* / rejoin / auto-recovery (CBF safety on). Ctrl-C = e-stop + unload
    shift; need_vault
    rexec "ros2 node list 2>/dev/null | grep -Eq 'smc_nav|smc_controller|smc_track'" && { echo "a controller is already loaded; close its terminal first (clean restart: mp.sh killall)"; exit 1; }
    rexec "ros2 node list 2>/dev/null | grep -q carto_initpose" || { echo "Frozen-map localization required: carto.sh localize lab1"; exit 1; }
    ARGS=$(echo " $* " | sed 's/ --bg / /')
    rbg "source $CA/ros2_ws/install/setup.zsh; ros2 launch smc_controller track.launch.py $ARGS" track
    sleep 4; echo "loaded smc_track (controller only). -> in ANOTHER terminal: smc.sh trackgo"
    track_stop() {
      rexec "ros2 topic pub --times 3 /smc/estop std_msgs/msg/Empty; ros2 topic pub --times 3 /controller/cmd_vel geometry_msgs/msg/Twist" >/dev/null 2>&1
      timeout 10 ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C pkill -INT -f '[t]rack.launch.py'" >/dev/null 2>&1; sleep 1
      timeout 10 ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C pkill -9 -f 'lib/smc_controller/[s]mc_track'" >/dev/null 2>&1; echo "smc_track e-stopped + unloaded"; }
    is_bg "$@" || rfg track track_stop
    ;;
  trackgo)
    rexec "ros2 service list 2>/dev/null | grep -q '^/smc_track/start'" || { echo "/smc_track not loaded (smc_nav (nav/write) is loaded? use: smc.sh navgo)"; exit 1; }
    rexec "timeout 20 ros2 service call /smc_track/start std_srvs/srv/Trigger" | grep -E "success|message" || echo "no answer from /smc_track/start within 20 s"
    ;;
  trackstop)
    rexec "ros2 service call /smc_track/stop std_srvs/srv/Trigger" | grep -E "success|message"
    ;;
  write)    # write TEXT on the floor: ./smc.sh write ANISH [letter_h:=0.5]   (stays open, Ctrl-C = e-stop)
    shift; TXT="${1:-ANISH}"; shift
    exec "$0" nav "text:='$TXT'" "$@"
    ;;
  navgo)
    rexec "ros2 service list 2>/dev/null | grep -q '^/smc_nav/start'" || { echo "/smc_nav not loaded (smc_track is loaded? use: smc.sh trackgo)"; exit 1; }
    rexec "timeout 20 ros2 service call /smc_nav/start std_srvs/srv/Trigger" | grep -E "success|message" || echo "no answer from /smc_nav/start within 20 s"
    ;;
  navstop)
    rexec "ros2 service call /smc_nav/stop std_srvs/srv/Trigger" | grep -E "success|message"
    ;;
  navpause)
    rexec "ros2 service call /smc_nav/pause std_srvs/srv/Trigger" | grep -E "success|message"
    ;;
  navresume)
    rexec "ros2 service call /smc_nav/resume std_srvs/srv/Trigger" | grep -E "success|message"
    ;;
  navhealth)
    rexec "ros2 topic echo /smc_nav/localization std_msgs/msg/String"
    ;;
  go)
    rexec "ros2 service call /smc_controller/start std_srvs/srv/Trigger" | grep -E "success|message"
    ;;
  stop)
    rexec "ros2 service call /smc_controller/stop std_srvs/srv/Trigger" | grep -E "success|message"
    ;;
  estop)
    rexec "ros2 topic pub --times 5 /smc/estop std_msgs/msg/Empty; ros2 topic pub --times 5 /controller/cmd_vel geometry_msgs/msg/Twist" >/dev/null 2>&1
    echo "E-STOP sent"
    ;;
  unload)
    smc_stop
    ;;
  logs)
    rlog smc 40
    ;;
  ident)
    need_vault
    rexec "ros2 node list 2>/dev/null | grep -q cartographer_node" || { echo "Cartographer not running: carto.sh localize lab1"; exit 1; }
    rpush $CA/tools "$HERE/tools" ident.py
    echo "robot on floor, ~0.5 m clear all around. CIRCLE / mp.sh s aborts. ~45 s"
    ssh -t "$ROBOT" "docker exec -it -u ubuntu $C /bin/zsh -c 'source ~/.zshrc >/dev/null 2>&1; python3 $CA/tools/ident.py'"
    "$0" pull >/dev/null
    f=$(ls -t "$RUNS"/ident_*.csv | head -1); echo "== $f"; python3 "$HERE/tools/analyze_ident.py" "$f"
    ;;
  rviz)
    exec rviz2 -d "$HERE/rviz/smc.rviz"
    ;;
  pull)
    rpull "$CA/runs" "$HERE" && ls -t "$RUNS" | head
    ;;
  plot)
    shift
    [ $# -eq 0 ] && { "$0" pull >/dev/null; set -- "$(ls -t "$RUNS"/*.csv | head -1)"; }
    python3 "$HERE/tools/plot_smc.py" "$@"
    ;;
  *) sed -n '2,15p' "$0" ;;
esac
