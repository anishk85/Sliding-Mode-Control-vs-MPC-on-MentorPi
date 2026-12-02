#!/usr/bin/env bash
# Push project code into the PRIVATE (encrypted) folder on robot. Vault must be unlocked (mp.sh unlock).
# Layout in container ~/anish: cartographer/ tools/ ros2_ws/src/smc_controller maps/ telemetry/ bags/
# usage: deploy.sh [--no-build]
source "$(dirname "$0")/lib.sh"
wait_robot; need_vault
timeout 15 ssh -n -o BatchMode=yes "$ROBOT" "docker exec -u ubuntu $C mkdir -p $CA/cartographer $CA/tools $CA/ros2_ws/src $CA/maps $CA/telemetry $CA/bags"
rpush $CA/cartographer "$HERE/robot/cartographer" mentorpi_2d.lua mentorpi_2d_noimu.lua mentorpi_2d_localization.lua carto.launch.py initpose_node.py
rpush $CA/tools "$HERE/tools" odom_test.py ident.py
rpush $CA/tools "$HERE/robot" save_map.sh
rpush $CA/ros2_ws/src "$HERE/ros2_ws/src" smc_controller
echo "copied -> robot ~/anish (encrypted)"
if [ "$1" != "--no-build" ]; then
  echo "building on robot ..."
  # detached build + short polls (a held-open ssh to a colcon run sometimes never closes)
  timeout 10 ssh -n -o BatchMode=yes "$ROBOT" "docker exec -d -u ubuntu $C bash -c 'source /opt/ros/humble/setup.bash; cd $CA/ros2_ws && colcon build --symlink-install > /tmp/anish_logs/build.log 2>&1; echo BUILD_RC=\$? >> /tmp/anish_logs/build.log'"
  for i in $(seq 1 60); do
    sleep 2
    r=$(timeout 8 ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C grep -h BUILD_RC /tmp/anish_logs/build.log" 2>/dev/null)
    [ -n "$r" ] && break
  done
  timeout 8 ssh -n -o BatchMode=yes "$ROBOT" "docker exec $C grep -hE 'Summary|Failed|BUILD_RC' /tmp/anish_logs/build.log" 2>/dev/null
  [ "$r" = "BUILD_RC=0" ] && echo "build OK" || echo "BUILD FAILED or timed out - see: ssh pi@192.168.149.1 docker exec MentorPi cat /tmp/anish_logs/build.log"
fi
echo "deploy done."
