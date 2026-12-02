#!/usr/bin/env bash
# Find correct motor type for STM32 board speed loop.
# For each type: stop ROS, set type, hold target speed 0 for 20 s. You nudge ONE wheel by hand.
#   correct type -> wheel resists / brakes back to rest
#   wrong type   -> wheel runs away (positive feedback). Hold it / power off, then answer.
# WHEELS OFF GROUND. Hand on power switch.
# usage: motor_type_test.sh [types...]   default: 0 1 2 3
#   0=JGB520  1=JGB37  2=JGB27(current default)  3=JGB528
#   none = send no type (firmware default). Only meaningful right after a power cycle
#          with boot bringup disabled: mp.sh noboot, reboot, test none, mp.sh boot
source "$(dirname "$0")/lib.sh"
TYPES=${*:-none}   # WARNING: any numeric type stays in board RAM until power-off (0 and 2 = runaway on this board)
read -rp "Wheels OFF the ground and hand on power switch? type yes: " a; [ "$a" = yes ] || exit 1

echo "stopping ROS on robot (needs exclusive serial port)"
stop_all

for t in $TYPES; do
  echo
  echo "=== motor type $t : holding speed 0 for 20 s -> nudge ONE wheel gently now"
  ssh -o BatchMode=yes "$ROBOT" "docker exec -u ubuntu -w /home/ubuntu/ros2_ws/src/driver/ros_robot_controller $C python3 -c '
import time
from ros_robot_controller.ros_robot_controller_sdk import Board
b = Board()
b.enable_reception()
if \"$t\" != \"none\":
    for _ in range(2):
        b.set_motor_type(int(\"$t\")); time.sleep(0.1)
        b.set_battery_level(0x1af4); time.sleep(0.1)
print(\"  DRIVE: all motors 0.5 rps for 2 s - do wheels spin?\", flush=True)
t0 = time.time()
while time.time() - t0 < 2:
    b.set_motor_speed([[1, 0.5], [2, 0.5], [3, 0.5], [4, 0.5]]); time.sleep(0.1)
print(\"  HOLD 0 for 15 s - wheels should stop; NUDGE one wheel - does it brake?\", flush=True)
t0 = time.time()
while time.time() - t0 < 15:
    b.set_motor_speed([[1, 0], [2, 0], [3, 0], [4, 0]]); time.sleep(0.1)
print(\"type $t done\")
'"
  read -rp "type $t -> drove? (y/n), stopped after? (y/n), nudge: brake or runaway? : " ans
  echo "motor_type $t: $ans" | tee -a "$HERE/motor_type_results.txt"
  read -rp "if a wheel is still spinning: power-cycle robot now, then press enter (or enter if fine): " _
  wait_robot >/dev/null
done
echo; echo "results: $HERE/motor_type_results.txt"
echo "restore normal driver: teleop.sh or mapping.sh start (driver resets type to 2 on start)"
