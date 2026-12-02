#!/usr/bin/env bash
# Per-wheel motor test. ROBOT WHEELS MUST BE OFF THE GROUND.
# Spins one motor slowly for 1 s, then commands 0 for 2 s. Watch: does that wheel stop?
# usage: wheel_test.sh [rps]   (default 0.3 rev/s ~ 6 cm/s)
source "$(dirname "$0")/lib.sh"
RPS=${1:-0.3}
TOPIC=/ros_robot_controller/set_motor
TYPE=ros_robot_controller_msgs/msg/MotorsState
zero='{data: [{id: 1, rps: 0.0}, {id: 2, rps: 0.0}, {id: 3, rps: 0.0}, {id: 4, rps: 0.0}]}'

battery_ok || { echo "(continuing anyway, board alarm threshold is 6.9 V)"; }
read -rp "Wheels OFF the ground? type yes: " a; [ "$a" = yes ] || exit 1
trap 'rexec "timeout 2 ros2 topic pub -r 20 $TOPIC $TYPE \"$zero\" >/dev/null 2>&1"; echo; echo "zeroed all motors"' EXIT

for id in 1 2 3 4; do
  echo
  echo "=== motor $id: +$RPS rps for 1 s, then 0"
  rexec "timeout 1 ros2 topic pub -r 20 $TOPIC $TYPE \"{data: [{id: $id, rps: $RPS}]}\" >/dev/null 2>&1; timeout 2 ros2 topic pub -r 20 $TOPIC $TYPE \"$zero\" >/dev/null 2>&1"
  read -rp "motor $id -> which wheel moved (FL/FR/RL/RR), direction (fwd/back), stopped? (y/n): " ans
  echo "motor $id: $ans" | tee -a "$HERE/wheel_test_results.txt"
done
echo; echo "results saved: $HERE/wheel_test_results.txt"
