#!/usr/bin/env bash
# Start robot hardware bringup (if not running) then safe keyboard teleop.
# usage: teleop.sh            -> bringup + battery check + teleop
#        teleop.sh --no-hw    -> battery check + teleop only
#        teleop.sh --force    -> skip battery check (not recommended)
source "$(dirname "$0")/lib.sh"
[[ " $* " != *" --no-hw "* ]] && { hw_up || { echo "hardware not up, check: ssh $ROBOT tail ~/anish/logs/hw.log"; exit 1; }; }
[[ " $* " != *" --force "* ]] && { battery_ok || exit 1; }
exec python3 "$HERE/tools/teleop.py"
