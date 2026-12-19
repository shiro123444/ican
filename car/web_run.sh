#!/bin/bash
# Both the manual launcher and systemd use the same foreground process.
cd "$(dirname "$0")" || exit 1
source /opt/ros/humble/setup.bash 2>/dev/null
source install/setup.bash 2>/dev/null
exec python3 -X faulthandler -u racecar_web.py --workspace "$PWD" "$@"
