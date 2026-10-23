#!/bin/bash
cd /home/bianbu/racecar || exit 3
. /opt/ros/humble/setup.bash
. install/setup.bash 2>/dev/null || . install/local_setup.bash 2>/dev/null
echo "[run_nav] ros2=$(command -v ros2)"
exec bash nav.sh
