#!/bin/bash
cd /home/bianbu/racecar || exit 3
. /opt/ros/humble/setup.bash 2>/dev/null
. install/setup.bash 2>/dev/null || . install/local_setup.bash 2>/dev/null
echo "[go] cwd=$(pwd) csv=$(wc -l < out_test.csv 2>/dev/null) 行"
exec ros2 run racecar go.py
