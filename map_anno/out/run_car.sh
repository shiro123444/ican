#!/bin/bash
cd /home/bianbu/racecar || exit 3
. /opt/ros/humble/setup.bash
. install/setup.bash 2>/dev/null
exec ros2 launch racecar Run_car.launch.py
