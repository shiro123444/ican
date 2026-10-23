#!/bin/bash
cd /home/bianbu/racecar || exit 3
. /opt/ros/humble/setup.bash
. install/setup.bash 2>/dev/null
exec ros2 run slam_toolbox localization_slam_toolbox_node --ros-args --params-file /tmp/slam_loc.yaml
