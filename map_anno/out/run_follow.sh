#!/bin/bash
cd /home/bianbu/racecar || exit 3
. /opt/ros/humble/setup.bash 2>/dev/null
. install/setup.bash 2>/dev/null || . install/local_setup.bash 2>/dev/null
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_udp.xml
exec python3 -u /tmp/waypoint_follower.py   --route /tmp/racecar_route.csv --params /tmp/car_params.json --dry --max-time 8 --log-csv /tmp/follow.csv --status-file /tmp/follow_status.json
