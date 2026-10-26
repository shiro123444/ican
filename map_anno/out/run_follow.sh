#!/bin/bash
cd /home/bianbu/racecar || exit 3
. /opt/ros/humble/setup.bash 2>/dev/null
. install/setup.bash 2>/dev/null || . install/local_setup.bash 2>/dev/null
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_udp.xml
exec python3 -u /tmp/waypoint_follower.py   --route /tmp/racecar_route.csv --params /tmp/car_params.json --vcruise 0.60 --vmax 0.60 --vmin 0.55 --look 1.2 --alpha-deadband 12 --steer-gain 0.6 --max-travel 1.5 --log-csv /tmp/follow.csv --status-file /tmp/follow_status.json
