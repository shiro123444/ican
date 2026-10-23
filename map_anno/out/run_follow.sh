#!/bin/bash
cd /home/bianbu/racecar || exit 3
. /opt/ros/humble/setup.bash 2>/dev/null
. install/setup.bash 2>/dev/null || . install/local_setup.bash 2>/dev/null
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_udp.xml
exec python3 -u /tmp/path_follower.py --route /home/bianbu/racecar/src/racecar/scripts/out_test.csv --dry --start-tol 0 --max-time 8 --log-csv /tmp/follow.csv
