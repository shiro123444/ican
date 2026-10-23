#!/bin/bash
cd /home/bianbu/racecar || exit 3
. /opt/ros/humble/setup.bash
. install/setup.bash 2>/dev/null
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_udp.xml
exec python3 /tmp/map_localizer.py --map /home/bianbu/racecar/src/racecar/map/test_map.yaml --start=-6.980,4.846,-35.073 --rate 3.0
