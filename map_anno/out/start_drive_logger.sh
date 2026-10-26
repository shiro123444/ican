#!/bin/bash
cd /home/bianbu/racecar || exit 3
. /opt/ros/humble/setup.bash 2>/dev/null
. install/setup.bash 2>/dev/null
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_udp.xml
pkill -f '[d]rive_logger.py' 2>/dev/null
sleep 1
rm -f /tmp/drive_log.csv /tmp/drive_log.out
setsid nohup python3 -u /tmp/drive_logger.py --sec 600 > /tmp/drive_log.out 2>&1 < /dev/null &
echo LOGGER_STARTED_$!
