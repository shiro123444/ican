#!/bin/bash
cd /home/bianbu/racecar || exit 3
. /opt/ros/humble/setup.bash 2>/dev/null
. install/setup.bash 2>/dev/null || . install/local_setup.bash 2>/dev/null
exec python3 /tmp/relay.py
