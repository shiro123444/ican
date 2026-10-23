#!/bin/bash
# 起一个独立的 map_server，只给 8088 控制台画地图（nav2 不用）。
# 用法（车上）：bash ~/racecar/map_anno_map_server.sh   或者 pscp 到 /tmp 再 bash
cd /home/bianbu/racecar || exit 3
. /opt/ros/humble/setup.bash 2>/dev/null
. install/setup.bash 2>/dev/null
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_udp.xml

pkill -f '[n]av2_map_server' 2>/dev/null
sleep 1
rm -f /tmp/map_server.log
nohup ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:=/home/bianbu/racecar/src/racecar/map/test_map.yaml \
  -p use_sim_time:=false > /tmp/map_server.log 2>&1 < /dev/null &
sleep 6
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
sleep 2
ros2 topic info /map 2>/dev/null | head -4
tail -n 4 /tmp/map_server.log
