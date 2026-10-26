#!/bin/bash
cd /home/bianbu/racecar || exit 3
echo "--- 时间（车上的钟）---"; date
echo "--- nav.sh ---"; sed -n '1,12p' nav.sh 2>/dev/null
echo "--- launch（去掉注释行）---"
for f in $(find src -maxdepth 4 -name 'Run_nav.launch.py' 2>/dev/null); do
  echo "[$f]"
  grep -nE "param_dir|nav_.*\.yaml|test_map" "$f" | grep -v '^[[:space:]]*#' | head -8
done
echo "--- go.py 的 csv 默认路径 ---"
grep -nE "DEFAULT_CSV_PATH" src/racecar/scripts/go.py 2>/dev/null
echo "--- 航点 csv ---"
ls -l $(grep -m1 -oE "/[^'\"]+\.csv" src/racecar/scripts/go.py 2>/dev/null) 2>/dev/null || echo "(还没有)"
echo "--- 车上地图 ---"
ls -l src/racecar/map/test_map.pgm src/racecar/map/test_map.yaml 2>/dev/null
md5sum src/racecar/map/test_map.pgm 2>/dev/null
echo "--- 地图页当前地图（.active_map）---"
if [ -f .active_map ]; then echo "当前: $(cat .active_map)"; else echo "(没有 .active_map，默认 test_map)"; fi
ls -1 src/racecar/map/*.yaml 2>/dev/null | sed 's#.*/##' | tail -12
echo "--- install 里的地图（软链就不用管）---"
ls -l install/racecar/share/racecar/map/test_map.pgm 2>/dev/null
echo "--- 进程 ---"
pgrep -af '[n]av\.sh|[g]o\.py|[R]un_nav|[R]un_car|[r]acecar_web|[p]ublisher_imu_node|[r]elay\.py' | head -20
echo "--- ROS 节点 ---"
. /opt/ros/humble/setup.bash 2>/dev/null; . install/setup.bash 2>/dev/null
timeout 10 ros2 node list 2>&1 | head -20
echo "--- 关键话题 ---"
timeout 8 ros2 topic list 2>/dev/null | grep -E "^/(scan|cmd_vel|car_cmd_vel|initialpose|amcl_pose|map)$"
echo "--- END ---"
