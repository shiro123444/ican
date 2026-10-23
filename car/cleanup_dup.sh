#!/bin/bash
# 清理重复的建图 / 驱动进程，只留一套，避免 /map、/scan、/car_cmd_vel 被多个发布者抢
source /opt/ros/humble/setup.bash 2>/dev/null
source /home/bianbu/racecar/install/setup.bash 2>/dev/null

kill_pat() {
  local pat="$1"
  local pids
  pids=$(pgrep -f "$pat" 2>/dev/null || true)
  [ -z "$pids" ] && return
  echo "  kill -9 [$pat] -> $(echo $pids | tr '\n' ' ')"
  kill -9 $pids 2>/dev/null || true
}

echo "=== 1) 停掉所有 SLAM（cartographer / gmapping / slam_toolbox） ==="
kill_pat "cartographer[.]sh"
kill_pat "Run_cartographer_mapping[.]launch[.]py"
kill_pat "cartographer_node"
kill_pat "cartographer_occupancy_grid_node"
kill_pat "slam_gmapping"
kill_pat "gmapping[.]launch[.]py"
kill_pat "gmapping[.]sh"
kill_pat "slam_toolbox"
sleep 2

echo "=== 2) 停掉重复的底盘 / 雷达 / IMU 驱动（稍后用 car.sh 重新起一套） ==="
kill_pat "racecar_driver_node"
kill_pat "lslidar_driver_node"
kill_pat "publisher_imu_node"
kill_pat "rf2o_laser_odometry"
kill_pat "Run_car[.]launch[.]py"
kill_pat "car[.]sh"
sleep 3

echo "=== 3) 还剩什么 ==="
pgrep -af "cartographer|gmapping|racecar_driver|lslidar|publisher_imu|rf2o|Run_car" | grep -v pgrep || echo "  （已清空）"
echo "=== 4) 负载（清理后应该明显下降） ==="
uptime
