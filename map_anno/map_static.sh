#!/bin/bash
# 只把静态地图发到 /map，给 8088 地图页画图用（不导航、不开底盘）。
# 由控制台的「加载当前地图」动作启动。
# 用法: bash ~/racecar/map_static.sh [map.yaml]
#   不带参数时读工作区里的 .active_map（控制台地图页「设为当前」写的那份），
#   没有就回退 test_map。
cd "$(dirname "$0")" || exit 3
. /opt/ros/humble/setup.bash 2>/dev/null
. install/setup.bash 2>/dev/null
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_udp.xml

if [ -n "${1:-}" ]; then
  YAML="$1"
else
  MAP="$(cat .active_map 2>/dev/null | tr -d '[:space:]')"
  [ -n "$MAP" ] || MAP=test_map
  YAML="src/racecar/map/$MAP.yaml"
  [ -f "$YAML" ] || YAML="src/racecar/map/test_map.yaml"
fi
# 注意：脚本名里不能出现 map_server，否则 pkill -f 会把自己也杀了
pkill -f '[n]av2_map_server' 2>/dev/null
sleep 1
ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:="$YAML" -p use_sim_time:=false &
NODE=$!
sleep 6
ros2 lifecycle set /map_server configure >/dev/null 2>&1
ros2 lifecycle set /map_server activate >/dev/null 2>&1
echo "map_server 已加载 $YAML"
wait $NODE
