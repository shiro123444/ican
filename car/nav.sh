#!/bin/bash
# nav.sh —— 车端导航总入口（web 里点「RF2O 导航」就是跑它）
#
# 顺序：
#   1. 准备 /tmp/fastdds_udp.xml（重启会清空，缺了 nav2 常常发现不到节点）
#   2. 读 src/racecar/config/tuning.json（预设切换会改它）
#   3. scan_delay（AMCL 吃 /scan_delayed）+ relay（/cmd_vel -> /car_cmd_vel）
#   4. Run_car.launch.py（驱动/雷达/IMU/RF2O）
#   5. 等 10 s，起 Run_nav_amcl_standalone.launch.py（没有就退回 Run_nav.launch.py）
#
# 退出（Ctrl+C / web 点停止）时把子进程一起收掉。

WS="$(cd "$(dirname "$0")" && pwd)"
cd "$WS" || exit 3

. /opt/ros/humble/setup.bash 2>/dev/null
. "$WS/install/setup.bash" 2>/dev/null || . "$WS/install/local_setup.bash" 2>/dev/null

# ---- 1. DDS 配置 ----
if [ ! -f /tmp/fastdds_udp.xml ] && [ -f "$WS/fastdds_udp.xml" ]; then
  cp "$WS/fastdds_udp.xml" /tmp/fastdds_udp.xml
  echo "[nav] 已从 $WS/fastdds_udp.xml 恢复 /tmp/fastdds_udp.xml"
fi
if [ -f /tmp/fastdds_udp.xml ]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_udp.xml
else
  echo "[nav] ⚠ 没有 /tmp/fastdds_udp.xml，nav2 可能发现不到节点"
fi

# ---- 2. tuning.json ----
CFG="$WS/src/racecar/config/tuning.json"
SCAN_DELAY=0.15
STEER_SCALE=1300
if [ -f "$CFG" ]; then
  read -r SCAN_DELAY STEER_SCALE <<<"$(python3 - "$CFG" <<'PY'
import json, sys
try:
    d = json.load(open(sys.argv[1], encoding="utf-8"))
except Exception:
    d = {}
print(float(d.get("scan_delay", 0.15)), float(d.get("navigation_steering_scale", 1300.0)))
PY
)"
fi
echo "[nav] tuning: scan_delay=${SCAN_DELAY}s steering_scale=${STEER_SCALE}"

# ---- 3. 辅助节点 ----
AUX=()
cleanup() {
  local p
  for p in "${AUX[@]}"; do
    kill -INT "$p" 2>/dev/null
  done
  sleep 0.3
  for p in "${AUX[@]}"; do
    kill -TERM "$p" 2>/dev/null
  done
  for p in "${CAR_PID:-}" "${NAV_PID:-}"; do
    [ -n "$p" ] && kill -INT "$p" 2>/dev/null
  done
  wait 2>/dev/null
  exit 0
}
trap cleanup SIGINT SIGTERM

if python3 -c "import sys; sys.exit(0 if float('$SCAN_DELAY') > 0 else 1)" 2>/dev/null; then
  if [ -f "$WS/scan_delay.py" ]; then
    python3 "$WS/scan_delay.py" --ros-args -p delay:="$SCAN_DELAY" &
    AUX+=($!)
    echo "[nav] scan_delay 已启动 pid=$!"
  elif [ -f "$WS/src/racecar/scripts/scan_delay.py" ]; then
    python3 "$WS/src/racecar/scripts/scan_delay.py" --ros-args -p delay:="$SCAN_DELAY" &
    AUX+=($!)
    echo "[nav] scan_delay 已启动（scripts 版）pid=$!"
  else
    echo "[nav] ⚠ 找不到 scan_delay.py，AMCL 会没有 /scan_delayed"
  fi
fi

if [ -f "$WS/relay.py" ] && ! pgrep -f "relay.py" >/dev/null 2>&1; then
  python3 "$WS/relay.py" --scale "$STEER_SCALE" --comp "$WS/nav_steer_comp.json" &
  AUX+=($!)
  echo "[nav] relay 已启动 pid=$!（转向补偿：$WS/nav_steer_comp.json）"
fi

# ---- 4. 底盘 + 传感器 ----
ros2 launch racecar Run_car.launch.py &
CAR_PID=$!
echo "[nav] Run_car.launch.py pid=$CAR_PID"

sleep 10

# ---- 5. Nav2 ----
if [ -f "$WS/src/racecar/launch/Run_nav_amcl_standalone.launch.py" ]; then
  NAV_LAUNCH="$WS/src/racecar/launch/Run_nav_amcl_standalone.launch.py"
else
  NAV_LAUNCH="racecar Run_nav.launch.py"
  echo "[nav] ⚠ 没有 Run_nav_amcl_standalone.launch.py，退回原厂 Run_nav.launch.py"
fi
if [[ "$NAV_LAUNCH" == *" " ]]; then
  ros2 launch $NAV_LAUNCH &
else
  ros2 launch "$NAV_LAUNCH" &
fi
NAV_PID=$!
echo "[nav] Nav2 pid=$NAV_PID（约 40-45 s 后就绪）"

wait
