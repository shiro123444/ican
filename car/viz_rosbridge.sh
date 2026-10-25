#!/bin/bash
# Rosbridge（:9090），由 racecar_web.py 托管
#
# rosbridge 无法按话题限制客户端发布，所以只有网页上「浏览器发布」授权
# 有效时才允许启动；授权到期由服务端看门狗停止。
set +u

DIR="${VIZ_DIR:-$HOME/.racecar-viz}"
mkdir -p "$DIR"

UNTIL="$(cat "$DIR/publish_until" 2>/dev/null || echo 0)"
NOW="$(date +%s)"
if [ "${UNTIL:-0}" -le "$NOW" ] 2>/dev/null; then
  echo "浏览器发布未授权：Rosbridge 允许客户端发布任意话题，"
  echo "请先在网页「可视化」页打开「浏览器发布」（10 分钟自动失效）。"
  exit 3
fi

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "找不到 /opt/ros/humble/setup.bash"
  exit 3
fi
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

# 停掉手工/上一次启动的实例，避免端口冲突
pkill -f rosbridge_websocket 2>/dev/null || true
pkill -f 'ros2 launch rosbridge_server' 2>/dev/null || true
sleep 0.5

ros2 launch rosbridge_server rosbridge_websocket_launch.xml &
PID=$!

cleanup() {
  pkill -f rosbridge_websocket 2>/dev/null || true
  pkill -f 'ros2 launch rosbridge_server' 2>/dev/null || true
  sleep 0.5
  pkill -9 -f rosbridge_websocket 2>/dev/null || true
  pkill -9 -f 'ros2 launch rosbridge_server' 2>/dev/null || true
  kill "$PID" 2>/dev/null || true
  wait "$PID" 2>/dev/null || true
}
trap cleanup INT TERM EXIT

wait "$PID"
