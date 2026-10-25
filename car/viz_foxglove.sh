#!/bin/bash
# Foxglove WebSocket 桥（:8765），由 racecar_web.py 托管
#
# 默认只读：client_topic_whitelist=[]，浏览器客户端只能订阅、不能发布。
# 网页上打开「浏览器发布」后，脚本启动时读到授权，才不限制发布话题；
# 授权到期由服务端看门狗停掉/重启为只读。
set +u

DIR="${VIZ_DIR:-$HOME/.racecar-viz}"
WS_DIR="$HOME/foxglove_ws"
mkdir -p "$DIR"

if [ ! -f "$WS_DIR/install/setup.bash" ]; then
  echo "未安装 foxglove_bridge：$WS_DIR/install/setup.bash 不存在"
  exit 3
fi
if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "找不到 /opt/ros/humble/setup.bash"
  exit 3
fi

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS_DIR/install/setup.bash"

# 停掉手工/上一次启动的实例，避免端口冲突
pkill -f 'lib/foxglove_bridge/foxglove_bridge' 2>/dev/null || true
sleep 0.5

UNTIL="$(cat "$DIR/publish_until" 2>/dev/null || echo 0)"
NOW="$(date +%s)"
if [ "${UNTIL:-0}" -gt "$NOW" ] 2>/dev/null; then
  echo publish > "$DIR/foxglove_mode"
  echo "浏览器发布：允许（到 $(date -d "@$UNTIL" '+%H:%M:%S' 2>/dev/null || echo "$UNTIL")）"
  ARGS=(--ros-args -p port:=8765)
else
  echo readonly > "$DIR/foxglove_mode"
  echo "浏览器发布：禁止（只读）"
  ARGS=(--ros-args -p port:=8765 -p 'client_topic_whitelist:=["^$"]')
fi

ros2 run foxglove_bridge foxglove_bridge "${ARGS[@]}" &
PID=$!

cleanup() {
  pkill -f 'lib/foxglove_bridge/foxglove_bridge' 2>/dev/null || true
  kill "$PID" 2>/dev/null || true
  wait "$PID" 2>/dev/null || true
}
trap cleanup INT TERM EXIT

wait "$PID"
