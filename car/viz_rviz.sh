#!/bin/bash
# 真实 RViz2 + noVNC（由 racecar_web.py 托管）
#
# Xvfb（虚拟 X）里跑 rviz2，x11vnc 把画面转成 VNC，并自带 HTTP + WebSocket，
# 浏览器打开 http://<车IP>:6080/vnc.html 就能直接操作原版 RViz2。
#
# 只读可视化：RViz2 本身不会动车，但界面里的 2D Goal Pose / Publish Point
# 等工具会往 ROS 发话题，用之前先确认。
set +u

WS="$(cd "$(dirname "$0")" && pwd)"
DIR="${VIZ_DIR:-$HOME/.racecar-viz}"
DISP=":99"
RES="${VIZ_RES:-1280x800}"
PORT_VNC=5900
PORT_WEB=6080

mkdir -p "$DIR"

need() {
  command -v "$1" >/dev/null 2>&1 || {
    echo "缺少 $1：sudo apt install -y xvfb x11vnc novnc"
    exit 3
  }
}
need Xvfb
need x11vnc
[ -d /usr/share/novnc ] || { echo "缺少 noVNC 静态文件：sudo apt install -y novnc"; exit 3; }

# 已经在跑的旧实例先停掉（网页开关要能接管手工启动的实例）
pkill -x rviz2 2>/dev/null || true
pkill -x x11vnc 2>/dev/null || true
pkill -f "Xvfb $DISP" 2>/dev/null || true
sleep 1
rm -f "/tmp/.X${DISP#:}-lock" 2>/dev/null || true

# 从出厂配置生成一份：10fps、地图 transient local、视角跟随 base_footprint
if [ ! -s "$DIR/racecar.rviz" ]; then
  SRC="$WS/src/racecar/rviz/racecar_cartographer.rviz"
  [ -f "$SRC" ] || SRC="$WS/src/racecar/rviz/navigation.rviz"
  [ -f "$SRC" ] || { echo "找不到 RViz 配置（$WS/src/racecar/rviz/*.rviz）"; exit 4; }
  sed 's/Frame Rate: 30/Frame Rate: 10/' "$SRC" > "$DIR/racecar.rviz"
  python3 - "$DIR/racecar.rviz" <<'PY'
import sys
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
s = s.replace("X: 0.1653742790222168", "X: 0")
s = s.replace("Y: 0.2853081524372101", "Y: 0")
s = s.replace("Scale: 187.66403198242188", "Scale: 50")
s = s.replace("      Target Frame: <Fixed Frame>",
              "      Target Frame: base_footprint")
i = s.find("Class: rviz_default_plugins/Map")
j = s.find("Value: true", i)
if i >= 0 and j > i:
    s = s[:i] + s[i:j].replace("Durability Policy: Volatile",
                               "Durability Policy: Transient Local", 1) + s[j:]
open(p, "w", encoding="utf-8").write(s)
PY
fi

# ROS 环境（rviz2 在 /opt/ros/humble/bin）
if [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi
if [ -f "$WS/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$WS/install/setup.bash"
fi
need rviz2

cleanup() {
  [ -n "${XVFB_PID:-}" ] && kill "$XVFB_PID" 2>/dev/null || true
  [ -n "${RVIZ_PID:-}" ] && kill "$RVIZ_PID" 2>/dev/null || true
  [ -n "${VNC_PID:-}" ] && kill "$VNC_PID" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup INT TERM EXIT

Xvfb "$DISP" -screen 0 "${RES}x24" -nolisten tcp &
XVFB_PID=$!
sleep 1.5
if ! kill -0 "$XVFB_PID" 2>/dev/null; then
  echo "Xvfb 启动失败（$DISP）"
  exit 5
fi

DISPLAY="$DISP" rviz2 -d "$DIR/racecar.rviz" &
RVIZ_PID=$!
sleep 2

x11vnc -display "$DISP" -forever -shared -nopw -noxdamage \
  -rfbport "$PORT_VNC" -httpdir /usr/share/novnc -httpport "$PORT_WEB" &
VNC_PID=$!

IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
[ -n "$IP" ] || IP="$(hostname)"
echo "RViz2 已启动：http://$IP:$PORT_WEB/vnc.html?host=$IP&port=$PORT_VNC&autoconnect=1&resize=scale"
echo "（无 VNC 密码，只在车机局域网内使用）"

# rviz2 退出就整体收尾；网页点「停止」时 SIGINT 会走 trap
wait "$RVIZ_PID"
