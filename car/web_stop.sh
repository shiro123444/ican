#!/bin/bash
# 停止车端 Web 控制台
pkill -f "racecar_web[.]py" 2>/dev/null
sleep 1
if pgrep -f "racecar_web[.]py" >/dev/null; then
  # rclpy 会拦截 SIGTERM，用 SIGKILL 兜底
  pkill -9 -f "racecar_web[.]py" 2>/dev/null
  sleep 1
fi
if pgrep -f "racecar_web[.]py" >/dev/null; then
  echo "Web 控制台停止失败"
else
  echo "Web 控制台已停止"
fi
