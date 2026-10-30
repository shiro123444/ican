#!/bin/bash
# 停止常驻回放服务（紧急停车时也可以先跑这个）
# 先走 HTTP /stop：回放线程会发中位 + 点刹收尾；再杀进程。
cd "$(dirname "$0")" || exit 1

curl -s -m 2 -X POST http://127.0.0.1:8791/stop \
  -H 'Content-Type: application/json' -d '{"reason":"CLI 停止"}' >/dev/null 2>&1

pkill -f "replayd[.]py" 2>/dev/null
sleep 1
if pgrep -f "replayd[.]py" >/dev/null; then
  pkill -9 -f "replayd[.]py" 2>/dev/null
  sleep 0.5
fi
if pgrep -f "replayd[.]py" >/dev/null; then
  echo "replayd 停止失败"
  exit 1
fi
echo "replayd 已停止"
