#!/bin/bash
# 停止常驻黑匣子（会先把当前 .part 收尾成 .csv）
cd "$(dirname "$0")" || exit 1

curl -s -m 3 -X POST http://127.0.0.1:8792/stop \
  -H 'Content-Type: application/json' -d '{}' >/dev/null 2>&1

pkill -f "blackboxd[.]py" 2>/dev/null
sleep 1
if pgrep -f "blackboxd[.]py" >/dev/null; then
  pkill -9 -f "blackboxd[.]py" 2>/dev/null
  sleep 0.5
fi
if pgrep -f "blackboxd[.]py" >/dev/null; then
  echo "blackboxd 停止失败"
  exit 1
fi
echo "blackboxd 已停止"
