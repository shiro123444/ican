#!/bin/bash
# 启动常驻黑匣子（已经在跑就不动它）
cd "$(dirname "$0")" || exit 1
source /opt/ros/humble/setup.bash 2>/dev/null
source install/setup.bash 2>/dev/null

H=http://127.0.0.1:8792
if curl -s -m 0.5 "$H/health" | grep -q '"ok"[[:space:]]*:[[:space:]]*true'; then
  echo "blackboxd 已在运行"
  exit 0
fi

if pgrep -f "blackboxd[.]py" >/dev/null; then
  for _ in 1 2 3 4 5 6 7 8 9 10; do
    sleep 0.3
    if curl -s -m 0.5 "$H/health" | grep -q '"ok"[[:space:]]*:[[:space:]]*true'; then
      echo "blackboxd 已在运行"
      exit 0
    fi
  done
  echo "blackboxd 进程存在但健康检查失败，请查看 blackboxd.log"
  exit 1
fi

setsid nohup nice -n 5 python3 -u blackboxd.py --workspace "$(pwd)" "$@" \
  >> blackboxd.log 2>&1 < /dev/null &
for _ in 1 2 3 4 5 6 7 8 9 10; do
  sleep 0.3
  if curl -s -m 0.5 "$H/health" | grep -q '"ok"[[:space:]]*:[[:space:]]*true'; then
    echo "blackboxd 已启动：$H"
    exit 0
  fi
done
echo "blackboxd 启动超时，看 $(pwd)/blackboxd.log"
exit 1
