#!/bin/bash
# 启动常驻回放服务（已经在跑就不动它）
# 关键：网页重启时只 ensure，不 restart —— 否则会把正在跑的回放打断。
cd "$(dirname "$0")" || exit 1
source /opt/ros/humble/setup.bash 2>/dev/null
source install/setup.bash 2>/dev/null

H=http://127.0.0.1:8791
if curl -s -m 0.5 "$H/health" | grep -q '"ok"[[:space:]]*:[[:space:]]*true'; then
  echo "replayd 已在运行"
  exit 0
fi

if pgrep -f "replayd[.]py" >/dev/null; then
  # 进程在但还没 ready（刚启动/卡住）：等一会儿，不要重复起
  for _ in 1 2 3 4 5 6 7 8 9 10; do
    sleep 0.3
    if curl -s -m 0.5 "$H/health" | grep -q '"ok"[[:space:]]*:[[:space:]]*true'; then
      echo "replayd 已在运行"
      exit 0
    fi
  done
  echo "replayd 进程存在但健康检查失败，请查看 replayd.log"
  exit 1
fi

setsid nohup python3 -u replayd.py --workspace "$(pwd)" "$@" \
  >> replayd.log 2>&1 < /dev/null &
for _ in 1 2 3 4 5 6 7 8 9 10; do
  sleep 0.3
  if curl -s -m 0.5 "$H/health" | grep -q '"ok"[[:space:]]*:[[:space:]]*true'; then
    echo "replayd 已启动：$H"
    exit 0
  fi
done
echo "replayd 启动超时，看 $(pwd)/replayd.log"
exit 1
