#!/bin/bash
# 安全验证「前方避障」：
#   先杀掉底盘驱动（车绝对动不了），只看服务端实际发到总线上的速度值。
#   阈值调高 -> 前进指令应被拦成 1500；阈值调低 -> 应原样透传 1520。
source /opt/ros/humble/setup.bash 2>/dev/null
source /home/bianbu/racecar/install/setup.bash 2>/dev/null

echo "=== 0) 停掉底盘驱动（保证验证期间车不会动） ==="
pkill -9 -f "racecar_driver[_]node" && echo "  已停" || echo "  （本来就没在跑）"
sleep 2

echo "=== 1) 雷达现在看到什么 ==="
curl -s -m 8 http://127.0.0.1:8088/api/status | python3 -c "
import sys, json
g = json.load(sys.stdin).get('guard') or {}
print('  正前方最近:', g.get('front'), 'm    正后方最近:', g.get('rear'), 'm')
print('  当前阈值:', g.get('dist'), 'm   角度 ±', g.get('angle'), '°')
"
FRONT=$(curl -s -m 8 http://127.0.0.1:8088/api/status | python3 -c "import sys,json;print((json.load(sys.stdin).get('guard') or {}).get('front') or 0)")
echo "  （以 $FRONT m 为基准）"

echo "=== 2) 阈值调到一定触发，前进指令应被拦成 1500 ==="
curl -s -X POST "http://127.0.0.1:8088/api/guard?on=1&dist=$(python3 -c "print(round($FRONT+0.5,2))")&angle=35" >/dev/null
( timeout 18 ros2 topic echo /teleop_cmd_vel > /tmp/tv1.log 2>/dev/null ) &
sleep 8
for i in $(seq 1 30); do curl -s -o /dev/null -X POST "http://127.0.0.1:8088/api/teleop?lin=1520&ang=90"; sleep 0.1; done
sleep 1
curl -s -o /dev/null "http://127.0.0.1:8088/api/teleop/stop"
python3 - <<'PY'
import re
from collections import Counter
t = open('/tmp/tv1.log').read()
v = re.findall(r'linear:\s*\n\s*x:\s*([0-9.]+)', t)
print('  总线上出现过的 linear.x:', Counter(v).most_common(6))
PY
curl -s -m 8 http://127.0.0.1:8088/api/status | python3 -c "import sys,json;print('  status.guard.blocked =',json.load(sys.stdin)['guard']['blocked'])"

echo "=== 3) 阈值调到 0.2（不该触发），前进指令应原样透传 1520 ==="
curl -s -X POST "http://127.0.0.1:8088/api/guard?on=1&dist=0.2&angle=35" >/dev/null
( timeout 18 ros2 topic echo /teleop_cmd_vel > /tmp/tv2.log 2>/dev/null ) &
sleep 8
for i in $(seq 1 30); do curl -s -o /dev/null -X POST "http://127.0.0.1:8088/api/teleop?lin=1520&ang=90"; sleep 0.1; done
sleep 1
curl -s -o /dev/null "http://127.0.0.1:8088/api/teleop/stop"
python3 - <<'PY'
import re
from collections import Counter
t = open('/tmp/tv2.log').read()
v = re.findall(r'linear:\s*\n\s*x:\s*([0-9.]+)', t)
print('  总线上出现过的 linear.x:', Counter(v).most_common(6))
PY

echo "=== 4) 恢复合理阈值（0.8 m / ±35°） ==="
curl -s -X POST "http://127.0.0.1:8088/api/guard?on=1&dist=0.8&angle=35"; echo

echo "=== 5) 底盘驱动状态（验证期间被我停了） ==="
pgrep -af "racecar_driver[_]node" | grep -v pgrep || echo "  racecar_driver 未运行 —— 要开车请在控制台重新启动"
