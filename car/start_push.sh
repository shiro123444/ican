#!/bin/bash
# 开一个后台"手推车"记录窗口：订阅 /odom，把位移实时写进 /tmp/push.log
# 用法：bash start_push.sh [秒数]
source /opt/ros/humble/setup.bash 2>/dev/null
source /home/bianbu/racecar/install/setup.bash 2>/dev/null
DUR=${1:-240}
cd /home/bianbu/racecar || exit 1
pkill -f "push_probe[.]py" 2>/dev/null
sleep 1
setsid nohup python3 -u push_probe.py "$DUR" > /tmp/push.log 2>&1 < /dev/null &
sleep 9
echo "=== 记录窗口已开：${DUR} 秒 ==="
cat /tmp/push.log
echo "=== 进程 ==="
pgrep -af "push_probe[.]py" | head -2
