#!/bin/bash
# 开一个后台"前方各窗口原始距离"记录窗口
# 用法: bash start_trace.sh [秒数=100]
source /opt/ros/humble/setup.bash 2>/dev/null
source /home/bianbu/racecar/install/setup.bash 2>/dev/null
DUR=${1:-100}
cd /home/bianbu/racecar || exit 1
pkill -f "cal_trace[.]py" 2>/dev/null
sleep 1
setsid nohup python3 -u cal_trace.py "$DUR" > /tmp/caltrace.log 2>&1 < /dev/null &
sleep 7
cat /tmp/caltrace.log
echo "--- 进程 ---"
pgrep -af "cal_trace[.]py" | head -2
