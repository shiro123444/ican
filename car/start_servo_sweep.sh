#!/bin/bash
# 后台跑「静态找舵机中位」（只动舵机，电机永远中位 → 车不会动）
# 用法： bash ~/racecar/start_servo_sweep.sh [轮数]
ROUNDS="${1:-12}"
cd /home/bianbu/racecar || exit 1
source /opt/ros/humble/setup.bash >/dev/null 2>&1
source install/setup.bash >/dev/null 2>&1
pkill -f "servo_cent[e]r.py" 2>/dev/null
sleep 0.5
setsid nohup python3 -u servo_center.py \
  --range=-4:4:1 --hold 1.2 --gap 0.35 --rounds "$ROUNDS" \
  > /tmp/servo.log 2>&1 < /dev/null &
echo "started pid=$!"
