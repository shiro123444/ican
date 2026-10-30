#!/bin/bash
# 启动车端 Web 控制台（后台常驻）
cd "$(dirname "$0")" || exit 1
source /opt/ros/humble/setup.bash 2>/dev/null
source install/setup.bash 2>/dev/null

# 常驻服务：只 ensure，不 restart。
# 网页重启不能打断正在跑的回放 / 正在写的黑匣子。
bash replay_start.sh >/dev/null 2>&1 || true
bash blackbox_start.sh >/dev/null 2>&1 || true

# 先停掉旧实例（rclpy 会拦截 SIGTERM，所以补一刀 -9）
pkill -f "racecar_web[.]py" 2>/dev/null
sleep 1
pkill -9 -f "racecar_web[.]py" 2>/dev/null
sleep 1

setsid nohup python3 -u racecar_web.py --workspace "$(pwd)" "$@" > web.log 2>&1 &
sleep 3
IP=$(hostname -I | awk '{print $1}')
echo "======================================"
echo "  Web 控制台:  http://$IP:8088"
echo "  日志文件:    $(pwd)/web.log"
echo "  停止服务:    bash web_stop.sh"
echo "======================================"
