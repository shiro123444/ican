#!/bin/bash
# 诊断"指令发了车不动"：查状态、话题订阅者、节点、驱动日志
W=http://127.0.0.1:8088
echo "=== 1) /api/status 关键字段 ==="
curl -s -m 20 "$W/api/status" | python3 -c "
import sys,json
d=json.load(sys.stdin)
print('  driver_ready =', d.get('driver_ready'))
print('  sensors      =', d.get('sensors'))
print('  lock         =', d.get('lock'))
print('  teleop_last  =', d.get('teleop_last'))
print('  problems     =', d.get('problems'))
for a in (d.get('actions') or []):
    if a.get('running') or a.get('state'):
        print('  action %-14s running=%s state=%s pid=%s'%(a.get('key'),a.get('running'),a.get('state'),a.get('pid')))
"
echo
echo "=== 2) 谁在订阅 /teleop_cmd_vel ==="
source /opt/ros/humble/setup.bash 2>/dev/null
source "$HOME/racecar/install/setup.bash" 2>/dev/null
timeout 12 ros2 topic info /teleop_cmd_vel 2>&1 | head -5
echo
echo "=== 3) 底盘相关节点 ==="
timeout 12 ros2 node list 2>&1 | head -20
echo
echo "=== 4) 驱动日志末尾（看有没有收到 PWM）==="
curl -s -m 20 "$W/api/logs?key=car" | python3 -c "
import sys,json
try:
    d=json.load(sys.stdin)
    for l in (d.get('lines') or [])[-12:]:
        print('   ',l)
except Exception as e:
    print('   读日志失败',e)
"
echo
echo "=== 5) 进程 ==="
pgrep -af "racecar_driver|art_racecar|car.launch|Run_car" | head -5
