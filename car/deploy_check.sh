#!/bin/bash
# 重启 Web 控制台并做一轮自检（部署后跑这个）
cd "$(dirname "$0")" || exit 1
curl -s -X POST "http://127.0.0.1:8088/api/teleop/stop" >/dev/null 2>&1
sleep 0.4
bash web_start.sh >/dev/null 2>&1
sleep 9
W=http://127.0.0.1:8088
echo "=== 文件 MD5 ==="
md5sum ~/racecar/racecar_web.py ~/racecar/racecar_ui.html ~/racecar/teleop_record.py | awk '{print "  "$1"  "$2}'
curl -s "$W/" | md5sum | awk '{print "  "$1"  (served /)"}'
echo
echo "=== 进程 ==="
pgrep -af "racecar_web[.]py" | head -3
echo
echo "=== 新功能自检 ==="
curl -s -m 20 "$W/api/status" | python3 -c "
import sys,json
d=json.load(sys.stdin)
g=(d.get('guard') or {}); l=(d.get('lock') or {}); n=(g.get('nearest') or {})
print('  避障 on=%s dist=%s angle=%s yaw=%s hard=%s'%(g.get('on'),g.get('dist'),g.get('angle'),g.get('yaw'),g.get('hard')))
print('  安全锁 safety=%s latched=%s cap=%s'%(l.get('safety'),l.get('latched'),d.get('max_move_seconds')))
print('  车头 净距=%s 原始=%s   车尾 净距=%s 原始=%s'%(g.get('front'),g.get('front_raw'),g.get('rear'),g.get('rear_raw')))
print('  八方向净距: '+'  '.join('%s:%s'%(k,(g.get('sectors') or {}).get(k)) for k in ('0','45','90','135','180','225','270','315')))
print('  八方向原始: '+'  '.join('%s:%s'%(k,(g.get('sectors_raw') or {}).get(k)) for k in ('0','90','180','270')))
print('  安装偏置: %s'%(g.get('off'),))
print('  最近回波: 原始=%s 净距=%s 车体=%s° 侧=%s'%(n.get('dist'),n.get('net'),n.get('car_deg'),n.get('side')))
r=(d.get('rec') or {}); p=(d.get('replay') or {})
print('  录制 available=%s running=%s dir=%s'%(r.get('available'),r.get('running'),r.get('dir')))
print('  回放 available=%s state=%s'%(p.get('available'),p.get('state')))
"
echo
echo "=== teleop_record 导入 ==="
cd ~/racecar && python3 -c "import teleop_record as t; print('  OK', t.__file__)" 2>&1 | tail -2
echo
echo "=== /api/offsets ==="
curl -s "$W/api/offsets" | head -c 300; echo
echo
echo "=== web.log 末尾 ==="
tail -4 ~/racecar/web.log
