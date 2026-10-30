#!/bin/bash
# 重启 Web 控制台并做一轮自检（部署后跑这个）
cd "$(dirname "$0")" || exit 1
curl -s -X POST "http://127.0.0.1:8088/api/teleop/stop" >/dev/null 2>&1
sleep 0.4
bash web_start.sh >/dev/null 2>&1
sleep 9
W=http://127.0.0.1:8088
echo "=== 文件 MD5 ==="
md5sum ~/racecar/racecar_web.py ~/racecar/racecar_ui.html ~/racecar/teleop_record.py \
       ~/racecar/motion_math.py ~/racecar/replayd.py ~/racecar/blackboxd.py 2>/dev/null \
  | awk '{print "  "$1"  "$2}'
curl -s "$W/" | md5sum | awk '{print "  "$1"  (served /)"}'
echo
echo "=== 常驻服务 ==="
curl -s -m 2 http://127.0.0.1:8791/health | head -c 300; echo
curl -s -m 2 http://127.0.0.1:8792/health | head -c 300; echo
pgrep -af "replayd[.]py|blackboxd[.]py" | head -4
echo
echo "=== 黑匣子状态 ==="
curl -s -m 5 "$W/api/blackbox/status" | head -c 500; echo
echo
echo "=== 进程 ==="
pgrep -af "racecar_web[.]py" | head -3
echo
echo "=== 新功能自检 ==="
curl -s -m 20 "$W/api/status" | python3 -c "
import sys,json
d=json.load(sys.stdin)
print('  UI版本=%s'%(d.get('version'),))
g=(d.get('guard') or {}); l=(d.get('lock') or {}); n=(g.get('nearest') or {})
print('  避障 on=%s dist=%s angle=%s yaw=%s hard=%s'%(g.get('on'),g.get('dist'),g.get('angle'),g.get('yaw'),g.get('hard')))
print('  安全锁 safety=%s latched=%s cap=%s'%(l.get('safety'),l.get('latched'),d.get('max_move_seconds')))
sw=d.get('switches') or {}
chg=[(k,v) for k,v in sw.items() if v.get('changed')]
def _sw(v):
    if v.get('manual'): return '∞'
    return '%.0fs'%(v.get('left') or 0)
print('  运行开关 非默认=%d %s'%(len(chg), '  '.join('%s=%s(%s)'%(v.get('label'),'开' if v.get('on') else '关',_sw(v)) for k,v in chg)))
print('  本次恢复=%s'%(', '.join('%s=%s'%(v.get('label'),'开' if v.get('on') else '关') for v in (d.get('switches_startup') or [])) or '-'))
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
echo "=== 参数预设 ==="
md5sum ~/racecar/presets/*.yaml ~/racecar/preset_apply.py 2>/dev/null | awk '{print "  "$1"  "$2}'
curl -s -m 20 "$W/api/presets" | python3 -c "
import sys,json
try:
    d=json.load(sys.stdin)
except Exception as exc:
    print('  ✘ /api/presets 不是 JSON：%s' % exc); raise SystemExit
if not d.get('available', True):
    print('  ✘ 预设不可用：%s' % d.get('error')); raise SystemExit
print('  active=%s pending=%s dirty=%s  nav在跑=%s' % (
    d.get('active'), d.get('pending'), d.get('dirty'), d.get('nav_running')))
for e in (d.get('presets') or []):
    print('    - %-8s %-14s 增益=%-6s scan=%ss %s' % (
        e.get('id'), e.get('label'), e.get('steering_scale'),
        e.get('scan_delay'), '(当前)' if e.get('active') else ''))
print('  Run_car.launch.py 读 tuning.json: %s' % d.get('launch_reads_tuning'))
" 2>&1 | tail -12
echo
echo "=== 地图页 建图/存图（C 块） ==="
curl -s -m 15 "$W/api/maps" | python3 -c "
import sys,json
d=json.load(sys.stdin)
print('  active=%s  /map 发布者=%s  建图=%s  mapstatic=%s  loc=%s'%(
    d.get('active'),d.get('live'),d.get('slam'),d.get('mapstatic'),d.get('loc')))
for m in (d.get('maps') or [])[:8]:
    print('    - %-24s %sx%s res=%s  %.1f KB %s'%(
        m.get('name'),m.get('width'),m.get('height'),m.get('resolution'),
        (m.get('pgm_bytes') or 0)/1024.0,'(当前)' if m.get('active') else ''))
" 2>&1 | tail -12
if [ -f ~/racecar/.active_map ]; then
  echo "  .active_map = $(cat ~/racecar/.active_map)"
else
  echo "  .active_map 还没建（默认 test_map）"
fi
( . /opt/ros/humble/setup.bash 2>/dev/null; . ~/racecar/install/setup.bash 2>/dev/null
  if ros2 pkg executables nav2_map_server 2>/dev/null | grep -q map_saver_cli; then
    echo "  map_saver_cli ✔"
  else
    echo "  ⚠ nav2_map_server 里没有 map_saver_cli（存图会失败）"
  fi )
echo
echo "=== /api/offsets ==="
curl -s "$W/api/offsets" | head -c 300; echo
echo
echo "=== web.log 末尾 ==="
tail -4 ~/racecar/web.log
