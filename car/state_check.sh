#!/bin/bash
W=http://127.0.0.1:8088
curl -s -m 8 -X POST "$W/api/teleop/stop" >/dev/null
sleep 0.6
curl -s -m 8 -X POST "$W/api/guard?on=1&dist=0.8&angle=35" >/dev/null
sleep 0.4
echo "=== 现在的状态（确认已停车 + 避障已恢复开）==="
curl -s -m 8 $W/api/status > /tmp/st2.json
python3 - <<'PY'
import json
d = json.load(open('/tmp/st2.json'))
g = d.get('guard') or {}
l = d.get('lock') or {}
print('  下发指令 lin/ang =', l.get('lin'), l.get('ang'), ' 锁存 =', l.get('latched'))
print('  安全锁 safety =', l.get('safety'))
print('  避障 on =', g.get('on'), ' 阈值 =', g.get('dist'), ' 角度 =', g.get('angle'))
print('  车头净距 front =', g.get('front'), ' (±8°尺子 =', g.get('front_rule'), ')')
print('  车尾 rear =', g.get('rear'), ' raw =', g.get('rear_raw'))
print('  刹车次数 =', g.get('brake_count'))
dr = d.get('drift') or {}
print('  直行样本数 =', dr.get('count'))
PY
echo "=== 刚才那段日志（看避障是不是被关过）==="
grep -aE "\[guard\]|\[safety\]|\[brake\]|\[drift\]" /home/bianbu/racecar/web.log | tail -8
echo DONE
