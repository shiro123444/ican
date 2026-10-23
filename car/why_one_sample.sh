#!/bin/bash
# 复盘刚才那次"开完了"：为什么只记下 1 条样本
echo "=== 最近 30 条 [drift]/[guard]/[safety]/[brake] 日志（带时间戳的文件顺序）==="
grep -aE "\[drift\]|\[guard\]|\[safety\]|\[brake\]|\[trim\]" /home/bianbu/racecar/web.log | tail -30
echo
echo "=== 遥控记录（最近 15 条：谁发了什么指令）==="
curl -s http://127.0.0.1:8088/api/status > /tmp/st.json
python3 - <<'PY'
import json
d = json.load(open('/tmp/st.json'))
lg = d.get('teleop_log') or d.get('teleop') or []
if isinstance(lg, list):
    for r in lg[-15:]:
        print('   ', r)
else:
    print('   （状态里没有 teleop_log，键有：%s）' % ','.join(list(d.keys())[:20]))
print()
print('lock =', json.dumps(d.get('lock'), ensure_ascii=False))
g = d.get('guard') or {}
print('guard.on =', g.get('on'), ' dist =', g.get('dist'),
      ' 车头净距 =', g.get('front'), ' 车尾 =', g.get('rear'))
print('guard_events 最近 8 条:')
for e in (d.get('guard_events') or [])[-8:]:
    print('   ', json.dumps(e, ensure_ascii=False))
PY
echo DONE
