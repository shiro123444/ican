#!/bin/bash
# 收尾：把车留在"安全、干净"的状态 + 出最终体检单
W=http://127.0.0.1:8088
cd /home/bianbu/racecar || exit 1

echo "=== 1) 停车 ==="
curl -s -m 15 -X POST "$W/api/teleop/stop"; echo

echo "=== 2) 安全项恢复默认（保留已标定的舵机中位） ==="
curl -s -m 15 -X POST "$W/api/guard?on=1&dist=0.8&angle=35&brake=1&brake_pwm=150&brake_sec=0.30" >/dev/null
curl -s -m 15 -X POST "$W/api/safety?on=1" >/dev/null
echo "  (避障 0.8m/±35° + 主动刹车 150/0.30s + 安全锁开；steer_trim.json 保持不变)"

echo "=== 3) 清掉被污染的直行样本 ==="
curl -s -m 15 -X POST "$W/api/drift/clear"; echo

echo "=== 4) 远程动作闸门保持【禁止】（默认，助手动不了车）==="
curl -s -m 15 $W/api/status > /tmp/final.json
python3 - <<'PY'
import json
d = json.load(open('/tmp/final.json'))
g = d.get('guard') or {}
l = d.get('lock') or {}
print('  remote =', d.get('remote'))
print('  下发 lin/ang =', l.get('lin'), '/', l.get('ang'), ' 锁存 =', l.get('latched'))
print('  安全锁 =', l.get('safety'), ' 避障 =', g.get('on'), g.get('dist'), '±', g.get('angle'))
print('  主动刹车 =', g.get('brake'), g.get('brake_pwm'), 's=', g.get('brake_sec'),
      ' 已触发', g.get('brake_count'), '次')
sc = d.get('steer_center') or {}
print('  舵机中位 =', sc.get('neutral_servo_pwm', 1500), 'PWM / 微调 =', d.get('steer_trim'), ' 直行样本 =', (d.get('drift') or {}).get('count'))
print('  车头净距 =', g.get('front'), ' 车尾净距 =', g.get('rear'))
print('  driver_ready =', d.get('driver_ready'))
PY

echo
echo "=== 5) 文件清单（这次新增/改动的）==="
ls -l --time-style=+%m-%d\ %H:%M racecar_web.py racecar_ui.html \
  straight_cal.py servo_center.py brake_test.py drift_runs.py \
  probe_power.sh probe_power2.py probe_serial.sh probe_carport.py \
  verify_drift.sh verify_gate.sh show_drift.sh state_check.sh \
  start_servo_sweep.sh reposition.sh verify_gate.sh 2>/dev/null | awk '{print "  ", $5, $6, $7, $8}'
echo
echo "=== 6) 服务端有没有异常 ==="
grep -ac "Traceback" web.log
tail -3 web.log | cut -c1-120
echo DONE
