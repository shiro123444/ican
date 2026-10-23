#!/bin/bash
# 部署后自检：三方 MD5 + 新字段 + 无异常
cd /home/bianbu/racecar || exit 1
bash web_start.sh >/dev/null 2>&1
sleep 9

echo "=== 三方 MD5 ==="
md5sum /home/bianbu/racecar/racecar_web.py /home/bianbu/racecar/racecar_ui.html
echo "--- 服务出去的页面里有没有新控件（应 >0）---"
curl -s http://127.0.0.1:8088/ | grep -c "driftInfo"
curl -s http://127.0.0.1:8088/ | grep -c "brakeOn"

echo
echo "=== 自检 drift / guard 字段 ==="
curl -s http://127.0.0.1:8088/api/status > /tmp/st.json
python3 - <<'PY'
import json
d = json.load(open('/tmp/st.json'))
dr = d.get('drift') or {}
print('  drift.active =', dr.get('active'), ' count =', dr.get('count'),
      ' imu_yaw =', dr.get('imu_yaw'), ' imu_age =', dr.get('imu_age'))
print('  drift.fit =', dr.get('fit'))
g = d.get('guard') or {}
print('  guard: on=%s dist=%s angle=%s' % (g.get('on'), g.get('dist'), g.get('angle')))
print('  brake: on=%s pwm=%s sec=%s count=%s' % (
    g.get('brake'), g.get('brake_pwm'), g.get('brake_sec'), g.get('brake_count')))
print('  driver_ready =', d.get('driver_ready'), ' steer_trim =', d.get('steer_trim'))
PY

echo
echo "=== 服务端日志：最近有没有 Traceback ==="
grep -ac "Traceback" /home/bianbu/racecar/web.log
tail -4 /home/bianbu/racecar/web.log | cut -c1-140
echo
echo "=== 清空直行样本（回到干净起点）==="
curl -s -X POST http://127.0.0.1:8088/api/drift/clear
echo
curl -s -X POST http://127.0.0.1:8088/api/teleop/stop >/dev/null
curl -s http://127.0.0.1:8088/api/status | tr "," "\n" | grep -E '"lin"|"ang"|"brake_count"' | head -4
echo DONE
