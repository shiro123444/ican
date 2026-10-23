#!/bin/bash
# 看直行自测攒下的样本 + 拟合结果
curl -s http://127.0.0.1:8088/api/status > /tmp/st.json
python3 - <<'PY'
import json
d = json.load(open('/tmp/st.json'))
dr = d.get('drift') or {}
print('样本数 =', dr.get('count'), ' 正在量 =', dr.get('active'),
      ' IMU 航向 =', dr.get('imu_yaw'), ' 数据年龄 =', dr.get('imu_age'))
print('当前直行微调 =', dr.get('trim'))
print()
smp = dr.get('samples') or []
if not smp:
    print('（没有样本）')
else:
    print('  时间前   微调     PWM+  时长    航向变化    °/s     里程计°/s')
    for s in smp:
        print('  %6.1fs  %+5.1f°  %5d  %4.2fs  %+7.2f°  %+7.2f   %s' % (
            s.get('age', 0), s.get('trim', 0), s.get('pwm', 0),
            s.get('dur', 0), s.get('dyaw', 0), s.get('rate', 0),
            s.get('odom_rate')))
print()
print('拟合 =', json.dumps(dr.get('fit'), ensure_ascii=False))
print()
g = d.get('guard') or {}
print('避障:', g.get('on'), g.get('dist'), g.get('angle'),
      '| 车头净距', g.get('front'), '| 刹车次数', g.get('brake_count'))
PY
echo "--- 最近 12 条 [drift] 日志 ---"
grep -a "\[drift\]" /home/bianbu/racecar/web.log | tail -12
echo DONE
