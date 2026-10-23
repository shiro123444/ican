#!/bin/bash
# 验证：min_range 生效了吗？/scan 现在能吐出多近的点？
# 顺便重启网页服务（加载新版 racecar_web.py）并归零"车头偏置"
source /opt/ros/humble/setup.bash 2>/dev/null
source "$HOME/racecar/install/setup.bash" 2>/dev/null
W=http://127.0.0.1:8088

echo "=== 0) 重启网页服务 ==="
cd "$HOME/racecar" || exit 1
bash web_start.sh >/dev/null 2>&1
sleep 9

echo "=== 1) 雷达参数 ==="
echo -n "  min_range = "; timeout 14 ros2 param get /lslidar_driver_node min_range 2>&1 | tail -1

echo
echo "=== 2) /scan 实测（range_min + 最近的点）==="
python3 "$HOME/racecar/scan_raw.py" 2>&1 | head -14
echo
python3 - <<'PY'
import math, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
class N(Node):
    def __init__(self):
        super().__init__('chk3'); self.m=None
        self.create_subscription(LaserScan,'/scan',self.cb,5)
    def cb(self,m): self.m=m
rclpy.init(); n=N()
t0=time.time()
while time.time()-t0<10 and n.m is None: rclpy.spin_once(n,timeout_sec=0.2)
m=n.m
if m is None:
    print('  !! 没收到 /scan'); raise SystemExit
rngs=m.ranges
valid=[(round(math.degrees(m.angle_min+i*m.angle_increment)%360,1), round(r,3))
       for i,r in enumerate(rngs) if r==r and r<float('inf') and r>=m.range_min]
valid.sort(key=lambda t:t[1])
print('  /scan range_min = %.3f   有效点 = %d' % (m.range_min, len(valid)))
print('  最近 12 个:')
for a,r in valid[:12]: print('     %7.1f°  %.3f m' % (a,r))
print('  <0.6m 的点: %d 个' % len([t for t in valid if t[1]<0.6]))
print('  <0.3m 的点: %d 个' % len([t for t in valid if t[1]<0.3]))
PY

echo
echo "=== 3) 归零车头偏置（原来的 1.42 是『没看见贴住的箱子』时误校准的）==="
curl -s -X POST "$W/api/offsets?front=0" | head -c 200; echo
curl -s -X POST "$W/api/teleop/stop" >/dev/null
echo
echo "=== 4) 状态 ==="
curl -s -m 20 "$W/api/status" | python3 -c "
import sys,json
d=json.load(sys.stdin); g=(d.get('guard') or {}); n=(g.get('nearest') or {})
print('  避障 %s dist=%s yaw=%s  偏置=%s'%(g.get('on'),g.get('dist'),g.get('yaw'),g.get('off')))
print('  车头净距=%s 原始=%s   最近回波 原始=%s @ %s°'%(g.get('front'),g.get('front_raw'),n.get('dist'),n.get('car_deg')))
print('  driver_ready=%s sensors=%s'%(d.get('driver_ready'),d.get('sensors')))
"
