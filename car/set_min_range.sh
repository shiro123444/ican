#!/bin/bash
# 试一试：把 lslidar 驱动的 min_range 调小，看 /scan 能不能吐出 <0.2m 的点
source /opt/ros/humble/setup.bash 2>/dev/null
source "$HOME/racecar/install/setup.bash" 2>/dev/null
echo "=== 1) 当前参数 ==="
timeout 12 ros2 param get /lslidar_driver_node min_range 2>&1 | head -3
timeout 12 ros2 param get /lslidar_driver_node max_range 2>&1 | head -3
echo
echo "=== 2) 在线改成 0.05 ==="
timeout 12 ros2 param set /lslidar_driver_node min_range 0.05 2>&1 | head -3
sleep 2
timeout 12 ros2 param get /lslidar_driver_node min_range 2>&1 | head -3
echo
echo "=== 3) /scan 现在的 range_min 与最近的点 ==="
cd "$HOME/racecar" || exit 1
timeout 25 python3 - <<'PY'
import math, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
class N(Node):
    def __init__(self):
        super().__init__('chk'); self.m=None
        self.create_subscription(LaserScan,'/scan',self.cb,5)
    def cb(self,m): self.m=m
rclpy.init(); n=N()
t0=time.time()
while time.time()-t0<8 and n.m is None: rclpy.spin_once(n,timeout_sec=0.2)
m=n.m
if m is None:
    print('  没收到 /scan'); raise SystemExit
rngs=m.ranges
below=sum(1 for r in rngs if r==r and r<float('inf') and r<m.range_min)
valid=[(round(math.degrees(m.angle_min+i*m.angle_increment)%360,1), round(r,3))
       for i,r in enumerate(rngs) if r==r and r<float('inf') and r>=m.range_min]
valid.sort(key=lambda t:t[1])
print('  range_min=%.3f  range_max=%.1f'%(m.range_min, m.range_max))
print('  小于 range_min 的点: %d 个'%below)
print('  最近 10 个有效回波:')
for a,r in valid[:10]:
    print('     %7.1f°  %.3f m'%(a,r))
PY
