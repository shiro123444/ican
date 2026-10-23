#!/bin/bash
# 把 lslidar 驱动的 min_range 从 0.2 降到 0.05（备份原文件），然后重启底盘栈并验证。
# 目的：让雷达吐出 0.05~0.2m 这一段的点，消掉"贴身盲区"。
set -u
W=/home/bianbu/racecar
SRC=$W/src/wheeltec_lidar_ros2/LSlidar/lslidar_driver/params/lidar_uart_ros2/lsn10.yaml
INST=$W/install/lslidar_driver/share/lslidar_driver/params/lidar_uart_ros2/lsn10.yaml

echo "=== 1) 改配置（min_range 0.2 -> 0.05）==="
for f in "$SRC" "$INST"; do
  if [ -f "$f" ]; then
    [ -f "$f.bak020" ] || cp "$f" "$f.bak020"
    sed -i 's/min_range: 0\.2/min_range: 0.05/' "$f"
    echo "  $(grep -n 'min_range' "$f" | head -1)"
  else
    echo "  缺文件: $f"
  fi
done

echo
echo "=== 2) 停掉旧底盘栈（含雷达/驱动/IMU/rf2o）==="
pkill -9 -f "Run_car.launch.py" 2>/dev/null
pkill -9 -f "racecar_driver_node" 2>/dev/null
pkill -9 -f "lslidar_driver_node" 2>/dev/null
pkill -9 -f "publisher_imu_node" 2>/dev/null
pkill -9 -f "rf2o_laser_odometry" 2>/dev/null
pkill -9 -f "base_footprint2" 2>/dev/null
pkill -9 -f "imu_get" 2>/dev/null
sleep 2
echo "  剩余相关进程: $(pgrep -af 'lslidar|racecar_driver|Run_car|rf2o' | wc -l)"

echo
echo "=== 3) 重新启动底盘栈 (car.sh) ==="
cd "$W" || exit 1
setsid nohup bash car.sh > /tmp/car_restart.log 2>&1 < /dev/null &
sleep 16
echo "  driver=$([ -n "$(pgrep -f racecar_driver_node)" ] && echo yes || echo NO)  lidar=$([ -n "$(pgrep -f lslidar_driver_node)" ] && echo yes || echo NO)"

echo
echo "=== 4) 验证：参数 + /scan 的 range_min 与最近的点 ==="
source /opt/ros/humble/setup.bash 2>/dev/null
source "$W/install/setup.bash" 2>/dev/null
echo -n "  ros2 参数 min_range = "; timeout 12 ros2 param get /lslidar_driver_node min_range 2>&1 | tail -1
python3 - <<'PY'
import math, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
class N(Node):
    def __init__(self):
        super().__init__('chk2'); self.m=None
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
print('  /scan range_min = %.3f' % m.range_min)
print('  有效点数 = %d' % len(valid))
print('  最近 12 个有效回波:')
for a,r in valid[:12]:
    print('     %7.1f°  %.3f m' % (a,r))
near=[t for t in valid if t[1] < 0.6]
print('  <0.6m 的点: %d 个' % len(near))
PY
