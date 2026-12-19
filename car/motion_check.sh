#!/bin/bash
# 底盘动不起来时的"一次到位"体检：
#   先看软件链路（网页服务/驱动/雷达/避障），再逐个给指令，最后把驱动日志打出来。
# 注意：如果底盘其实是好的，第 2、3 步会让车真的动起来 —— 请先确保车前方 1.5 m 内没人没东西！
source /opt/ros/humble/setup.bash 2>/dev/null
source /home/bianbu/racecar/install/setup.bash 2>/dev/null
W=http://127.0.0.1:8088

# 万一中途被打断（Ctrl-C / 连接断开 / 超时被杀），也要把避障和安全锁恢复回去。
# 之前就是没有这个兜底，"测试脚本跑一半被杀 -> 安全锁一直是关的"，表现成"安全锁不管用"。
restore() {
  curl -s -m 10 -X POST "$W/api/teleop/stop" >/dev/null 2>&1
  curl -s -m 10 -X POST "$W/api/guard?on=1&dist=0.8&angle=35" >/dev/null 2>&1
  curl -s -m 10 -X POST "$W/api/safety?on=1" >/dev/null 2>&1
}
trap restore EXIT

echo "=== 0) 前置检查 ==="
curl -s -m 10 $W/api/status | python3 -c "
import sys, json
d = json.load(sys.stdin)
print('  driver_ready =', d['driver_ready'], ' sensors =', d['sensors'])
for a in d['actions']:
    if a['key'] == 'car':
        print('  car: running =', a['running'], ' external =', a.get('external'))
g = d.get('guard') or {}
print('  避障: 开', g.get('on'), ' 阈值', g.get('dist'), 'm  正前', g.get('front'),
      'm  被拦:', g.get('blocked'))
print('  安全锁:', d.get('safety'))
"
echo "=== 1) 临时关掉避障、解开安全锁（免得挡住测试；最后会恢复） ==="
curl -s -X POST "$W/api/guard?on=0" >/dev/null
curl -s -X POST "$W/api/safety?on=0" >/dev/null
echo "  done"

echo "=== 2) 只打方向（电机不动，看前轮会不会左右摆） ==="
for a in 60 120 90; do
  echo "  舵机 ang=$a  (PWM≈$(python3 -c "print(round(2500-$a*2000/180))"))"
  for i in $(seq 1 12); do curl -s -o /dev/null -X POST "$W/api/teleop?lin=1500&ang=$a"; sleep 0.1; done
  sleep 1.2
done
curl -s -o /dev/null -X POST "$W/api/teleop/stop"

echo "=== 3) 前进 1650 / 后退 1400，各 1.2 秒（看轮子转不转） ==="
for v in 1650 1400; do
  echo "  电机 PWM=$v"
  for i in $(seq 1 12); do curl -s -o /dev/null -X POST "$W/api/teleop?lin=$v&ang=90"; sleep 0.1; done
  curl -s -o /dev/null -X POST "$W/api/teleop/stop"
  sleep 2
done

echo "=== 4) 驱动日志（确认指令真的写出去了、有没有写失败） ==="
curl -s -m 10 "$W/api/logs?key=car" | python3 -c "
import sys, json
ls = json.load(sys.stdin).get('lines', [])
print('  共', len(ls), '行；最后 16 行：')
for l in ls[-16:]:
    print('   ', l.strip()[:120])
bad = [l for l in ls if 'Failed' in l or 'error' in l.lower()]
print('  串口写失败行数:', len(bad))
"

echo "=== 5) 恢复安全设置（避障 0.8m / ±35°，安全锁开；仅本脚本体检后显式打开） ==="
restore
echo "  done"
echo
echo "怎么读结果："
echo "  · 前轮会摆 + 轮子不转 -> 底盘板子活着，问题在电机供电/电池/电机驱动"
echo "  · 前轮也不动         -> 底盘整块没通电（电源/电机开关、E-stop、保险丝、电池插头）"
echo "  · 日志里没有非 1500 的 PWM -> 指令没到驱动（那才是软件问题）"
