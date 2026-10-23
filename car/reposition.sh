#!/bin/bash
# 把车往前挪一小段，让右前方那个 0.6m 的东西落到侧面（之后避障就不会误拦）
W=http://127.0.0.1:8088
echo "挪之前："
curl -s -m 8 $W/api/status | tr "," "\n" | grep -E '"front"|front_rule|rear_raw' | head -3

echo
echo "临时关避障 -> 点动前进 ~0.8s（PWM+80）-> 停车 -> 开避障"
curl -s -X POST "$W/api/guard?on=0" >/dev/null
i=0
while [ $i -lt 8 ]; do
  curl -s -X POST "$W/api/teleop?lin=1580&ang=90" >/dev/null
  sleep 0.1
  i=$((i+1))
done
curl -s -X POST "$W/api/teleop/stop" >/dev/null
sleep 1.2
curl -s -X POST "$W/api/guard?on=1&dist=0.8&angle=35" >/dev/null
sleep 0.5

echo "挪之后："
curl -s -m 8 $W/api/status | tr "," "\n" | grep -E '"front"|front_rule|rear_raw' | head -3
echo
echo "避障状态："
curl -s -m 8 $W/api/status | tr "," "\n" | grep -E '"on"|"angle"' | head -2
echo "指令："
curl -s -m 8 $W/api/status | tr "," "\n" | grep -E '"lin"|"ang"' | head -2
