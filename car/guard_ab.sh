#!/bin/bash
# 干净地对比：避障关 / 开(0.8m) / 开(1.2m) 三种情况下，同样一条前进指令
# 有没有真的变成驱动输出。只统计"这一轮新增"的日志，避免被上一轮的记录污染。
W=http://127.0.0.1:8088
VAL=1560

# 中途被打断也要恢复避障/安全锁（否则会留下"安全锁一直是关的"这种隐形状态）
restore() {
  curl -s -m 10 -X POST "$W/api/teleop/stop" >/dev/null 2>&1
  curl -s -m 10 -X POST "$W/api/guard?on=1&dist=0.8&angle=35" >/dev/null 2>&1
  curl -s -m 10 -X POST "$W/api/safety?on=1" >/dev/null 2>&1
}
trap restore EXIT

log_count() {
  curl -s -m 10 "$W/api/logs?key=car" | python3 -c "import sys,json;print(len(json.load(sys.stdin).get('lines',[])))"
}

pwms_since() {
  curl -s -m 10 "$W/api/logs?key=car" | python3 -c "
import sys,json,re
n=int('$1')
ls=json.load(sys.stdin).get('lines',[])
new=ls[n:]
vals=[re.search(r'电机PWM=(\d+)',l).group(1) for l in new if '电机PWM=' in l]
print(f'   本轮新增日志 {len(new)} 条；其中电机PWM取值: ' + (','.join(sorted(set(vals))) if vals else '(无)'))
"
}

pulse() {
  for i in $(seq 1 18); do
    curl -s -o /dev/null -X POST "$W/api/teleop?lin=$VAL&ang=90"
    sleep 0.07
  done
  curl -s -X POST "$W/api/teleop/stop" >/dev/null
  sleep 1.5
}

state() {
  curl -s -m 20 "$W/api/status" | python3 -c "
import sys,json
d=json.load(sys.stdin)
g=(d.get('guard') or {}); lk=(d.get('lock') or {})
print(f\"   避障={'开' if g.get('on') else '关'} 阈值={g.get('dist')}m 正前={g.get('front')}m 阈值内={g.get('front_hits')}点 需>={g.get('min_points')}点 | latched={lk.get('latched')}\")
"
}

echo "=== P1: 避障关闭（对照：指令应该原样变成 1560） ==="
curl -s -X POST "$W/api/teleop/stop" >/dev/null; sleep 0.3
curl -s -X POST "$W/api/guard?on=0" >/dev/null; sleep 0.4; state
n=$(log_count); pulse; pwms_since "$n"

echo "=== P2: 避障开 阈值0.8m（正前0.88m -> 阈值内 0 点，不该拦） ==="
curl -s -X POST "$W/api/teleop/stop" >/dev/null; sleep 0.3
curl -s -X POST "$W/api/guard?on=1&dist=0.8&angle=35" >/dev/null; sleep 0.4; state
n=$(log_count); pulse; pwms_since "$n"

echo "=== P3: 避障开 阈值1.2m（正前0.88m -> 阈值内 ~24 点，应该拦成 1500） ==="
curl -s -X POST "$W/api/teleop/stop" >/dev/null; sleep 0.3
curl -s -X POST "$W/api/guard?on=1&dist=1.2&angle=35" >/dev/null; sleep 0.4; state
n=$(log_count); pulse; pwms_since "$n"

echo "=== 收尾：避障 0.8m / 安全锁开 ==="
curl -s -X POST "$W/api/guard?on=1&dist=0.8&angle=35" >/dev/null
curl -s -X POST "$W/api/safety?on=1" >/dev/null
state
