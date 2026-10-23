#!/bin/bash
# 安全锁（单次连续运动 ≤1.5s）到底管不管用？
# 一直按住不放时，服务端内部应该在 ~1.5s 把指令回中值并"锁存"。
# 判断依据（读 /api/status 的 lock，不靠眼睛）：
#   lock.lin     = 服务端内部当前电机值（被安全锁回中 -> 1500）
#   lock.latched = 是否已锁存（锁存后必须"松手/发一次中值"才能再动）
# 注意：避障只改"发出去的值"，不改 lock.lin —— 所以两者能区分。
W=http://127.0.0.1:8088

lk() {
  curl -s -m 20 "$W/api/status" | python3 -c "
import sys,json
try: d=json.load(sys.stdin)
except Exception: print('(status 读失败)'); raise SystemExit
l=d.get('lock') or {}
print(f\"lin={l.get('lin')} ang={l.get('ang')} latched={l.get('latched')} move_s={l.get('move_seconds')}\")
"
}

front() {
  curl -s -m 20 "$W/api/status" | python3 -c "
import sys,json
d=json.load(sys.stdin); g=d.get('guard') or {}
print(f\"避障={'开' if g.get('on') else '关'} 阈值={g.get('dist')}m 正前={g.get('front')}m 阈值内={g.get('front_hits')}点 被拦={g.get('blocked')}\")
print('   max_move_seconds =', d.get('max_move_seconds'), ' safety =', d.get('safety'))
"
}

log_count() {
  curl -s -m 10 "$W/api/logs?key=car" | python3 -c "import sys,json;print(len(json.load(sys.stdin).get('lines',[])))"
}
pwms_since() {
  curl -s -m 10 "$W/api/logs?key=car" | python3 -c "
import sys,json,re
n=int('$1')
ls=json.load(sys.stdin).get('lines',[]); new=ls[n:]
en=re.search(r'\[(1[0-9]{9}\.[0-9]+)\]', new[0]).group(1) if new and re.search(r'\[(1[0-9]{9}\.[0-9]+)\]',new[0]) else '?'
vals=[]
for l in new:
    m=re.search(r'电机PWM=(\d+)',l)
    if m: vals.append(m.group(1))
print('   本轮新增 %d 条；电机PWM 序列: %s' % (len(new), ' -> '.join(vals) if vals else '(无)'))
"
}

hold() {   # $1=查询参数 $2=持续秒数 $3=采样间隔 $4=(可选)记录驱动日志的起始行号
  local args="$1" secs="$2" iv="$3" ln="${4:-}"
  local n=$(python3 -c "print(int($secs/$iv))")
  ( for i in $(seq 1 200); do curl -s -o /dev/null -X POST "$W/api/teleop?$args"; sleep 0.1; done ) &
  local bg=$!
  for k in $(seq 1 $n); do
    sleep "$iv"
    printf '    t≈%ss: %s\n' "$(python3 -c "print(round($k*$iv,1))")" "$(lk)"
  done
  kill "$bg" 2>/dev/null; wait "$bg" 2>/dev/null
  [ -n "$ln" ] && pwms_since "$ln"
  curl -s -X POST "$W/api/teleop/stop" >/dev/null
  sleep 1.2
}

echo "=== 起始状态 ==="
front
echo "   lock: $(lk)"

echo
echo "=== 测试1（安全：只动方向盘，车不前进）：连续发 舵机50 共 5 秒 ==="
echo "    预期：约 1.5s 时 latched=True、lin/ang 回 1500/90，并且一直保持锁存"
hold "lin=1500&ang=50" 5 0.5

if [ "$1" = "all" ]; then
  echo
  echo "=== 测试2（真前进，避障当兜底）：连续发 lin=1560 共 4 秒 ==="
  echo "    预期：约 1.5s 时 lock.lin 回 1500 且 latched=True（驱动应停）"
  N=$(log_count)
  hold "lin=1560&ang=90" 4 0.35 "$N"
else
  echo
  echo "（测试2 是真前进，需要场地；加参数 all 才跑：bash safety_test.sh all）"
fi

echo
echo "=== 结束状态 ==="
front
echo "   lock: $(lk)"
