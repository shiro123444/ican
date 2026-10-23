#!/bin/bash
# 验证：远程动作闸门 是否真的挡住了"助手让车动"
W=http://127.0.0.1:8088
cd /home/bianbu/racecar || exit 1
bash web_start.sh >/dev/null 2>&1
sleep 9

echo "=== 三方 MD5 ==="
md5sum racecar_web.py racecar_ui.html
curl -s -m 10 $W/ | grep -c "remoteAllow"

echo
echo "=== 1) 状态里有 remote / notice ==="
curl -s -m 15 $W/api/status > /tmp/v.json
python3 - <<'PY'
import json
d = json.load(open('/tmp/v.json'))
print('  remote =', d.get('remote'))
print('  notice =', d.get('notice'))
PY

echo
echo "=== 2) 关键：从本机(127.0.0.1=助手)发一条"会让车动"的指令，必须被拒 ==="
curl -s -m 15 -o /tmp/r1.json -w "  前进指令 -> HTTP %{http_code}\n" \
  -X POST "$W/api/teleop?lin=1560&ang=90"
cat /tmp/r1.json; echo
curl -s -m 15 -o /tmp/r2.json -w "  点动指令 -> HTTP %{http_code}\n" \
  -X POST "$W/api/jog?dir=fwd&ms=300&spd=40"
cat /tmp/r2.json; echo
curl -s -m 15 -o /tmp/r3.json -w "  刹车指令 -> HTTP %{http_code}\n" \
  -X POST "$W/api/brake?sec=0.3"
cat /tmp/r3.json; echo

echo
echo "=== 3) 停车(中值)必须仍然放行 ==="
curl -s -m 15 -o /tmp/r4.json -w "  停车 -> HTTP %{http_code}\n" -X POST "$W/api/teleop/stop"
cat /tmp/r4.json; echo

echo
echo "=== 4) 助手不能自己打开这个开关 ==="
curl -s -m 15 -o /tmp/r5.json -w "  /api/remote?on=1 -> HTTP %{http_code}\n" -X POST "$W/api/remote?on=1"
cat /tmp/r5.json; echo

echo
echo "=== 5) 提醒接口 ==="
curl -s -m 15 -X POST "$W/api/notice?msg=%E6%B5%8B%E8%AF%95%E6%8F%90%E9%86%92&level=info"; echo
curl -s -m 15 $W/api/status | tr "," "\n" | grep -A2 '"notice"' | head -6

echo
echo "=== 6) 车依旧是停的 ==="
curl -s -m 15 $W/api/status | tr "," "\n" | grep -E '"lin"|"ang"|"latched"' | head -3
echo "=== 日志里的 [remote] 行 ==="
grep -a "\[remote\]\|\[notice\]" web.log | tail -8
echo DONE
