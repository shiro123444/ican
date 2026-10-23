#!/bin/bash
# 恢复避障阈值 + 抓一帧 + 打印状态（退开后看箱子还在不在前面）
W=http://127.0.0.1:8088
curl -s -X POST "$W/api/guard?on=1&dist=0.8&angle=35" >/dev/null
curl -s -X POST "$W/api/teleop/stop" >/dev/null
sleep 0.5
curl -s -o /tmp/frame.jpg "$W/stream.mjpg" --max-time 6 2>/dev/null
python3 - <<'PY'
import urllib.request
try:
    data = b""
    r = urllib.request.urlopen("http://127.0.0.1:8088/stream.mjpg", timeout=8)
    while len(data) < 900000:
        c = r.read(8192)
        if not c:
            break
        data += c
        i = data.find(b"\xff\xd8")
        j = data.find(b"\xff\xd9", i + 2)
        if i >= 0 and j > i:
            open("/tmp/frame.jpg", "wb").write(data[i:j + 2])
            print("  抓帧 OK: %d 字节" % (j + 2 - i))
            break
except Exception as e:
    print("  抓帧失败:", e)
PY
echo
curl -s -m 20 "$W/api/status" | python3 -c "
import sys,json
d=json.load(sys.stdin); g=(d.get('guard') or {}); n=(g.get('nearest') or {})
print('  避障 dist=%s yaw=%s 偏置=%s'%(g.get('dist'),g.get('yaw'),g.get('off')))
print('  车头净距=%s 原始=%s  最近回波=%s m @ %s°'%(g.get('front'),g.get('front_raw'),n.get('dist'),n.get('car_deg')))
print('  八方向原始: '+'  '.join('%s:%s'%(k,(g.get('sectors_raw') or {}).get(k)) for k in ('0','45','90','135','180','225','270','315')))
"
