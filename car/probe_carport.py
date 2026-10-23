#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""抓 /dev/car 的原始字节，看里面到底有没有"底盘回报"（电量/编码器）。
只读，不干扰驱动。
"""
import os
import time
import termios

fd = os.open("/dev/car", os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)

# 打印当前 termios，看看是不是被回声/回环了
try:
    a = termios.tcgetattr(fd)
    ifl, ofl, cfl, lfl, isp, opl, ccl = a
    print("termios: iflag=0x%x oflag=0x%x cflag=0x%x lflag=0x%x" % (ifl, ofl, cfl, lfl))
    print("  ECHO=%s ECHOE=%s ICANON=%s" %
          (bool(lfl & termios.ECHO), bool(lfl & termios.ECHOE),
           bool(lfl & termios.ICANON)))
except Exception as e:  # noqa: BLE001
    print("tcgetattr:", e)

buf = bytearray()
t0 = time.time()
while time.time() - t0 < 1.0:
    try:
        b = os.read(fd, 65536)
        if b:
            buf += b
    except BlockingIOError:
        time.sleep(0.005)
    except OSError as e:
        print("read err:", e)
        break
os.close(fd)

print(f"\n1 秒收到 {len(buf)} 字节  ({len(buf)/1.0:.0f} B/s)")
open("/tmp/car_raw.bin", "wb").write(bytes(buf))

# 按 7 字节帧切，统计
print("\n--- 前 3 帧 ---")
for i in range(min(3, len(buf) // 7)):
    print("  ", buf[i * 7:i * 7 + 7].hex(" "))

known = bytes([0xAA, 0xDC, 0x05, 0xDC, 0x05, 0xC2, 0x55])
other = bytearray()
i = 0
nframe = 0
while i + 7 <= len(buf):
    if buf[i:i + 7] == known:
        nframe += 1
        i += 7
    else:
        other += buf[i:i + 7]
        i += 7
print(f"\n--- 与'1500/1500'完全相同的 7 字节帧: {nframe} 个 ---")
print(f"--- 不匹配的字节组: {len(other)} 字节 ---")
if other:
    print("    前 200 字节:", other[:200].hex(" "))
    # 从中找帧头 aa..55
    print("    其中 0xaa 出现:", other.count(0xAA), "次; 0x55:", other.count(0x55), "次")

# 找所有 aa ... 55 模式
print("\n--- 扫描所有 0xAA 开头的候选帧（前 20 个）---")
cnt = 0
for idx in range(len(buf) - 7):
    if buf[idx] == 0xAA and buf[idx + 6] == 0x55:
        m = buf[idx + 1] | (buf[idx + 2] << 8)
        s = buf[idx + 3] | (buf[idx + 4] << 8)
        ck = sum(buf[idx + 1:idx + 5]) & 0xFF
        ok = "OK" if ck == buf[idx + 5] else "校验错"
        if m != 1500 or s != 1500 or cnt < 5:
            print(f"   pos={idx:<8} motor={m:<6} servo={s:<6} {ok}")
            cnt += 1
        if cnt > 20:
            break
if cnt == 0:
    print("   全部都是 motor=1500 servo=1500（即驱动自己发的停车帧）")
print("DONE")
