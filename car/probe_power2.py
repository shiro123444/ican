#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""排查两件事（纯只读，不动车、不改配置）：
  A) 底盘 MCU 会不会在 /dev/car 上"回报"数据（驱动只管写，从不读）
  B) PMIC ADC 的 6 个通道稳不稳（稳=常量/空闲脚，会飘=真在测量）
"""
import os
import time
import glob

print("=" * 60)
print("A) 被动监听 /dev/car（只读打开，不干扰驱动的写）")
print("=" * 60)
try:
    fd = os.open("/dev/car", os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
    got = bytearray()
    t0 = time.time()
    while time.time() - t0 < 3.0:
        try:
            b = os.read(fd, 4096)
            if b:
                got += b
        except BlockingIOError:
            time.sleep(0.02)
        except OSError as e:
            print("  读出错:", e)
            break
    os.close(fd)
    print(f"  3 秒内收到 {len(got)} 字节")
    if got:
        hexs = got[:120].hex(" ")
        print("  前 120 字节(hex):", hexs)
        # 尝试常见帧头
        for h in (b"\xaa", b"\x55", b"\x01\x03"):
            print(f"  含 {h.hex(' ')}: {got.count(h[0]) if len(h)==1 else got.count(h)} 次")
    else:
        print("  → MCU 不主动回报（或只应答查询）")
except Exception as e:  # noqa: BLE001
    print("  打不开 /dev/car:", e)

print()
print("=" * 60)
print("B) PMIC ADC 通道稳定性（2 秒 / 20 次采样）")
print("=" * 60)
dev = None
for d in sorted(glob.glob("/sys/bus/iio/devices/iio:device*")):
    try:
        nm = open(os.path.join(d, "name")).read().strip()
    except Exception:  # noqa: BLE001
        continue
    if "spm8821" in nm or "adc" in nm:
        dev = d
        break
if not dev:
    print("  没找到 ADC")
else:
    print("  ", dev)
    nch = 0
    for f in sorted(glob.glob(os.path.join(dev, "in_voltage*_raw"))):
        nch += 1
    print(f"  通道数: {nch}")
    samples = {i: [] for i in range(nch)}
    for _ in range(20):
        for i in range(nch):
            try:
                samples[i].append(
                    int(open(os.path.join(dev, f"in_voltage{i}_raw")).read()))
            except Exception:  # noqa: BLE001
                samples[i].append(-1)
        time.sleep(0.1)
    try:
        scale = float(open(os.path.join(dev, "in_voltage0_scale")).read())
    except Exception:  # noqa: BLE001
        scale = 0
    print(f"  scale = {scale} mV/LSB")
    print()
    print("  通道   最小   最大   平均    峰峰   mV(平均)   判读")
    for i in range(nch):
        s = [x for x in samples[i] if x >= 0]
        if not s:
            continue
        mn, mx = min(s), max(s)
        av = sum(s) / len(s)
        pp = mx - mn
        if mn == mx == 0:
            verdict = "恒 0（未接/未使能）"
        elif pp == 0:
            verdict = "完全不动（像是常量）"
        elif pp <= 2:
            verdict = "轻微噪声（可能在测量）"
        else:
            verdict = "★ 明显波动（真在测量）"
        print(f"  {i:>4}  {mn:>6} {mx:>6} {av:>7.1f} {pp:>6}  {av*scale:>8.1f}   {verdict}")

print()
print("=" * 60)
print("C) 参考：电源轨（fixed regulator，标称值不是实测）")
print("=" * 60)
for d in sorted(glob.glob("/sys/class/regulator/regulator.*")):
    try:
        n = open(os.path.join(d, "name")).read().strip()
        v = open(os.path.join(d, "microvolts")).read().strip()
    except Exception:  # noqa: BLE001
        continue
    if "12v" in n or "vcc4v0" in n or "dcdc" in n:
        print(f"  {n:<22} {v} uV")
print("DONE")
