#!/usr/bin/env python3
# 只测电源、绝不动车：给 CPU 加负载（电流上去），看哪一路 ADC 跟着"掉"
# 跟着掉的那一路 = 它测的是供电轨（可能就是电池）
import time, os, multiprocessing as mp

D = "/sys/bus/iio/devices/iio:device0"
NCH = 6


def read_raw():
    r = []
    for i in range(NCH):
        try:
            r.append(int(open(f"{D}/in_voltage{i}_raw").read()))
        except Exception:
            r.append(0)
    return r


def stats(k):
    acc = [[] for _ in range(NCH)]
    for _ in range(k):
        for i, v in enumerate(read_raw()):
            acc[i].append(v)
        time.sleep(0.05)
    out = []
    for i in range(NCH):
        v = acc[i]
        m = sum(v) / len(v)
        sd = (sum((x - m) ** 2 for x in v) / len(v)) ** 0.5
        out.append((m, sd))
    return out


def spin(_):
    while True:
        x = 0
        for _ in range(200000):
            x += 1


def line(tag, s):
    txt = f"{tag:<10}"
    for i, (m, sd) in enumerate(s):
        txt += f" ch{i}={m:7.1f}+-{sd:3.1f}"
    print(txt, flush=True)


sc = float(open(f"{D}/in_voltage0_scale").read().strip())
print(f"scale = {sc} mV/LSB (12bit -> 满量程 {sc*4096/1000:.2f} V)")
print(f"核数 = {os.cpu_count()}")

print("=== 1) 静置基线 ===")
base = stats(40)
line("idle", base)

print("=== 2) 每个核一个忙循环，跑 45 秒（只吃电，不动车）===")
procs = [mp.Process(target=spin, args=(0,), daemon=True) for _ in range(os.cpu_count())]
for p in procs:
    p.start()
time.sleep(2)
t0 = time.time()
series = []
while time.time() - t0 < 45:
    series.append(stats(20))
    line(f"+{int(time.time()-t0)}s", series[-1])
    print("           loadavg:", open("/proc/loadavg").read().split()[0], flush=True)
for p in procs:
    p.terminate()
for p in procs:
    p.join(timeout=2)

print("=== 3) 停载后 ===")
time.sleep(6)
after = stats(40)
line("cool", after)

print()
print("=== 每路在负载下的变化（负 = 电压掉了）===")
for i in range(NCH):
    lo = min(s[i][0] for s in series)
    dl = lo - base[i][0]
    d2 = after[i][0] - base[i][0]
    print(f"  ch{i}: 静置 {base[i][0]:7.1f} | 负载最低 {lo:7.1f} "
          f"(Δ{dl:+6.1f} LSB = {dl*sc:+7.2f} mV) | 停载后 {after[i][0]:7.1f} (Δ{d2:+6.1f})")
print()
print("判读：某一路明显掉、停载后回弹 => 它接的是供电轨。")
print(f"      若它=电池，则 11.39V 对应分压比 ≈ {11390/ (base[0][0]*sc if base[0][0] else 1):.2f} (ch0 为例)")
for i in range(NCH):
    if base[i][0] > 10:
        print(f"      ch{i} 当前 {base[i][0]*sc/1000:.3f} V -> 若接电池(11.39V) 分压比 = {11390/(base[i][0]*sc):.2f}")
