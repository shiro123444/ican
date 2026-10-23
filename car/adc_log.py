#!/usr/bin/env python3
# 被动记录 6 路 ADC（每 3 秒一条），用来抓"电池电压变化"（比如插/拔充电器）
# 用法: python3 adc_log.py [输出文件] [时长秒]
import time, sys

D = "/sys/bus/iio/devices/iio:device0"


def rd():
    r = []
    for i in range(6):
        try:
            r.append(int(open(f"{D}/in_voltage{i}_raw").read()))
        except Exception:
            r.append(-1)
    return r


out = sys.argv[1] if len(sys.argv) > 1 else "/tmp/adc_log.csv"
dur = float(sys.argv[2]) if len(sys.argv) > 2 else 1800.0
sc = 0.7326
t0 = time.time()
with open(out, "w") as f:
    f.write("t_sec,ch0,ch1,ch2,ch3,ch4,ch5,ch0_mV,ch1_mV,ch2_mV\n")
    while time.time() - t0 < dur:
        r = rd()
        f.write(",".join([f"{time.time()-t0:.1f}"] + [str(x) for x in r] +
                         [f"{r[0]*sc:.1f}", f"{r[1]*sc:.1f}", f"{r[2]*sc:.1f}"]) + "\n")
        f.flush()
        time.sleep(3)
