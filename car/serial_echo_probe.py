#!/usr/bin/env python3
"""判断 /dev/car 上源源不断的数据，到底是"我们写出去的回声（回环）"，
还是"底盘主动发出来的"。

做法：往串口写一帧"特征帧"（电机 1501 ≈ 中值，物理上不会动），
     同时读串口，看这一帧会不会原样回来。
  · 原样回来   -> TX 被接到了 RX（回环），说明底盘根本没在收我们的帧 → 硬件/接线问题
  · 从来不出现 -> 那些数据是底盘自己发的（底盘板活着），问题在电机供电那一路
"""
import os
import select
import time

DEV = "/dev/car"


def make_frame(motor, servo):
    b = [0xAA, motor & 0xFF, (motor >> 8) & 0xFF, servo & 0xFF, (servo >> 8) & 0xFF]
    b.append(sum(b[1:5]) & 0xFF)
    b.append(0x55)
    return bytes(b)


def main():
    fd = os.open(DEV, os.O_RDWR | os.O_NONBLOCK | os.O_NOCTTY)

    def drain(dur):
        buf = b""
        t0 = time.time()
        while time.time() - t0 < dur:
            r, _, _ = select.select([fd], [], [], 0.2)
            if r:
                try:
                    d = os.read(fd, 4096)
                except BlockingIOError:
                    continue
                buf += d
        return buf

    def frames(buf):
        out = {}
        for i in range(0, len(buf) - 6, 7):
            f = buf[i:i + 7]
            if f[0] == 0xAA and f[6] == 0x55:
                key = f.hex(" ")
                out[key] = out.get(key, 0) + 1
        return sorted(out.items(), key=lambda kv: -kv[1])[:5]

    base = drain(2.0)
    print(f"写入前 2 秒收到 {len(base)} 字节（{len(base)/2:.0f} B/s）")
    print("  最常见的帧:", frames(base))

    test = make_frame(1501, 1500)
    print(f"写入特征帧: {test.hex(' ')}   (电机 1501≈中值 / 舵机 1500，物理上不会动)")
    for _ in range(6):
        os.write(fd, test)
        time.sleep(0.08)

    after = drain(2.5)
    print(f"写入后 2.5 秒收到 {len(after)} 字节（{len(after)/2.5:.0f} B/s）")
    print("  最常见的帧:", frames(after))
    back = after.find(test)
    print("  特征帧原样回来了吗:", "**是 → 串口在回环**" if back >= 0 else "**没有**")
    if back >= 0:
        print("  结论：写出去的东西直接出现在接收端 —— TX/RX 被接到一起了（线/座/底盘板），"
              "底盘根本没有收到指令。这是硬件问题。")
    else:
        print("  结论：接收端的数据不是我们的回声，是对方主动发的 —— 底盘板是活的；"
              "车不动要往电机供电（电池/电机开关/驱动）那一路查。")
    os.close(fd)


main()
