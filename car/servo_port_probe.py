#!/usr/bin/env python3
"""到底哪个串口是底盘？

工厂的 udev 规则是按 USB 物理口绑名字的（2-1.4->car, 2-1.2->imu），
两个口用的都是同一款 CH340 芯片，从软件上没法直接区分。
如果线被插到了别的口，/dev/car 和 /dev/imu 就会互换 —— 那样驱动就是在往
IMU 板子上发底盘指令，车当然一步都不动。

做法：分别往 /dev/car 和 /dev/imu 写"只打方向、电机中值"的帧（物理上车不会走），
     看哪一次前轮会摆。
"""
import os
import select
import time

MOTOR_NEUTRAL = 1500
SERVO_LEFT = 1833     # ang=60
SERVO_RIGHT = 1167    # ang=120
SERVO_MID = 1500


def make_frame(motor, servo):
    b = [0xAA, motor & 0xFF, (motor >> 8) & 0xFF, servo & 0xFF, (servo >> 8) & 0xFF]
    b.append(sum(b[1:5]) & 0xFF)
    b.append(0x55)
    return bytes(b)


def sweep(path, label):
    try:
        fd = os.open(path, os.O_RDWR | os.O_NONBLOCK | os.O_NOCTTY)
    except Exception as exc:  # noqa: BLE001
        print(f"  {label}: 打不开 {path}: {exc}")
        return
    print(f"  {label}: 开始往 {path} 发方向（左->右->中，共 ~9 秒）——请盯着前轮！")
    for servo, tag in ((SERVO_LEFT, "左"), (SERVO_RIGHT, "右"), (SERVO_MID, "中")):
        print(f"     -> {tag} ({servo})")
        t0 = time.time()
        while time.time() - t0 < 3.0:
            try:
                os.write(fd, make_frame(MOTOR_NEUTRAL, servo))
            except Exception:  # noqa: BLE001
                pass
            # 顺手把回读到的数据丢掉，防止缓冲堆满
            r, _, _ = select.select([fd], [], [], 0.02)
            if r:
                try:
                    os.read(fd, 4096)
                except BlockingIOError:
                    pass
            time.sleep(0.02)
    os.close(fd)


def main():
    print("=== 第一步：往 /dev/car 发方向 ===")
    sweep("/dev/car", "A")
    time.sleep(2.0)
    print()
    print("=== 第二步：往 /dev/imu 发方向 ===")
    sweep("/dev/imu", "B")
    print()
    print("请回答：A（/dev/car）和 B（/dev/imu）哪一次前轮会摆？")
    print("  · A 会摆  -> /dev/car 是对的，问题在底盘供电/电机那一路")
    print("  · B 会摆  -> **两个口插反了**！底盘其实接在 2-1.2（现在是 /dev/imu）上，")
    print("              这就是车一步都不动的原因 —— 改 udev 规则或把线插回去即可")
    print("  · 都不摆  -> 底盘整块没通电 / 或舵机电源没开")


main()
