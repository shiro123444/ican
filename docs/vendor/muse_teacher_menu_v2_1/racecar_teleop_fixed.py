#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# MUSE_CALIBRATION_V1
"""Vehicle keyboard teleop: bounded key lease and explicit neutral on reversal.
ESC-specific brake/arming sequences are NOT guessed here.
"""
import json
from pathlib import Path
import select
import signal
import sys
import termios
import time
import tty
sys.path.insert(0, str(Path(__file__).resolve().parent))
from muse_teleop_logic import Motion
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

CONFIG = Path('/home/bianbu/racecar/calibration/muse_calibration.json')


def main():
    data = json.loads(CONFIG.read_text(encoding='utf-8'))['values']
    motor, servo = data['motor_stop'], data['servo_center']
    if type(motor) is not int or type(servo) is not int or not (1330 <= motor <= 1680 and 1470 <= servo <= 1590):
        raise RuntimeError('Invalid calibration; refusing to start teleop')
    state = Motion(motor, servo)
    rclpy.init()
    node = Node('racecar_teleop')
    pub = node.create_publisher(Twist, '/teleop_cmd_vel', 5)
    settings = termios.tcgetattr(sys.stdin)
    def emit(value, angle):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(value), float(angle)
        pub.publish(msg)
    def terminate(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    print('i=forward ,=reverse u/o/m/.=turn+move j/l=steer k/space=stop w/s=throttle Ctrl+C=exit')
    print('Motion expires 0.8s after last motion key; direction change pauses at neutral >=0.5s.')
    print('These values are software behavior, not a verified ESC brake sequence. Keep power cut-off ready.')
    last_print = 0.0
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            ready, _, _ = select.select([sys.stdin], [], [], 0.02)
            key = sys.stdin.read(1) if ready else ''
            if ready and key == '':
                break
            now = time.monotonic()
            if key:
                state.key(key, now)
            if key == '\x03':
                break
            value, angle = state.sample(now)
            emit(value, angle)
            rclpy.spin_once(node, timeout_sec=0)
            if now - last_print >= 0.5:
                print('Published motor=%d steering_angle=%.3f' % (value, angle))
                last_print = now
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for _ in range(5):
                emit(motor, state.angle_center)
                time.sleep(0.02)
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
