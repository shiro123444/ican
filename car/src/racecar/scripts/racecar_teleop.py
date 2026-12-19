#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

import json, math, os, pathlib, sys, select, termios, time, tty

msg = """
Control Your racecar!
Reading from the keyboard  and Publishing to Twist!
---------------------------
Moving around:
   u    i    o
   j    k    l
   m    ,    .

For Holonomic mode (strafing), hold down the shift key:
---------------------------
   U    I    O
   J    K    L
   M    <    >

space key, k : force stop
w/s: adjust throttle bias by 5
a/d: adjust turn amplitude by 2 degrees
1/0: enable/disable steering return compensation (stops throttle)
CTRL-C to quit
"""

moveBindings = {
    'i': (1, 0),
    'o': (1, 1),
    'j': (0, 1),
    'l': (0, -1),
    'u': (1, -1),
    ',': (-1, 0),
    '.': (-1, -1),
    'm': (-1, 1),
    'I': (1, 0),
    'O': (1, -1),
    'J': (0, 1),
    'L': (0, -1),
    'U': (1, 1),
    '<': (-1, 0),
    '>': (-1, -1),
    'M': (-1, 1),
}

def getKey(settings, timeout=0.1):
    tty.setraw(sys.stdin.fileno())
    try:
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if not rlist:
            return ''
        key = sys.stdin.read(1)
        if not key:
            raise EOFError('keyboard disconnected')
        return key
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

def vels(speed, turn):
    return "currently:\tspeed %s\tturn %s " % (speed, turn)

def clamp(value, min_value, max_value):
    return max(min_value, min(max_value, value))


class SteeringReturn:
    """Apply one opposite pulse when a turn ends. Never retain a throttle command."""

    # 11 us at 0.09 degrees/us. Positive teleop angles DECREASE the driver PWM.
    OFFSET_DEG = 11 * 0.09
    HOLD_SEC = 0.8

    def __init__(self, center, enabled=False):
        self.center = center
        self.enabled = enabled
        self.reset()

    def reset(self):
        self.side = 0
        self.until = None
        self.last_tick = None

    def poll_timeout(self, now):
        if self.until is None:
            return 0.1
        return clamp(self.until - now, 0.0, 0.1)

    def step(self, requested, now, cancel=False):
        if cancel or not self.enabled:
            self.reset()
            return requested
        # Forget stale steering after a suspended process or missed keyboard polls.
        if self.last_tick is not None and now - self.last_tick >= 0.5:
            self.reset()
        self.last_tick = now
        if requested != self.center:
            self.side = 1 if requested > self.center else -1
            self.until = None
            return requested
        if not self.side:
            return self.center
        if self.until is None:
            self.until = now + self.HOLD_SEC
        if now >= self.until:
            self.reset()
            return self.center
        return self.center - self.side * self.OFFSET_DEG


def _load_shared_turn_mid(default_mid=90.0):
    candidates = [
        os.environ.get('RACECAR_TRIM_FILE', ''),
        str(pathlib.Path(__file__).resolve().parents[3] / 'steer_trim.json'),
        os.path.expanduser('~/racecar/steer_trim.json'),
    ]
    for p in candidates:
        if not p or not os.path.isfile(p):
            continue
        try:
            raw = json.loads(pathlib.Path(p).read_text(encoding='utf-8'))
            if isinstance(raw, dict):
                if raw.get('neutral_servo_pwm') is not None and not isinstance(raw['neutral_servo_pwm'], bool):
                    u0 = int(round(float(raw['neutral_servo_pwm'])))
                    return round(90.0 + (1500 - u0) * 0.09, 3)
                if raw.get('deg') is not None and not isinstance(raw['deg'], bool):
                    d = float(raw['deg'])
                    if math.isfinite(d) and abs(d) <= 15.0:
                        return round(90.0 + d, 3)
        except Exception:
            pass
    return float(default_mid)


class RacecarTeleop(Node):
    def __init__(self):
        super().__init__('racecar_teleop')
        self.pub = self.create_publisher(Twist, '/teleop_cmd_vel', 5)
        # self.pub = self.create_publisher(Twist, '/cmd_vel', 5)
        # self.pub = self.create_publisher(Twist, '/car_cmd_vel', 5)

        self.settings = termios.tcgetattr(sys.stdin)
        # 15，20，23，25，27，30
        self.speed_start_value = 44   # can roll
        # self.speed_start_value = 27
        # self.speed_start_value = 35
        self.turn_start_value = 70  # max value
        self.speed_mid = 1500
        # ROS parameters default off for strict backward compatibility; pass
        # -p use_shared_trim:=true -p return_comp:=true for unified ground driving.
        use_shared = bool(self.declare_parameter('use_shared_trim', False).value)
        base_mid = _load_shared_turn_mid(90.0) if use_shared else 90
        self.turn_mid = self.declare_parameter('turn_mid', base_mid).value
        self.safe_steer_clamp = bool(self.declare_parameter('safe_steer_clamp', use_shared).value)
        self.bench_mode = self.declare_parameter('bench_mode', False).value
        enabled = self.declare_parameter('return_comp', False).value
        self.steering = SteeringReturn(self.turn_mid, enabled)
        self.forward_speed_limit = 1680
        self.reverse_speed_limit = 1330
        self.speed_bias = 0
        self.turn_bias = 0
        self.speed_add_once = 5
        self.turn_add_once = 2
        self.control_speed = self.speed_mid
        self.control_turn = self.turn_mid
        self.speed_dir = 0
        self.last_speed_dir = 0
        self.last_control_speed = self.control_speed
        self.last_control_turn = self.control_turn
        self.run = 0

    def limit_speed(self, speed):
        return clamp(speed, self.reverse_speed_limit, self.forward_speed_limit)

    def max_speed_bias(self):
        return max(0, self.forward_speed_limit - self.speed_mid - self.speed_start_value)

    def run_teleop(self):
        try:
            print(msg)
            print('bench_mode=%s  return_comp=%s  center=%s' %
                  (self.bench_mode, self.steering.enabled, self.turn_mid))
            while True:
                key = getKey(self.settings, self.steering.poll_timeout(time.monotonic()))
                twist = Twist()
                # Only a normal release or a straight drive may complete a turn.
                cancel = key != '' and key not in moveBindings
                if key in moveBindings:
                    self.run = 1
                    self.speed_dir = moveBindings[key][0]
                    if self.speed_dir != 0 and self.speed_dir + self.last_speed_dir == 0:  # Reverse
                        cancel = True
                        self.control_speed = self.speed_mid
                        self.last_speed_dir = self.speed_dir
                        self.control_turn = self.turn_mid
                    else:
                        if self.speed_dir > 0:
                            self.control_speed = self.speed_dir * (self.speed_start_value + self.speed_bias) + self.speed_mid
                        elif self.speed_dir < 0:
                            self.control_speed = self.speed_dir * (self.speed_start_value + self.speed_bias) + self.speed_mid - 100
                        else:
                            self.control_speed = 1500
                        self.control_speed = self.limit_speed(self.control_speed)
                        amplitude = 4 if self.bench_mode else self.turn_start_value + self.turn_bias
                        raw_turn = moveBindings[key][1] * amplitude + self.turn_mid
                        self.control_turn = clamp(raw_turn, 56.0, 124.0) if self.safe_steer_clamp else raw_turn
                        self.last_speed_dir = self.speed_dir
                    self.last_control_speed = self.control_speed
                    self.last_control_turn = self.control_turn
                elif key in ('1', '0'):
                    self.steering.enabled = key == '1'
                    self.run = 0
                elif key == ' ' or key == 'k':
                    self.speed_dir = 0
                    self.last_speed_dir = 0
                    self.control_speed = self.speed_mid
                    self.control_turn = self.turn_mid
                    self.run = 0
                elif key == 'w':
                    self.speed_bias += self.speed_add_once
                    max_bias = self.max_speed_bias()
                    if self.speed_bias >= max_bias:
                        self.speed_bias = max_bias
                    else:
                        self.last_control_speed = self.limit_speed(
                            self.last_control_speed + self.speed_add_once
                        )
                    self.run = 0
                elif key == 's':
                    self.speed_bias -= self.speed_add_once
                    self.last_control_speed = self.limit_speed(
                        self.last_control_speed - self.speed_add_once
                    )
                    if self.speed_bias <= 0:
                        self.speed_bias = 0
                    self.run = 0
                elif key == 'a':
                    self.turn_bias += self.turn_add_once
                    self.last_control_turn = self.last_control_turn + self.turn_add_once
                    if self.turn_bias >= 80:
                        self.turn_bias = 80
                    self.run = 0
                elif key == 'd':
                    self.turn_bias -= self.turn_add_once
                    self.last_control_turn = self.last_control_turn - self.turn_add_once
                    if self.turn_bias <= 0:
                        self.turn_bias = 0
                    self.run = 0
                else:
                    self.run = 0
                speed = self.control_speed if self.run and not self.bench_mode else self.speed_mid
                requested = self.control_turn if self.run else self.turn_mid
                turn = self.steering.step(requested, time.monotonic(), cancel=cancel)
                twist.linear.x = float(speed)
                twist.angular.z = float(turn)
                self.pub.publish(twist)
                print(vels(speed, turn), 'return_comp=%s bench_mode=%s' %
                      (self.steering.enabled, self.bench_mode))
                if key == '\x03':  # for ctrl + c exit
                    break
        except Exception as e:
            print(e)
        finally:
            twist = Twist()
            twist.linear.x = float(self.speed_mid)
            twist.angular.z = float(self.turn_mid)
            self.pub.publish(twist)
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)

def main(args=None):
    rclpy.init(args=args)
    node = RacecarTeleop()
    node.run_teleop()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
