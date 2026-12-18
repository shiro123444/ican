"""Pure state machine. No ROS, serial or hardware access."""

MOTOR_MIN, MOTOR_MAX = 1330, 1680  # Existing vehicle teleop limits, not measured limits.
HOLD_SECONDS = 0.8              # Last motion key expires; no indefinite latching.
NEUTRAL_SECONDS = 0.5           # Software direction-change pause, not ESC calibration.
BINDINGS = {'i': (1, 0), 'u': (1, -1), 'o': (1, 1),
            'j': (0, 1), 'l': (0, -1), ',': (-1, 0),
            'm': (-1, 1), '.': (-1, -1)}
BINDINGS.update({'I': (1, 0), 'O': (1, -1), 'J': (0, 1),
                 'L': (0, -1), 'U': (1, 1), '<': (-1, 0),
                 '>': (-1, -1), 'M': (-1, 1)})


class Motion:
    def __init__(self, motor_stop, servo_center):
        self.motor_stop = motor_stop
        self.angle_center = (2500.0 - servo_center) * 180.0 / 2000.0
        self.direction = 0
        self.turn = 0
        self.last_direction = 0
        self.neutral_since = 0.0
        self.ready_at = 0.0
        self.expires = 0.0
        self.speed_bias = 0

    def stop(self, now):
        if self.direction:
            self.neutral_since = now
        self.direction = self.turn = 0
        self.expires = 0.0

    def key(self, key, now):
        if key in (' ', 'k', '\x03'):
            self.stop(now)
        elif key in ('w', 's'):
            self.speed_bias = max(0, min(100, self.speed_bias + (5 if key == 'w' else -5)))
            self.stop(now)
        elif key in BINDINGS:
            direction, turn = BINDINGS[key]
            if direction and direction != self.direction:
                switching = self.last_direction and direction != self.last_direction
                if switching:
                    start_neutral = self.neutral_since if self.direction == 0 else now
                    self.ready_at = max(now, start_neutral + NEUTRAL_SECONDS)
                else:
                    self.ready_at = now
            elif direction == 0:
                if self.direction:
                    self.neutral_since = now
                self.ready_at = now
            # Repeated keys do not restart the neutral countdown.
            self.direction, self.turn = direction, turn
            self.expires = max(now, self.ready_at) + HOLD_SECONDS

    def sample(self, now):
        if now >= self.expires:
            self.stop(now)
        if now < self.ready_at or not self.direction:
            motor = self.motor_stop
        else:
            offset = 44 + self.speed_bias if self.direction > 0 else -144 - self.speed_bias
            motor = max(MOTOR_MIN, min(MOTOR_MAX, self.motor_stop + offset))
            self.last_direction = self.direction
        angle = self.angle_center - self.turn * 55 if self.expires > now and now >= self.ready_at else self.angle_center
        return int(motor), max(0.0, min(180.0, angle))
