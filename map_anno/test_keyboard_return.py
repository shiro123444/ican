"""Exercise the installed keyboard loop with a fake clock and no ROS or serial I/O."""
import importlib.util
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch


SCRIPT = Path(__file__).resolve().parents[1] / "car/src/racecar/scripts/racecar_teleop.py"
STOP = (1500, 90)


def load_keyboard(path):
    class Node:
        def __init__(self, name):
            self.sent = []

        def create_publisher(self, msg, topic, depth):
            assert topic == '/teleop_cmd_vel'
            return SimpleNamespace(publish=lambda v: self.sent.append((v.linear.x, v.angular.z)))

    def twist():
        return SimpleNamespace(linear=SimpleNamespace(), angular=SimpleNamespace())

    modules = {'rclpy': SimpleNamespace(), 'rclpy.node': SimpleNamespace(Node=Node),
               'geometry_msgs.msg': SimpleNamespace(Twist=twist)}
    if sys.platform == 'win32':
        modules.update(termios=SimpleNamespace(), tty=SimpleNamespace())
    spec = importlib.util.spec_from_file_location('keyboard', path)
    keyboard = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(keyboard)
    return keyboard


def simulate(keyboard, keys, **params):
    clock = 0.0
    sequence = iter([*keys, '\x03'])

    def read_key(settings, timeout=0.1):
        nonlocal clock
        clock = round(clock + timeout, 9)
        return next(sequence)

    class Instance(keyboard.RacecarTeleop):
        def declare_parameter(self, key, default):
            return SimpleNamespace(value=params.get(key, default))

    terminal = SimpleNamespace(tcgetattr=lambda _: None, tcsetattr=lambda *_: None, TCSADRAIN=0)
    with patch.object(keyboard, 'getKey', read_key), patch.object(keyboard, 'termios', terminal), \
            patch.object(keyboard, 'time', SimpleNamespace(monotonic=lambda: clock), create=True), \
            patch.object(keyboard, 'print', lambda *_: None, create=True):
        node = Instance()
        node.run_teleop()
    assert len(node.sent) == len(keys) + 2 and node.sent[-2:] == [STOP, STOP]
    return node.sent[:-2]


class KeyboardReturnTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.kb = load_keyboard(SCRIPT)

    def test_factory_defaults(self):
        self.assertEqual(simulate(self.kb, ['i', 'j', '', 'l', 'k', ',', ' ']),
                         [(1544, 90), (1500, 160), STOP, (1500, 20), STOP, (1356, 90), STOP])

    def test_measured_sequence_both_sides_and_no_retrigger(self):
        for key, ang, pulse in [('l', 86, 1489), ('j', 94, 1511)]:
            sent = simulate(self.kb, [key] + [''] * 15, bench_mode=True, return_comp=True)
            self.assertEqual(sent[0], (1500, ang))
            pwm = [int(2500 - a * 2000 / 180 + .5) for _, a in sent]
            self.assertEqual(pwm[1:], [pulse] * 8 + [1500] * 7)

    def test_toggle_stops_and_clears_pending_return(self):
        sent = simulate(self.kb, ['1', 'l', '', '0', '', 'l', '', '1', ''])
        self.assertEqual(sent, [STOP, (1500, 20), (1500, 90.99), STOP, STOP,
                                (1500, 20), STOP, STOP, STOP])

    def test_bench_locks_motor_for_all_keys(self):
        sent = simulate(self.kb, [*'1wa', *self.kb.moveBindings, '', 'd', 's', '0', 'i'],
                        bench_mode=True)
        self.assertTrue(all(motor == 1500 and 86 <= turn <= 94 for motor, turn in sent))

    def test_straight_drive_uses_live_throttle_then_releases(self):
        sent = simulate(self.kb, ['u', 'i', '', 'o', 'i', 'k'], return_comp=True)
        self.assertEqual(sent, [(1544, 20), (1544, 90.99), (1500, 90.99),
                                (1544, 160), (1544, 89.01), STOP])

    def test_stop_and_reverse_cancel(self):
        for k in (' ', 'k', 'w', 's', 'a', 'd', '?', '0'):
            self.assertEqual(simulate(self.kb, ['j', '', k, ''], return_comp=True)[2:],
                             [STOP, STOP])
        self.assertEqual(simulate(self.kb, ['u', ',', ''], return_comp=True)[1:], [STOP, STOP])
        simulate(self.kb, ['l', ''], return_comp=True)  # Ctrl-C during pulse

    def test_deadline_and_stale_input(self):
        s = self.kb.SteeringReturn(90, True)
        self.assertEqual(s.step(86, 0), 86)
        self.assertEqual(s.step(90, 0.1), 90.99)
        s.step(90, 0.42)
        s.step(90, 0.85)
        self.assertAlmostEqual(s.poll_timeout(0.85), 0.05)
        self.assertEqual(s.step(90, 0.9), 90)
        s.step(94, 1)
        self.assertEqual(s.step(90, 2), 90)


if __name__ == '__main__':
    unittest.main()
