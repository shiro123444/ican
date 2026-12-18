#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MUSE racecar teacher tool; Python 3 standard library only.
Default command is read-only inspect. Never import/run the vehicle project.
Protocol verified from art_racecar_driver.cpp on the inspected vehicle.
"""
import argparse
import ast
import copy
import difflib
import hashlib
import json
import os
from pathlib import Path
import select
import signal
import stat
import struct
import sys
import tempfile
import threading
import time

# ---------- TEACHER CONFIGURATION ----------
# These paths/serial settings were read from THIS vehicle, not an Orange Pi.
PROJECT = Path('/home/bianbu/racecar')
DEVICE = '/dev/car'                 # Previously /dev/car -> ttyUSB1; recheck.
BAUD = 38400
SERVO_CANDIDATE = 1530              # Existing launch value, NOT measured center.
MOTOR_CANDIDATE = 1500              # Existing code value, NOT verified neutral.
# Deliberately narrow SOFTWARE guards, NOT measured mechanical/ESC limits.
# Do not enlarge these just to force motion; ask the teacher to check hardware.
MOTOR_BOUNDS = (1440, 1560)
SERVO_BOUNDS = (1470, 1590)
PREVIEW_SECONDS = 1.0
RETURN_OFFSET = 30                  # Relative command units, not degrees.
INPUT_TIMEOUT = 30.0
RATE_HZ = 50
# All numbers below are protocol PWM command units. Actual microseconds, PWM
# frequency, servo limits and MCU loss-of-link failsafe need physical verification.
# ------------------------------------------

MARKER = '# MUSE_CALIBRATION_V1'
VERSION = '1.1'


class InvalidInput(RuntimeError):
    """Operator input rejected before any command is sent."""


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def ask(prompt, timeout=INPUT_TIMEOUT):
    print(prompt, end='', flush=True)
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    if not ready:
        raise TimeoutError('输入超时。正在尝试归中停转；请检查车辆。')
    line = sys.stdin.readline()
    if not line:
        raise EOFError('终端输入已断开')
    return line.strip()


def confirm(word, message):
    require(ask(message + '\n请输入 ' + word + ' 确认: ') == word, '未确认，已取消')


def bounded(value, limits):
    if not (type(value) is int and limits[0] <= value <= limits[1]):
        raise InvalidInput('数值越界，只允许 %s..%s' % limits)
    return value


def packet(motor, servo):
    require(0 <= motor <= 65535 and 0 <= servo <= 65535, '协议值越界')
    payload = struct.pack('<HH', motor, servo)
    return b'\xaa' + payload + bytes([sum(payload) & 255, 0x55])


def read_config(path):
    data = json.loads(path.read_text(encoding='utf-8'))
    require(data.get('schema') == 1, '配置 schema 不支持')
    v = data['values']
    bounded(v['motor_stop'], MOTOR_BOUNDS)
    bounded(v['servo_center'], SERVO_BOUNDS)
    return data


def atomic_bytes(path, content):
    new_dirs = []
    parent = path.parent
    while not parent.exists():
        new_dirs.append(parent)
        parent = parent.parent
    path.parent.mkdir(parents=True, exist_ok=True)
    # Only newly created directories, never existing project permissions.
    # Normal ROS users must traverse a directory created under sudo/umask 077.
    for directory in reversed(new_dirs):
        os.chmod(directory, 0o755)
    mode = stat.S_IMODE(path.stat().st_mode) if path.exists() else 0o600
    fd, name = tempfile.mkstemp(prefix='.' + path.name + '.', dir=str(path.parent))
    try:
        with os.fdopen(fd, 'wb') as f:
            f.write(content)
            f.flush()
            os.fsync(f.fileno())
        os.chmod(name, mode)
        os.replace(name, path)
    finally:
        if os.path.exists(name):
            os.unlink(name)


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def save_config(path, data):
    raw = (json.dumps(data, ensure_ascii=False, indent=2) + '\n').encode('utf-8')
    old = path.read_bytes() if path.exists() else b''
    if path.exists():
        backup = path.with_name(path.name + '.bak.' + str(time.time_ns()))
        atomic_bytes(backup, old)
        print('配置备份:', backup)
    missing_dirs = []
    parent = path.parent
    while not parent.exists():
        missing_dirs.append(parent)
        parent = parent.parent
    atomic_bytes(path, raw)
    # Calibration contains no credentials. Normal bianbu ROS processes must
    # be able to read a file produced by sudo; never leave it root-only.
    for directory in reversed(missing_dirs):
        os.chmod(directory, 0o755)
    os.chmod(path, 0o644)
    require(read_config(path) == data, '配置回读校验失败')
    print(''.join(difflib.unified_diff(old.decode('utf-8').splitlines(True),
          raw.decode('utf-8').splitlines(True), fromfile='old', tofile=str(path))))
    print('已落盘并回读验证:', path)


def conflicts(device):
    """Root required for live operations. Snapshots cannot guarantee exclusion."""
    target = os.path.realpath(device)
    owners, controllers, denied = [], [], []
    for proc in Path('/proc').glob('[0-9]*'):
        if int(proc.name) == os.getpid():
            continue
        try:
            cmd = (proc / 'cmdline').read_bytes().replace(b'\0', b' ').decode('utf-8', 'replace')
            if 'racecar_driver_node' in cmd or 'racecar_teleop.py' in cmd:
                controllers.append((proc.name, cmd[:240]))
            for fd in (proc / 'fd').iterdir():
                try:
                    if os.path.realpath(str(fd)) == target:
                        owners.append((proc.name, cmd[:240]))
                        break
                except FileNotFoundError:
                    pass
        except (FileNotFoundError, ProcessLookupError):
            pass
        except PermissionError:
            denied.append(proc.name)
    return owners, controllers, denied


def ensure_no_conflicts(device):
    require(sys.platform.startswith('linux') and os.geteuid() == 0,
            '实车操作/应用配置请用 sudo；需要完整检查进程占用。')
    owners, controllers, denied = conflicts(device)
    for row in owners + controllers:
        print('冲突候选 PID=%s %s' % row)
    require(not owners and not controllers and not denied,
            '存在占用/控制进程或权限盲区。请老师核实并正常退出相关底盘程序，再重试；脚本不杀进程。')


class Serial:
    def __init__(self, device):
        import fcntl
        import termios
        self.fd = None
        fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            require(hasattr(termios, 'TIOCEXCL'), '系统没有 TIOCEXCL，拒绝实车操作')
            fcntl.ioctl(fd, termios.TIOCEXCL)
            attrs = termios.tcgetattr(fd)
            self.original = copy.deepcopy(attrs)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0
            speed = getattr(termios, 'B' + str(BAUD))
            attrs[4] = attrs[5] = speed
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            self.fd = fd
        except BaseException:
            os.close(fd)
            raise

    def send(self, motor, servo):
        raw = packet(motor, servo)
        deadline = time.monotonic() + 0.25
        while raw:
            remain = deadline - time.monotonic()
            require(remain > 0, '串口写入超时；请立即切断动力')
            _, ready, _ = select.select([], [self.fd], [], remain)
            require(ready, '串口不可写；请立即切断动力')
            try:
                count = os.write(self.fd, raw)
            except BlockingIOError:
                continue
            require(count > 0, '串口断开；请立即切断动力')
            raw = raw[count:]

    def close(self):
        import termios
        if self.fd is not None:
            fd, self.fd = self.fd, None
            try:
                termios.tcsetattr(fd, termios.TCSANOW, self.original)
                # Closing alone may leave exclusive mode set on a tty.
                import fcntl
                fcntl.ioctl(fd, termios.TIOCNXCL)
            finally:
                os.close(fd)


class Output:
    """Independent command lease: returns to neutral without terminal input."""
    def __init__(self, transport, motor, servo):
        self.transport = transport
        self.neutral = (motor, servo)
        self.request = self.neutral
        self.until = 0.0
        self.error = None
        self.lock = threading.Lock()
        self.event = threading.Event()
        self.thread = threading.Thread(target=self.worker, daemon=True)

    def start(self):
        # First packet is the explicit provisional/verified neutral, never throttle.
        self.transport.send(*self.neutral)
        self.thread.start()

    def worker(self):
        try:
            while not self.event.is_set():
                with self.lock:
                    value = self.request if time.monotonic() < self.until else self.neutral
                self.transport.send(*value)
                self.event.wait(1.0 / RATE_HZ)
        except BaseException as exc:
            self.error = exc
            try:
                self.transport.send(*self.neutral)
            except Exception:
                pass
            self.event.set()

    def check(self):
        if self.error:
            raise RuntimeError('输出失败，请立即切断动力: ' + str(self.error))

    def set_neutral(self, motor, servo):
        with self.lock:
            self.neutral = self.request = (motor, servo)
            self.until = 0
        self.check()

    def preview(self, motor, servo, seconds=PREVIEW_SECONDS):
        require(0 < seconds <= 2.0, '单次试验必须在 0..2 秒内')
        bounded(motor, MOTOR_BOUNDS)
        bounded(servo, SERVO_BOUNDS)
        self.check()
        print('输出 motor=%d servo=%d，持续 %.2fs，随后自动回到停止/中心候选值。' % (motor, servo, seconds))
        with self.lock:
            self.request = (motor, servo)
            self.until = time.monotonic() + seconds
        deadline = time.monotonic() + seconds + 0.06
        while time.monotonic() < deadline:
            time.sleep(0.02)
            self.check()

    def close(self):
        self.event.set()
        if self.thread.ident:
            self.thread.join(timeout=1.0)
        try:
            for _ in range(5):
                self.transport.send(*self.neutral)
                time.sleep(0.02)
        except Exception as exc:
            print('归中指令无法送达，请立即切断动力:', exc, file=sys.stderr)
        finally:
            self.transport.close()


def live_start(args, motor, servo, ground=False):
    require(args.live, '没有 --live：拒绝打开串口或发送数据。先运行 inspect。')
    bounded(motor, MOTOR_BOUNDS)
    bounded(servo, SERVO_BOUNDS)
    ensure_no_conflicts(args.device)
    print('串口:', args.device, '->', os.path.realpath(args.device), 'baud=', BAUD)
    print('警告：打开串口可能复位下位机。软件不能替代实体断电。')
    if ground:
        confirm('GROUND', '场地清空、低速短程、有人随时切动力；已完成架空校准。')
    else:
        confirm('LIFTED', '确认全部驱动轮架空固定、转向无障碍，并有独立动力断电手段。')
    confirm('READY', '首次 motor=%d servo=%d。motor 未实测时只是候选，若持续转动/抖动立即断动力，不能把“自动返回”视为已安全停止。' % (motor, servo))
    port = Serial(args.device)
    try:
        # Catch another user process which opened the device during confirmation.
        ensure_no_conflicts(args.device)
        out = Output(port, motor, servo)
        out.start()
        return out
    except BaseException:
        port.close()
        raise


def adjusted(command, current, limits):
    if command.startswith(('+', '-')):
        step = int(command)
        if not 1 <= abs(step) <= 10:
            raise InvalidInput('每步只允许 1..10；也可直接输入目标整数')
        return bounded(current + step, limits)
    return bounded(int(command), limits)


def try_adjust(command, current, limits):
    try:
        return adjusted(command, current, limits)
    except (InvalidInput, ValueError) as exc:
        print('输入未采用，没有发送新指令:', exc)
        print('这里输入目标整数、+5/-5/+1/-1，或提示中的文字命令；允许范围 %d..%d。' % limits)
        return None


def observe(prompt, allowed):
    while True:
        result = ask('[观察栏] ' + prompt)
        if result == 'q':
            raise KeyboardInterrupt('operator quit')
        if result in tuple(allowed):
            return result
        print('这里仅记录刚才的现象，请输入单个选项 %s；q退出。' % '/'.join(allowed))
        print('你输入的 %r 未作为脉宽发送。请先完成本次观察，随后再调整。' % result)


def summary(data):
    print('\n项目                         实测/记录值')
    print('-' * 56)
    for key, value in data['values'].items():
        print('%-28s %s' % (key, value))
    vals = data['values']
    stationary = sorted({r['value'] for r in data['observations']
                         if r['type'] == 'motor' and r['result'] == '0'})
    print('观察到的静止点:', stationary, '(离散采样，不能当作连续死区)')
    print('前进/后退启动点需从停止位按 1 单位逐步逼近并复测；不是自动测出的精确阈值。')
    returns = [r for r in data['observations'] if r['type'] == 'return']
    if len(returns) < 6:
        print('结论: 左右回中证据不足，需各重复至少 3 次。')
    elif any(r['result'] != '0' for r in returns):
        print('结论: 同一中值存在回中偏差/迟滞线索；检查舵机臂、拉杆、间隙、卡滞和供电，不能只靠一个中值结案。')
    else:
        print('结论: 架空左右回中观察一致；仍需落地双方向直线测试。')
    print('固定指令落地也偏：仍可能是中值、机械或供电；仅软件试验不能排他诊断。')
    print('固定指令可直行、恢复程序才偏：优先查配置覆盖、输入换算、导航/视觉控制。')
    print('未观察到后退不等于电调不支持；先查刹车/倒车时序和下位机限制，禁止盲目扩大行程。')


def calibrate(args):
    print('MUSE calibration version', VERSION)
    require(args.initial_stop is not None, '必须显式给 --initial-stop；代码值 1500 只是未验证候选。')
    motor = bounded(args.initial_stop, MOTOR_BOUNDS)
    servo = bounded(args.initial_servo, SERVO_BOUNDS)
    data = {'schema': 1, 'device': args.device, 'baud': BAUD,
            'values': {'motor_stop': motor, 'servo_center': servo,
                       'forward_start': None, 'reverse_start': None,
                       'deadband_low': None, 'deadband_high': None},
            'verified': {'motor_stop': False, 'servo_center': False},
            'observations': [], 'time': time.strftime('%Y-%m-%dT%H:%M:%S%z')}
    out = live_start(args, motor, servo)
    try:
        print('\n先测电调停转。+5/-5/+10/-10/+1/-1 或输入指定整数；repeat 重试。')
        print('命令栏与观察栏分开：电机允许范围 %d..%d；越界只提示，不扩大范围、不发新指令。' % MOTOR_BOUNDS)
        print('观察“试验期间”轮子：0=完全静止不抖 1=抖动 2=前进 3=后退 4=不确定。')
        print('stop=将当前值确认为停止中值（要求同值至少两次静止且无反例）；')
        print('forward/reverse=记录当前已观察到的启动候选点；deadlow/deadhigh=记录静止边界候选；next=转舵机；q=退出。')
        current = motor
        while True:
            out.check()
            cmd = ask('[命令栏] motor 当前=%d，停止候选=%d > ' % (current, motor))
            if cmd == 'q':
                return
            if cmd == 'next':
                if not data['verified']['motor_stop']:
                    print('请先在同值记录两次完全静止，再用 stop 确认。')
                    continue
                break
            if cmd == 'stop':
                records = [r['result'] for r in data['observations'] if r['type'] == 'motor' and r['value'] == current]
                if not (records.count('0') >= 2 and all(r == '0' for r in records)):
                    print('该值需至少两次完全静止记录且无反例；本次未更改停止位，有冲突请退出重新排查。')
                    continue
                motor = current
                data['values']['motor_stop'] = motor
                data['verified']['motor_stop'] = True
                out.set_neutral(motor, servo)
                print('已确认本次架空停止位:', motor)
                continue
            fields = {'forward': ('forward_start', '2'), 'reverse': ('reverse_start', '3'),
                      'deadlow': ('deadband_low', '0'), 'deadhigh': ('deadband_high', '0')}
            if cmd in fields:
                field, result = fields[cmd]
                if not any(r['type'] == 'motor' and r['value'] == current and r['result'] == result for r in data['observations']):
                    print('当前值没有相应观察记录，本次未采用。')
                    continue
                data['values'][field] = current
                print(field, '=', current, '(候选记录)')
                continue
            if cmd != 'repeat':
                candidate = try_adjust(cmd, current, MOTOR_BOUNDS)
                if candidate is None:
                    continue
                current = candidate
            out.preview(current, servo)
            result = observe('试验期间 0静止/1抖动/2前进/3后退/4不确定 > ', '01234')
            data['observations'].append({'type': 'motor', 'value': current, 'result': result})

        print('\n测舵机：+5/-5/+10/-10/+1/-1 或指定值，repeat 重试；center 确认朝正。')
        print('观察 0=朝正 1=偏左 2=偏右 3=抖动/不确定；卡滞/顶死立即切动力并退出。')
        print('return=当前中心做左右回中各3次；save=保存并退出；q=退出。')
        current = servo
        while True:
            out.check()
            cmd = ask('[命令栏] servo 当前=%d，中心候选=%d > ' % (current, servo))
            if cmd == 'q':
                return
            if cmd == 'center':
                if not any(r['type'] == 'servo' and r['value'] == current and r['result'] == '0' for r in data['observations']):
                    print('需先在该值 repeat 并记录朝正，本次未更改中心。')
                    continue
                servo = current
                data['values']['servo_center'] = servo
                data['verified']['servo_center'] = True
                # Previous return observations were for a different center.
                data['observations'] = [r for r in data['observations'] if r['type'] != 'return']
                out.set_neutral(motor, servo)
                continue
            if cmd == 'return':
                if not data['verified']['servo_center']:
                    print('请先用 center 确认中心。')
                    continue
                if not (SERVO_BOUNDS[0] <= servo - RETURN_OFFSET and servo + RETURN_OFFSET <= SERVO_BOUNDS[1]):
                    print('回中试验将越过软件窗口，未执行。')
                    continue
                confirm('RETURN', '将先后使用中心-%d、中心+%d。正负不保证对应左右；观察并记录实际转向。' % (RETURN_OFFSET, RETURN_OFFSET))
                for side in ('minus', 'plus'):
                    for trial in range(3):
                        offset = -RETURN_OFFSET if side == 'minus' else RETURN_OFFSET
                        out.preview(motor, servo + offset)
                        time.sleep(1)
                        result = observe('%s 返回同一中心 %d 后，0朝正/1偏左/2偏右/3不确定 > ' % (side, servo), '0123')
                        data['observations'].append({'type': 'return', 'side': side, 'trial': trial + 1, 'center': servo, 'result': result})
                summary(data)
                continue
            if cmd == 'save':
                if not all(data['verified'].values()):
                    print('停止位和转向中心尚未确认，本次未保存。')
                    continue
                summary(data)
                confirm('SAVE', '只保存实测配置；不会修改原项目或启动程序。')
                save_config(args.config, data)
                return
            if cmd != 'repeat':
                candidate = try_adjust(cmd, current, SERVO_BOUNDS)
                if candidate is None:
                    continue
                current = candidate
            out.preview(motor, current)
            result = observe('试验期间 0朝正/1偏左/2偏右/3不确定 > ', '0123')
            data['observations'].append({'type': 'servo', 'value': current, 'result': result})
    finally:
        out.close()

        # Keep observations even after q, invalid input, timeout or Ctrl+C.
        # A session log is not the authoritative calibration configuration.
        try:
            log = args.config.parent / ('session_' + str(time.time_ns()) + '.json')
            atomic_bytes(log, (json.dumps(data, ensure_ascii=False, indent=2) + '\n').encode('utf-8'))
            print('本次观察记录:', log)
        except OSError as exc:
            print('观察记录保存失败:', exc, file=sys.stderr)


def straight(args):
    data = read_config(args.config)
    require(all(data['verified'].values()), '先完成架空校准')
    v = data['values']
    require(v['forward_start'] is not None, '先记录已观察到的前进启动候选点')
    require(v['forward_start'] > v['motor_stop'], '实测方向与当前工具约定不符，先核查协议/电调，不自动换向')
    require(v['forward_start'] <= args.throttle <= v['forward_start'] + 10, '油门只允许实测前进启动点..启动点+10')
    bounded(args.throttle, MOTOR_BOUNDS)
    require(0 < args.seconds <= 2.0, '单次落地试验最长2秒')
    out = live_start(args, v['motor_stop'], v['servo_center'], ground=True)
    rows = []
    try:
        print('一次只运行一趟。输入中心偏移 -10/-5/-2/0/2/5/10，q退出。')
        print('每次重新摆到标线起点；同一位置分别朝相反方向跑，以排除地面坡度。')
        while True:
            cmd = ask('中心偏移 > ')
            if cmd == 'q':
                break
            offset = int(cmd)
            require(offset in (-10, -5, -2, 0, 2, 5, 10), '不允许该偏移')
            servo = bounded(v['servo_center'] + offset, SERVO_BOUNDS)
            confirm('RUN', '确认车道无人、动力可随时切断，本次固定舵机=%d。' % servo)
            out.preview(args.throttle, servo, args.seconds)
            result = ask('记录方向A/B、车头朝向、前进距离cm、向左/右偏移cm，及异常 > ')
            rows.append({'servo': servo, 'motor': args.throttle, 'seconds': args.seconds, 'observation': result})
    finally:
        out.close()
        if rows:
            path = args.config.parent / ('straight_' + str(time.time_ns()) + '.json')
            atomic_bytes(path, (json.dumps({'calibration_sha256': digest(args.config.read_bytes()), 'trials': rows}, ensure_ascii=False, indent=2) + '\n').encode())
            print('直线记录已保存:', path)


def inject_header(text, config):
    tree = ast.parse(text)
    lines = text.splitlines(True)
    insert = 0
    for index, node in enumerate(tree.body):
        is_doc = index == 0 and isinstance(node, ast.Expr) and isinstance(node.value, ast.Constant) and isinstance(node.value.value, str)
        is_future = isinstance(node, ast.ImportFrom) and node.module == '__future__'
        if is_doc or is_future:
            insert = node.end_lineno
        else:
            break
    # Preserve shebang / encoding comments at top.
    while insert < len(lines) and (lines[insert].startswith('#') or not lines[insert].strip()):
        insert += 1
    header = ('\n' + MARKER + '\nimport json as _muse_json\n'
              'from pathlib import Path as _MusePath\n'
              '_MUSE_CAL = _muse_json.loads(_MusePath(%r).read_text(encoding="utf-8"))["values"]\n\n') % str(config)
    lines.insert(insert, header)
    return ''.join(lines)


def replace_spans(text, replacements):
    # ast column offsets are UTF-8 BYTE offsets, not Unicode character offsets.
    raw = text.encode('utf-8')
    lines = raw.splitlines(True)
    starts, cursor = [], 0
    for line in lines:
        starts.append(cursor)
        cursor += len(line)
    edits = []
    for node, value in replacements:
        start = starts[node.lineno - 1] + node.col_offset
        end = starts[node.end_lineno - 1] + node.end_col_offset
        edits.append((start, end, value.encode('utf-8')))
    for start, end, value in sorted(edits, reverse=True):
        raw = raw[:start] + value + raw[end:]
    return raw.decode('utf-8')


def patch_launch(text, config):
    if MARKER in text:
        require(repr(str(config)) in text, '已有补丁的配置路径不一致')
        return text
    edits = []
    for node in ast.walk(ast.parse(text)):
        if not isinstance(node, ast.Call):
            continue
        name = node.func.id if isinstance(node.func, ast.Name) else ''
        kw = {k.arg: k for k in node.keywords}
        package = kw.get('package')
        if name != 'Node' or not package or not isinstance(package.value, ast.Constant) or package.value.value != 'racecar_driver':
            continue
        override = '{"neutral_motor_pwm": _MUSE_CAL["motor_stop"], "neutral_servo_pwm": _MUSE_CAL["servo_center"]}'
        if 'parameters' in kw:
            original = ast.get_source_segment(text, kw['parameters'].value)
            require(isinstance(kw['parameters'].value, (ast.List, ast.Tuple)), '未知 launch parameters 结构，拒绝自动修改')
            edits.append((kw['parameters'].value, '[*(' + original + '), ' + override + ']'))
        else:
            # Replace the full call only for the no-parameters case.
            clone = copy.deepcopy(node)
            clone.keywords.append(ast.keyword(arg='parameters', value=ast.parse('[' + override + ']', mode='eval').body))
            edits.append((node, ast.unparse(clone)))
    if not edits:
        return text
    return inject_header(replace_spans(text, edits), config)


def patch_teleop(text, config):
    if MARKER in text:
        require(repr(str(config)) in text, '已有补丁的配置路径不一致')
        return text
    edits, counts = [], {'speed_mid': 0, 'turn_mid': 0}
    for node in ast.walk(ast.parse(text)):
        if not isinstance(node, ast.Assign) or len(node.targets) != 1:
            continue
        target = node.targets[0]
        if not (isinstance(target, ast.Attribute) and isinstance(target.value, ast.Name) and target.value.id == 'self'):
            continue
        if target.attr in counts:
            require(isinstance(node.value, ast.Constant) and isinstance(node.value.value, (int, float)), '未知遥控中值结构，拒绝修改')
            value = '_MUSE_CAL["motor_stop"]' if target.attr == 'speed_mid' else '(2500.0 - _MUSE_CAL["servo_center"]) * 180.0 / 2000.0'
            edits.append((node.value, value))
            counts[target.attr] += 1
        elif target.attr == 'control_speed' and isinstance(node.value, ast.Constant) and node.value.value == 1500:
            edits.append((node.value, 'self.speed_mid'))
    require(counts == {'speed_mid': 1, 'turn_mid': 1}, '遥控中值赋值结构与已核查版本不符，拒绝修改')
    return inject_header(replace_spans(text, edits), config)


def inside(path, project):
    resolved = path.resolve()
    require(resolved.is_relative_to(project.resolve()), '文件超出项目目录，拒绝操作: ' + str(path))
    return resolved


def plan_changes(args):
    read_config(args.config)
    project = args.project
    launches = list((project / 'src/racecar/launch').glob('*.launch.py'))
    launches += list((project / 'install/racecar/share/racecar/launch').glob('*.launch.py'))
    teleops = [project / 'src/racecar/scripts/racecar_teleop.py']
    teleops += list((project / 'install/racecar').rglob('racecar_teleop.py'))
    require(launches and teleops[0].is_file(), '未找到已核查项目结构，拒绝自动修改')
    changes, seen, covered = [], set(), {'launch': 0, 'teleop': 0}
    for candidate in launches + teleops:
        path = inside(candidate, project)
        if path in seen:
            continue
        seen.add(path)
        raw = path.read_bytes()
        text = raw.decode('utf-8')
        kind = 'teleop' if candidate.name == 'racecar_teleop.py' else 'launch'
        patched = patch_teleop(text, args.config) if kind == 'teleop' else patch_launch(text, args.config)
        if MARKER in patched:
            covered[kind] += 1
        ast.parse(patched)
        compile(patched, str(path), 'exec')  # compile only; never execute project.
        new = patched.encode('utf-8')
        if new != raw:
            changes.append((path, raw, new))
    require(covered['launch'] and covered['teleop'], '未覆盖启动文件和遥控两条路径')
    return changes


def apply(args):
    data = read_config(args.config)
    require(all(data['verified'].values()), '配置缺少现场确认')
    changes = plan_changes(args)
    for path, old, new in changes:
        print(''.join(difflib.unified_diff(old.decode().splitlines(True), new.decode().splitlines(True), fromfile=str(path), tofile=str(path) + ' (new)')))
    print('计划修改文件数:', len(changes))
    print('范围：已识别的 launch 和遥控脚本。C++默认值、其他自定义程序/前端/env不自动改，直接运行驱动仍会用旧默认值。')
    if not args.write or not changes:
        print('预览结束。确认差异后使用 apply --write 执行。' if changes else '无需重复修改。')
        return
    ensure_no_conflicts(args.device)
    confirm('APPLY', '将备份全部原文件，然后应用这些差异；不会启动或编译底盘程序。')
    backup = args.project / 'calibration' / 'backups' / str(time.time_ns())
    backup.mkdir(parents=True, exist_ok=False)
    manifest = {'project': str(args.project.resolve()), 'files': []}
    for index, (path, old, new) in enumerate(changes):
        require(path.read_bytes() == old, '预览后文件发生变化，拒绝覆盖')
        name = '%03d.original' % index
        atomic_bytes(backup / name, old)
        manifest['files'].append({'path': str(path), 'backup': name, 'before': digest(old), 'after': digest(new)})
    atomic_bytes(backup / 'manifest.json', json.dumps(manifest, indent=2).encode())
    done = []
    try:
        for path, old, new in changes:
            require(path.read_bytes() == old, '文件在应用期间发生变化')
            done.append((path, old))
            atomic_bytes(path, new)
            require(path.read_bytes() == new, '应用回读失败')
    except BaseException:
        for path, old in reversed(done):
            atomic_bytes(path, old)
        raise
    print('修改完成，逐文件回读通过；恢复清单:', backup / 'manifest.json')
    print('需人工恢复原启动方式复测；本工具不自动重启。')


def restore(args):
    manifest = json.loads(args.manifest.read_text())
    require(Path(manifest['project']).resolve() == args.project.resolve(), '恢复清单不属于本项目')
    rows = []
    for entry in manifest['files']:
        path = inside(Path(entry['path']), args.project)
        backup = (args.manifest.parent / entry['backup']).resolve()
        require(backup.parent == args.manifest.parent.resolve(), '备份路径无效')
        old = backup.read_bytes()
        require(digest(old) == entry['before'], '备份损坏')
        require(digest(path.read_bytes()) == entry['after'], '文件在应用后又被修改，拒绝覆盖，请人工合并: ' + str(path))
        rows.append((path, old))
    print('将恢复:', *(str(p) for p, _ in rows), sep='\n')
    if not args.write:
        print('预览结束；加 --write 执行恢复。')
        return
    ensure_no_conflicts(args.device)
    confirm('RESTORE', '恢复修改前的项目文件；保留校准配置与记录。')
    for path, old in rows:
        atomic_bytes(path, old)
        require(path.read_bytes() == old, '恢复回读失败')
    print('恢复完成')


def inspect(args):
    print('只读检查，不打开串口，不发送控制包。')
    print('project=', args.project, 'config=', args.config)
    print('device=', args.device, 'resolved=', os.path.realpath(args.device), 'exists=', Path(args.device).exists())
    if sys.platform.startswith('linux'):
        for label, rows in zip(('串口打开者', '底盘进程', '无法检查的PID'), conflicts(args.device)):
            print(label, rows)
    if args.config.exists():
        summary(read_config(args.config))
    else:
        print('尚无本工具的实测校准配置。代码里的1500/1530不等于实测值。')
    roots = (args.project / 'src/racecar_driver/src', args.project / 'src/racecar/launch',
             args.project / 'install/racecar/share/racecar/launch', args.project / 'src/racecar/scripts')
    keys = ('neutral_motor_pwm', 'neutral_servo_pwm', 'speed_mid', 'turn_mid', 'startup_boost_pwm', MARKER)
    for root in roots:
        for path in sorted(root.glob('*')):
            if path.suffix not in ('.py', '.cpp'):
                continue
            for line_no, line in enumerate(path.read_text(encoding='utf-8', errors='replace').splitlines(), 1):
                if any(key in line for key in keys):
                    print('%s:%d: %s' % (path, line_no, line.strip()))
    print('只读检查不会认定机械故障；请比较左右转后回到相同指令的实际前轮方向。')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--version', action='version', version='%(prog)s ' + VERSION)
    parser.add_argument('--project', type=Path, default=PROJECT)
    parser.add_argument('--device', default=DEVICE)
    parser.add_argument('--config', type=Path)
    sub = parser.add_subparsers(dest='command')
    sub.add_parser('inspect')
    p = sub.add_parser('calibrate')
    p.add_argument('--live', action='store_true')
    p.add_argument('--initial-stop', type=int)
    p.add_argument('--initial-servo', type=int, default=SERVO_CANDIDATE)
    p = sub.add_parser('straight')
    p.add_argument('--live', action='store_true')
    p.add_argument('--throttle', type=int, required=True)
    p.add_argument('--seconds', type=float, default=1.0)
    p = sub.add_parser('apply')
    p.add_argument('--write', action='store_true')
    p = sub.add_parser('restore')
    p.add_argument('manifest', type=Path)
    p.add_argument('--write', action='store_true')
    args = parser.parse_args()
    args.project = args.project.expanduser().resolve()
    args.config = (args.config or args.project / 'calibration/muse_calibration.json').expanduser().resolve()
    require(args.config.is_relative_to(args.project), '配置必须位于项目目录内')
    require(not args.config.is_symlink(), '配置不得是符号链接')
    def terminate(signum, frame):
        raise KeyboardInterrupt('signal=' + str(signum))
    signal.signal(signal.SIGTERM, terminate)
    try:
        globals()[args.command or 'inspect'](args)
    except (KeyboardInterrupt, EOFError, TimeoutError):
        print('\n已退出/超时，已尝试发送停止/中心候选值。务必目视确认，异常立即切动力。', file=sys.stderr)
        return 130
    except Exception as exc:
        print('ERROR:', exc, file=sys.stderr)
        print('实车异常请立即切动力。没有自动诊断或修复机械故障。', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
