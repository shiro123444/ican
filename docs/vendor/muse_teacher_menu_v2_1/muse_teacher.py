#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Five-entry teacher interface. No serial opens until an explicit test confirmation."""
import argparse
import copy
import json
from pathlib import Path
import sys
import time
import muse_calibrate as core

VERSION = '2.1'
# Existing vehicle teleop limits, widened from the old diagnostic tool ONLY
# to include the original reverse command. Not proven ESC/mechanical limits.


class Teacher:
    def __init__(self, args):
        core.MOTOR_BOUNDS = (1330, 1680)
        core.SERVO_BOUNDS = (1470, 1590)
        self.args = args
        self.samples = {'motor': {}, 'servo': {}}
        self.candidates = {}
        self.targets = {}

    def load(self):
        return core.read_config(self.args.config)

    def verified(self, axis, value):
        records = self.samples[axis].get(value, [])
        return len(records) >= 2 and all(x == '0' for x in records)

    def prompt(self, message):
        return core.ask(message, timeout=120)

    def test(self, axis):
        data = self.load()
        values = data['values']
        motor, servo = values['motor_stop'], values['servo_center']
        check_stop = False
        if axis == 'servo' and not data.get('verified', {}).get('motor_stop'):
            candidate = self.candidates.get('motor')
            if candidate is not None and self.verified('motor', candidate):
                motor = candidate
                print('使用本次已确认的停止位 %d（尚未保存为默认）。' % motor)
            else:
                check_stop = True
                print('停止候选%d尚未验证；先在本页确认两次完全静止，再允许调整舵机。不自动保存默认值。' % motor)
        current = self.targets.get(axis, motor if axis == 'motor' else servo)
        limits = core.MOTOR_BOUNDS if axis == 'motor' else core.SERVO_BOUNDS
        out = core.live_start(self.args, motor, servo)
        log = []
        try:
            if check_stop:
                for index in range(2):
                    out.preview(motor, servo)
                    while True:
                        result = self.prompt('[停转确认 %d/2] 刚才及当前轮子 0完全静止不抖/1抖动/2前进/3后退/4不确定，q返回 > ' % (index + 1)).lower()
                        if result == 'q':
                            return
                        if result in tuple('01234'):
                            break
                        print('这里只记录观察编号。')
                    self.samples['motor'].setdefault(motor, []).append(result)
                    log.append({'axis': 'motor', 'value': motor, 'result': result, 'purpose': 'servo_stop_check'})
                    if result != '0':
                        print('停止位未通过确认，未执行舵机试探。请切断动力、检查停止位，再用菜单1测试。')
                        return
                if not self.verified('motor', motor):
                    print('该值与本次之前记录存在矛盾，未执行舵机试探；请先排查停止位。')
                    return
                self.candidates['motor'] = motor
                print('本次停转确认通过，现在进入舵机测试；未修改默认配置。')
            print('a=减少5 d=增加5 g=输入指定值 Enter/r=重试 q=返回主菜单')
            print('每次动作1秒，然后尝试返回停止/中心候选值。允许范围 %d..%d。' % limits)
            if axis == 'servo':
                print('t=同一候选中心做左右回中对比（需先同值两次朝正）。')
            if axis == 'motor':
                print('原遥控倒车命令约1356，只是代码参考；不要直接跳到未知强度。先确认停止位，再小步试探。')
            print('完全静止/朝正的同值需重复两次，返回菜单后才能保存。')
            while True:
                out.check()
                title = '电调' if axis == 'motor' else '舵机'
                print('等待时返回值：电机=%d，舵机=%d；当前页目标是上次试探值，不是持续输出值。' % (motor, servo))
                cmd = self.prompt('[%s命令栏] 上次试探=%d | a减5 d加5 g指定 回车重试 q返回 > ' % (title, current)).lower()
                if cmd == 'q':
                    break
                if cmd == 't' and axis == 'servo':
                    if not self.verified(axis, current):
                        print('请先在该值两次记录朝正。')
                        continue
                    if not (limits[0] <= current - 15 and current + 15 <= limits[1]):
                        print('回中试验会越界，未执行。')
                        continue
                    core.confirm('RETURN', '将从候选中心-15和+15返回同一中心，各三次。卡滞/异响立即切动力。')
                    out.set_neutral(motor, current)
                    try:
                        for side in (-1, 1):
                            for index in range(3):
                                out.preview(motor, current + side * 15)
                                result = core.observe('返回中心%d后 0朝正/1偏左/2偏右/3不确定 > ' % current, '0123')
                                log.append({'axis': 'return', 'center': current, 'side': side, 'trial': index + 1, 'result': result})
                        if any(r['result'] != '0' for r in log if r['axis'] == 'return'):
                            print('同一中心有回中偏差，需检查回差/机械/供电，不能仅靠一个中值修复。')
                    finally:
                        out.set_neutral(motor, servo)
                    continue
                target = current
                try:
                    if cmd == 'a':
                        target = core.bounded(current - 5, limits)
                    elif cmd == 'd':
                        target = core.bounded(current + 5, limits)
                    elif cmd == 'g':
                        text = self.prompt('输入指定整数（q取消） > ')
                        if text.lower() == 'q':
                            continue
                        target = core.bounded(int(text), limits)
                    elif cmd in ('', 'r', 'repeat'):
                        pass
                    else:
                        print('请用 a/d/g/r/q；数字请先按 g 输入。')
                        continue
                except (ValueError, core.InvalidInput) as exc:
                    print('未采用输入、未发送新指令:', exc)
                    continue
                current = target
                out.preview(current if axis == 'motor' else motor,
                            servo if axis == 'motor' else current)
                self.targets[axis] = current
                print('试探结束，已尝试返回电机=%d、舵机=%d；请记录刚才1秒内的现象。' % (motor, servo))
                while True:
                    choices = '0静止不抖/1抖动/2前进/3后退/4不确定' if axis == 'motor' else '0朝正/1偏左/2偏右/3抖动或不确定'
                    result = self.prompt('[观察栏] 刚才1秒试验期间（不是返回后）：' + choices + '，q返回 > ').lower()
                    if result == 'q':
                        return
                    if result in tuple('01234' if axis == 'motor' else '0123'):
                        break
                    print('这里只记录观察编号，不发送脉宽。请重新输入。')
                self.samples[axis].setdefault(current, []).append(result)
                log.append({'axis': axis, 'value': current, 'result': result})
                if self.verified(axis, current):
                    self.candidates[axis] = current
                    print('同值两次确认，当前可保存候选=%d。q返回后选菜单%s。' % (current, '3' if axis == 'motor' else '4'))
                elif self.candidates.get(axis) == current:
                    self.candidates.pop(axis, None)
                    print('本次观察与此前矛盾，取消该值的保存资格，请排查。')
        finally:
            out.close()
            path = self.args.config.parent / ('teacher_session_' + str(time.time_ns()) + '.json')
            try:
                core.atomic_bytes(path, (json.dumps(log, ensure_ascii=False, indent=2) + '\n').encode('utf-8'))
                print('观察记录:', path)
            except OSError as exc:
                print('记录无法保存:', exc)

    def save(self, axis):
        core.ensure_no_conflicts(self.args.device)
        data = self.load()
        field = 'motor_stop' if axis == 'motor' else 'servo_center'
        current = self.candidates.get(axis)
        text = self.prompt('实测候选=%s；输入要保存的整数，Enter采用候选，q取消 > ' % current)
        if text.lower() == 'q':
            return
        try:
            value = current if not text else int(text)
            core.bounded(value, core.MOTOR_BOUNDS if axis == 'motor' else core.SERVO_BOUNDS)
        except (ValueError, core.InvalidInput) as exc:
            print('未保存:', exc)
            return
        if not self.verified(axis, value):
            print('该值未在本次程序中完成两次一致确认，请先用菜单%s实测。' % ('1' if axis == 'motor' else '2'))
            return
        core.confirm('SAVE', '将默认 %s 从 %s 改为 %s。先备份，再落盘回读；不会发车或自动重启。' % (field, data['values'][field], value))
        changed = copy.deepcopy(data)
        changed['values'][field] = value
        changed.setdefault('verified', {})[field] = True
        # Observations for another stop/center no longer prove a continuous band.
        if axis == 'motor' and data['values'][field] != value:
            for key in ('forward_start', 'reverse_start', 'deadband_low', 'deadband_high'):
                changed['values'][key] = None
        changed.setdefault('observations', []).extend(
            {'type': axis, 'value': value, 'result': result}
            for result in self.samples[axis][value])
        core.save_config(self.args.config, changed)
        print('默认值已更新：原启动文件、键盘遥控、两个底盘驱动下次启动时读取同一配置。')
        print('请先恢复原控制程序做架空复测，再落地验证；架空朝正不等于已经验证落地直行。')

    def run(self):
        while True:
            data = self.load()
            print('\nMUSE 老师调试工具 v' + VERSION)
            print('默认停止=%d（%s），舵机中心=%d（%s）' % (
                data['values']['motor_stop'], '已确认' if data.get('verified', {}).get('motor_stop') else '待实测',
                data['values']['servo_center'], '已确认' if data.get('verified', {}).get('servo_center') else '待实测'))
            if self.candidates:
                print('本次可保存候选（未保存不会改默认值）:', self.candidates)
            print('1. 电调停止/前后转测试\n2. 舵机直行中心测试\n3. 保存电调停止中值为默认\n4. 保存舵机直行中值为默认\n5. 退出')
            choice = input('请选择 1-5 > ').strip()
            try:
                if choice == '1':
                    self.test('motor')
                elif choice == '2':
                    self.test('servo')
                elif choice == '3':
                    self.save('motor')
                elif choice == '4':
                    self.save('servo')
                elif choice == '5':
                    return
                else:
                    print('请输入 1-5。')
            except (KeyboardInterrupt, EOFError, TimeoutError):
                print('\n已结束当前操作，已尝试归中；请目视确认，异常立即断动力。')
                return
            except Exception as exc:
                # Hardware errors are not treated as ordinary mistyped input.
                print('操作失败:', exc)
                print('如涉及实车输出，请立即确认已停转，异常切动力。')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--project', type=Path, default=core.PROJECT)
    parser.add_argument('--device', default=core.DEVICE)
    parser.add_argument('--version', action='version', version='%(prog)s ' + VERSION)
    args = parser.parse_args()
    args.project = args.project.resolve()
    args.config = args.project / 'calibration/muse_calibration.json'
    args.live = True  # Only used after choosing a test AND explicit LIFTED/READY prompts.
    if not args.config.exists():
        print('尚未安装共享配置，请先运行 install_muse_teacher.py --apply；不会打开串口。')
        return 1
    def terminate(*_):
        raise KeyboardInterrupt
    import signal
    signal.signal(signal.SIGTERM, terminate)
    try:
        Teacher(args).run()
    except (KeyboardInterrupt, EOFError):
        print('\n退出。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
