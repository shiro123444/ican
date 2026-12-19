"""Guarded power requests for the on-board Linux machine."""
import re
import shlex
import time

from map_anno import car_ssh


LABELS = {'shutdown': '关机', 'reboot': '重启'}


def register(subparsers):
    for command, label in LABELS.items():
        p = subparsers.add_parser(command, help=f'停车并现场确认车载 Linux {label}',
                                  description=f'停车、等待清理并现场确认后，通过 SSH 请求车载 Linux {label}。')
        p.set_defaults(handler=run)


def _wait_stopped(client, state, instance):
    deadline = time.monotonic() + 45
    while True:
        if (state.get('ok') is not True or state.get('instance') != instance or
                state.get('power_locked') is not True or state.get('mode') != 'stopped'):
            raise RuntimeError('车辆实例或停车锁异常，请现场检查，必要时使用硬件急停')
        if state.get('stopping') is False and state.get('cleaning') is False:
            return
        if time.monotonic() >= deadline:
            raise RuntimeError('等待停车或任务清理超时，请检查实车，必要时使用硬件急停')
        time.sleep(.5)
        state = client.get('/api/vehicle')


def run(ctx, args):
    client = ctx.client
    action = args.command
    label = LABELS[action]
    if ctx.dry_run:
        ctx.emit({'dry_run': True, 'target': client.base, 'action': action,
                  'msg': f'锁定并停车 → 等待清理和保存录制 → 现场确认 → SSH 同步磁盘、核验并请求{label}'})
        return 0
    cfg, error = car_ssh.load_car_cfg()
    if not cfg:
        raise ValueError(error)
    if client.host != str(cfg['host']).strip().lower():
        raise ValueError('车辆地址与 map_anno/car.json 的 SSH 主机不一致，请核对目标')
    client.timeout = 12
    state = client.get('/api/vehicle')
    instance = state.get('instance')
    if (state.get('ok') is not True or not isinstance(instance, str) or
            not re.fullmatch('[0-9a-f]{32}', instance) or 'power_locked' not in state):
        raise RuntimeError('车端不支持关机保护，请部署新版车端文件并重启 Web 服务')
    if not ctx.confirm(f'目标 {client.base}，准备{label}。将停车、结束当前任务并保存动作录制，确认目标车辆？'):
        raise RuntimeError('已取消')
    held = client.post('/api/vehicle/power_hold', instance=instance)
    token = held.get('token')
    if not isinstance(token, str) or not re.fullmatch('[0-9a-f]{32}', token):
        raise RuntimeError('未取得停车锁，请检查实车，必要时使用硬件急停')
    lock = dict(instance=instance, token=token)
    try:
        _wait_stopped(client, held, instance)
        if held.get('recording'):
            saved = client.post('/api/record/stop', **lock)
            if saved.get('ok') is not True:
                raise RuntimeError('录制保存未确认')
        ready = client.post('/api/vehicle/power_ready', **lock)
        _wait_stopped(client, ready, instance)
        if ready.get('power_ready') is not True:
            raise RuntimeError('停车检查未通过')
        if not ctx.confirm(f'请现场确认 {client.base} 车轮已停稳、外部写盘任务已结束。确认{label}？'):
            raise RuntimeError('已取消')
    except (Exception, KeyboardInterrupt):
        try:
            client.post('/api/vehicle/power_cancel', **lock)
        except (RuntimeError, OSError):
            ctx.emit({'warning': '取消停车锁未获确认，锁将在两分钟内到期'})
        raise

    script = car_ssh.car_remote_ws(cfg) + '/power_control.py'
    command = shlex.join(['python3', script, action, instance, token])
    rc, output = car_ssh.car_exec(cfg, command, timeout=45)
    if rc != 0 or 'RCC_POWER_ACCEPTED' not in output.splitlines():
        raise RuntimeError(f'{label}未获确认（SSH 返回 {rc}），未重发。请检查实车、车端脚本和 sudo 权限，勿直接断电')
    msg = ('请等待主板完成关机后再断物理电源，外设可能仍带电' if action == 'shutdown' else
           '请保持供电，等待车端恢复后核对状态')
    ctx.emit({'ok': True, 'target': client.base, 'action': action, 'accepted': True,
              'msg': f'系统已受理{label}请求。{msg}'})
    return 0
