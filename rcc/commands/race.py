"""rcc race: prepare the deployed version, confirm once, launch once, monitor."""
import time


POLL_INTERVAL = 0.5
PREPARE_TIMEOUT = 45.0
MAX_STATUS_FAILURES = 3
READY_MAX_AGE = 0.5  # car/task1_manager.py: Task1.start


def register(subparsers):
    parser = subparsers.add_parser('race', help='正式比赛：准备、现场确认发车、监视；status 只读查看')
    parser.add_argument('action', nargs='?', choices=('status',), help='status：查看车端比赛状态')
    parser.add_argument('--speed', choices=('safe', 'fast'), default='safe', help='路线速度档，默认 safe')
    parser.set_defaults(handler=run)


def run(ctx, args):
    if getattr(args, 'action', None) == 'status':
        return _status(ctx)
    speed = getattr(args, 'speed', None) or 'safe'
    if speed not in ('safe', 'fast'):
        raise ValueError('速度档只能是 safe 或 fast')
    return _race(ctx, speed)


def _status(ctx):
    v = _get_vehicle(ctx)
    ctx.emit(v)
    return 0


def _get_vehicle(ctx):
    v = ctx.client.get('/api/vehicle')
    if not isinstance(v, dict):
        raise RuntimeError('车端状态响应无效')
    if v.get('ok') is False:
        raise RuntimeError(str(v.get('msg') or '车端状态不可用'))
    return v


def _instance(v):
    inst = v.get('instance')
    if not isinstance(inst, str) or not inst:
        raise RuntimeError('车端状态缺少实例标识（instance）')
    return inst


def _current(v):
    versions = v.get('versions')
    if not isinstance(versions, dict):
        return None
    cur = versions.get('current')
    return cur if isinstance(cur, str) else ''


def _task(v):
    task = v.get('task')
    return task if isinstance(task, dict) else {}


def _fresh(v):
    age = v.get('status_age')
    try:
        return 0 <= float(age) <= READY_MAX_AGE
    except (TypeError, ValueError):
        return False


def _sig(v):
    task = _task(v)
    try:
        elapsed = int(float(v.get('elapsed') or 0))
    except (TypeError, ValueError):
        elapsed = 0
    return (v.get('mode'), v.get('msg'), task.get('phase'), task.get('reason'),
            task.get('next_event'), task.get('light'), elapsed)


def _emit_status(ctx, v, instance, version, run_id, speed, event, **extra):
    task = _task(v)
    data = {
        'event': event,
        'instance': v.get('instance') or instance,
        'version': version,
        'run_id': v.get('run_id') or run_id,
        'speed': v.get('speed') or speed,
        'mode': v.get('mode'),
        'msg': v.get('msg') or '',
        'elapsed': v.get('elapsed'),
        'phase': task.get('phase'),
        'reason': task.get('reason'),
        'task': task,
        'status_age': v.get('status_age'),
        'cleaning': v.get('cleaning'),
    }
    data.update(extra)
    ctx.emit(data)


def _stop_quiet(ctx):
    try:
        r = ctx.client.post('/api/vehicle/stop')
    except RuntimeError as exc:
        return False, str(exc)
    if not isinstance(r, dict):
        return False, '停止响应无效'
    if r.get('ok') is False:
        return False, str(r.get('msg') or '停止请求未确认')
    mode = r.get('mode')
    if mode is not None and mode != 'stopped':
        return False, '车端状态为 %s' % mode
    return True, str(r.get('msg') or '')


def _stop_note(ok, detail):
    if ok:
        return '已请求停止，但实际停车需现场确认'
    suffix = '（%s）' % detail if detail else ''
    return '停止请求未确认%s，请立即使用硬件急停' % suffix


def _cancel(ctx, instance, version, run_id, speed, stage, reason, cause=None, **extra):
    ok, detail = _stop_quiet(ctx)
    event = {
        'event': 'cancelled', 'stage': stage, 'instance': instance, 'version': version,
        'run_id': run_id, 'speed': speed, 'stop_requested': ok, 'msg': reason,
    }
    event.update(extra)
    ctx.emit(event)
    message = reason + '。' + _stop_note(ok, detail)
    if cause is not None:
        raise RuntimeError(message) from cause
    raise RuntimeError(message)


def _race(ctx, speed):
    phase = 'init'
    prepare_sent = False
    instance = version = run_id = None
    try:
        v = _get_vehicle(ctx)
        instance = _instance(v)
        version = _current(v)
        if not version:
            raise ValueError('尚未部署比赛方案，请先在电脑端部署当前版本')
        mode = v.get('mode')
        if mode != 'idle':
            raise ValueError('车辆当前状态为 %s（%s），请先处理并确认车辆停稳' %
                             (mode or '未知', v.get('msg') or '非空闲'))
        if v.get('legacy_lock'):
            raise ValueError('旧版比赛模式仍锁定遥控，请先关闭旧版比赛模式')
        if ctx.dry_run:
            ctx.emit({
                'ok': True, 'event': 'dry_run', 'action': 'prepare', 'dry_run': True,
                'target': ctx.client.base, 'instance': instance, 'version': version,
                'speed': speed, 'mode': mode,
            })
            return 0

        phase = 'prepare'
        prepare_sent = True
        try:
            p = ctx.client.post('/api/vehicle/prepare', instance=instance,
                                version=version, speed=speed)
        except RuntimeError as exc:
            observed = None
            try:
                observed = _get_vehicle(ctx)
            except RuntimeError:
                pass
            ctx.emit({
                'event': 'failed', 'stage': 'prepare', 'error': str(exc),
                'stop_requested': False, 'instance': instance, 'version': version,
                'speed': speed, 'mode': (observed or {}).get('mode'),
            })
            extra = ''
            if observed is not None:
                extra = '；车端当前状态 %s（%s）' % (
                    observed.get('mode'), observed.get('msg') or '无说明')
            else:
                extra = '；无法读取车端状态'
            raise RuntimeError('发车准备失败：%s。未重发%s，请核对后再处理' %
                               (exc, extra)) from exc

        if not isinstance(p, dict):
            raise RuntimeError('发车准备响应无效，未重发')
        if p.get('ok') is False:
            msg = str(p.get('msg') or '发车准备被拒绝')
            ctx.emit({'event': 'failed', 'stage': 'prepare', 'error': msg,
                      'stop_requested': False, 'instance': instance,
                      'version': version, 'speed': speed})
            raise RuntimeError('发车准备失败：%s。未重发' % msg)
        if p.get('instance') is not None and p.get('instance') != instance:
            raise RuntimeError('发车准备响应实例不一致，未重发，请核对车辆')
        p_cur = _current(p)
        if p_cur is not None and p_cur != version:
            raise RuntimeError('发车准备响应版本不一致，未重发，请核对当前方案')
        p_mode = p.get('mode')
        if p_mode is not None and p_mode not in ('preparing', 'ready'):
            raise RuntimeError('发车准备未启动：车端状态为 %s（%s）' %
                               (p_mode, p.get('msg') or '无说明'))
        run_id = p.get('run_id')
        if not isinstance(run_id, str) or not run_id:
            raise RuntimeError('发车准备响应缺少 run_id，未重发，请核对车端状态')
        p_speed = p.get('speed')
        if p_speed is not None and p_speed != speed:
            raise RuntimeError('发车准备速度档与请求不符（%s），未重发' % p_speed)
        _emit_status(ctx, p, instance, version, run_id, speed, 'prepared', ok=True)

        deadline = time.monotonic() + PREPARE_TIMEOUT
        last_sig = _sig(p)
        failures = 0
        while True:
            if time.monotonic() >= deadline:
                ok, detail = _stop_quiet(ctx)
                ctx.emit({
                    'event': 'timeout', 'stage': 'prepare', 'stop_requested': ok,
                    'instance': instance, 'version': version, 'run_id': run_id,
                    'speed': speed, 'msg': '等待准备就绪超时',
                })
                raise RuntimeError('等待准备就绪超时；未重发。' + _stop_note(ok, detail))
            try:
                v = _get_vehicle(ctx)
                failures = 0
            except RuntimeError as exc:
                failures += 1
                if failures >= MAX_STATUS_FAILURES:
                    ok, detail = _stop_quiet(ctx)
                    ctx.emit({
                        'event': 'unknown', 'stage': 'prepare', 'error': str(exc),
                        'stop_requested': ok, 'instance': instance, 'version': version,
                        'run_id': run_id, 'speed': speed,
                    })
                    raise RuntimeError('准备期间无法读取车端状态，准备状态未知；未重发。' +
                                       _stop_note(ok, detail)) from exc
                if time.monotonic() < deadline:
                    time.sleep(POLL_INTERVAL)
                continue

            inst_v = v.get('instance')
            if inst_v is not None and inst_v != instance:
                ctx.emit({
                    'event': 'unknown', 'stage': 'prepare', 'stop_requested': False,
                    'instance': instance, 'version': version, 'run_id': run_id,
                    'speed': speed, 'mode': v.get('mode'),
                    'error': '车端实例已变化：%s' % inst_v,
                })
                raise RuntimeError('准备期间车端实例已变化（%s）；本次准备状态未知，未重发' % inst_v)
            cur_v = _current(v)
            if cur_v is not None and cur_v != version:
                ok, detail = _stop_quiet(ctx)
                ctx.emit({
                    'event': 'failed', 'stage': 'prepare', 'stop_requested': ok,
                    'instance': instance, 'version': version, 'run_id': run_id,
                    'speed': speed, 'mode': v.get('mode'),
                    'error': '已部署版本已变化：%s' % cur_v,
                })
                raise RuntimeError('准备期间已部署版本已变化（%s）；已取消准备。' % cur_v +
                                   _stop_note(ok, detail))
            rid_v = v.get('run_id')
            if rid_v != run_id:
                ctx.emit({
                    'event': 'failed', 'stage': 'prepare', 'stop_requested': False,
                    'instance': instance, 'version': version, 'run_id': run_id,
                    'speed': speed, 'mode': v.get('mode'),
                    'error': 'run_id 已变化：%s' % (rid_v or '空'),
                })
                raise RuntimeError('准备期间 run_id 已变化（%s）；未重发，请核对车端状态' %
                                   (rid_v or '空'))
            sp_v = v.get('speed')
            if sp_v is not None and sp_v != speed:
                ok, detail = _stop_quiet(ctx)
                ctx.emit({
                    'event': 'failed', 'stage': 'prepare', 'stop_requested': ok,
                    'instance': instance, 'version': version, 'run_id': run_id,
                    'speed': speed, 'mode': v.get('mode'),
                    'error': '速度档与准备不符：%s' % sp_v,
                })
                raise RuntimeError('准备速度档与请求不符（%s）；已请求停止。' % sp_v +
                                   _stop_note(ok, detail))
            mode = v.get('mode')
            if mode == 'ready':
                if _fresh(v):
                    _emit_status(ctx, v, instance, version, run_id, speed, 'ready', ok=True)
                    break
            elif mode == 'preparing':
                sig = _sig(v)
                if sig != last_sig:
                    last_sig = sig
                    _emit_status(ctx, v, instance, version, run_id, speed, 'progress',
                                 stage='prepare')
            elif mode in ('stopped', 'finished'):
                reason = v.get('msg') or _task(v).get('reason') or ''
                ctx.emit({
                    'event': 'failed', 'stage': 'prepare', 'stop_requested': False,
                    'instance': instance, 'version': version, 'run_id': run_id,
                    'speed': speed, 'mode': mode,
                    'msg': v.get('msg') or '', 'error': reason,
                })
                raise RuntimeError('准备未就绪：车端已%s%s' %
                                   (mode, '（%s）' % reason if reason else ''))
            elif mode == 'idle':
                ctx.emit({
                    'event': 'failed', 'stage': 'prepare', 'stop_requested': False,
                    'instance': instance, 'version': version, 'run_id': run_id,
                    'speed': speed, 'mode': mode,
                    'error': '车辆已复位或准备已取消',
                })
                raise RuntimeError('准备已取消或车辆已复位，未发车')
            else:
                ok, detail = _stop_quiet(ctx)
                ctx.emit({
                    'event': 'unknown', 'stage': 'prepare', 'stop_requested': ok,
                    'instance': instance, 'version': version, 'run_id': run_id,
                    'speed': speed, 'mode': mode,
                    'error': '准备期间车辆状态异常：%s' % mode,
                })
                raise RuntimeError('准备期间车辆状态异常（%s）；已请求停止。' % mode +
                                   _stop_note(ok, detail))
            if time.monotonic() < deadline:
                time.sleep(POLL_INTERVAL)

        phase = 'confirm'
        question = ('确认发车？请核对：实例 %s｜版本 %s｜run_id %s｜速度 %s。'
                    '现场确认车辆在起点、赛道清空、独立急停可用。' %
                    (instance, version, run_id, speed))
        try:
            confirmed = ctx.confirm(question)
        except RuntimeError as exc:
            _cancel(ctx, instance, version, run_id, speed, 'confirm',
                    '已取消发车，未发送发车命令（%s）' % exc, cause=exc)
        if not confirmed:
            _cancel(ctx, instance, version, run_id, speed, 'confirm',
                    '已取消发车，未发送发车命令')

        phase = 'ready'
        try:
            v = _get_vehicle(ctx)
        except RuntimeError as exc:
            _cancel(ctx, instance, version, run_id, speed, 'ready',
                    '发车前无法读取车端状态，未发送发车命令', cause=exc)
        inst_v = v.get('instance')
        if inst_v != instance:
            ctx.emit({
                'event': 'failed', 'stage': 'ready', 'stop_requested': False,
                'instance': instance, 'version': version, 'run_id': run_id,
                'speed': speed, 'mode': v.get('mode'),
                'error': '车端实例已变化：%s' % inst_v,
            })
            raise RuntimeError('发车前车端实例已变化；未发车且未重发，请核对车辆')
        rid_v = v.get('run_id')
        if rid_v != run_id:
            ctx.emit({
                'event': 'failed', 'stage': 'ready', 'stop_requested': False,
                'instance': instance, 'version': version, 'run_id': run_id,
                'speed': speed, 'mode': v.get('mode'),
                'error': 'run_id 已变化：%s' % (rid_v or '空'),
            })
            raise RuntimeError('发车前 run_id 已变化（%s）；未发车且未重发，请核对车端状态' %
                               (rid_v or '空'))
        cur_v = _current(v)
        if cur_v != version:
            _cancel(ctx, instance, version, run_id, speed, 'ready',
                    '发车前已部署版本已变化（%s），未发车' % cur_v)
        sp_v = v.get('speed')
        if sp_v != speed:
            _cancel(ctx, instance, version, run_id, speed, 'ready',
                    '发车前速度档与准备不符（%s），未发车' % sp_v)
        mode = v.get('mode')
        if mode == 'ready':
            if not _fresh(v):
                _cancel(ctx, instance, version, run_id, speed, 'ready',
                        '发车前就绪状态已过期，未发车')
        elif mode in ('stopped', 'finished'):
            reason = v.get('msg') or _task(v).get('reason') or ''
            ctx.emit({
                'event': 'failed', 'stage': 'ready', 'stop_requested': False,
                'instance': instance, 'version': version, 'run_id': run_id,
                'speed': speed, 'mode': mode,
                'msg': v.get('msg') or '', 'error': reason,
            })
            raise RuntimeError('发车前车辆已%s%s' %
                               (mode, '（%s）' % reason if reason else ''))
        elif mode in ('starting', 'running'):
            ok, detail = _stop_quiet(ctx)
            ctx.emit({
                'event': 'unknown', 'stage': 'ready', 'stop_requested': ok,
                'instance': instance, 'version': version, 'run_id': run_id,
                'speed': speed, 'mode': mode,
                'error': '车辆已处于 %s，未重复发车' % mode,
            })
            raise RuntimeError('发车前车辆已处于 %s；未重复发车。' % mode +
                               _stop_note(ok, detail))
        elif mode == 'preparing':
            _cancel(ctx, instance, version, run_id, speed, 'ready',
                    '车端尚未就绪，未发车')
        else:
            _cancel(ctx, instance, version, run_id, speed, 'ready',
                    '发车前车辆状态异常（%s），未发车' % mode)

        phase = 'start'
        start_error = None
        try:
            s = ctx.client.post('/api/vehicle/start', instance=instance,
                                run_id=run_id, confirm=1)
        except RuntimeError as exc:
            start_error = exc
            s = None
        if start_error is None:
            problem = _start_problem(s, instance, version, run_id)
            if problem:
                start_error = RuntimeError(problem)
        recovered = False
        if start_error is not None:
            s = _reconcile_start(ctx, start_error, instance, version, run_id, speed)
            recovered = True
        _emit_status(ctx, s, instance, version, run_id, speed, 'started',
                     ok=True, recovered=recovered)
        phase = 'monitor'
        return _monitor(ctx, instance, version, run_id, speed, s)
    except KeyboardInterrupt:
        return _interrupt(ctx, phase, prepare_sent, instance, version, run_id, speed)


def _start_problem(s, instance, version, run_id):
    if not isinstance(s, dict):
        return '发车响应无效'
    if s.get('ok') is False:
        return str(s.get('msg') or '发车请求被拒绝')
    if s.get('instance') is not None and s.get('instance') != instance:
        return '发车响应实例不一致'
    cur = _current(s)
    if cur is not None and cur != version:
        return '发车响应版本不一致'
    rid = s.get('run_id')
    if rid is not None and rid != run_id:
        return '发车响应 run_id 不一致'
    mode = s.get('mode')
    if mode is not None and mode not in ('starting', 'running', 'finished', 'stopped'):
        return '发车响应状态异常：%s' % mode
    return ''


def _reconcile_start(ctx, exc, instance, version, run_id, speed):
    try:
        v = _get_vehicle(ctx)
    except RuntimeError as read_exc:
        ok, detail = _stop_quiet(ctx)
        ctx.emit({
            'event': 'unknown', 'stage': 'start', 'error': str(exc),
            'status_error': str(read_exc), 'stop_requested': ok,
            'instance': instance, 'version': version, 'run_id': run_id, 'speed': speed,
        })
        raise RuntimeError('发车结果未知：请求失败（%s）且无法读取车端状态。未重发；' % exc +
                           _stop_note(ok, detail)) from exc
    inst_v = v.get('instance')
    mode = v.get('mode')
    rid_v = v.get('run_id')
    if inst_v is not None and inst_v != instance:
        ctx.emit({
            'event': 'unknown', 'stage': 'start', 'error': str(exc), 'stop_requested': False,
            'instance': instance, 'version': version, 'run_id': run_id, 'speed': speed,
            'mode': mode, 'observed_instance': inst_v,
        })
        raise RuntimeError('发车结果未知：车端实例已变为 %s。未重发；请现场核实并使用硬件急停' %
                           inst_v) from exc
    if rid_v != run_id:
        ctx.emit({
            'event': 'unknown', 'stage': 'start', 'error': str(exc), 'stop_requested': False,
            'instance': instance, 'version': version, 'run_id': run_id, 'speed': speed,
            'mode': mode, 'observed_run_id': rid_v,
        })
        raise RuntimeError('发车未确认：车端 run_id 为 %s（当前状态 %s）。未重发；'
                           '请核对车端状态，必要时使用硬件急停' %
                           (rid_v or '空', mode)) from exc
    cur_v = _current(v)
    if cur_v is not None and cur_v != version:
        ok, detail = _stop_quiet(ctx)
        ctx.emit({
            'event': 'unknown', 'stage': 'start', 'error': str(exc), 'stop_requested': ok,
            'instance': instance, 'version': version, 'run_id': run_id, 'speed': speed,
            'mode': mode, 'observed_version': cur_v,
        })
        raise RuntimeError('发车结果未知：已部署版本已变为 %s。未重发；' % cur_v +
                           _stop_note(ok, detail)) from exc
    sp_v = v.get('speed')
    if sp_v is not None and sp_v != speed:
        ok, detail = _stop_quiet(ctx)
        ctx.emit({
            'event': 'unknown', 'stage': 'start', 'error': str(exc), 'stop_requested': ok,
            'instance': instance, 'version': version, 'run_id': run_id, 'speed': speed,
            'mode': mode, 'observed_speed': sp_v,
        })
        raise RuntimeError('发车结果未知：速度档已变为 %s。未重发；' % sp_v +
                           _stop_note(ok, detail)) from exc
    if mode in ('starting', 'running', 'finished'):
        return v
    if mode == 'stopped':
        reason = v.get('msg') or _task(v).get('reason') or ''
        ctx.emit({
            'event': 'failed', 'stage': 'start', 'error': str(exc), 'stop_requested': False,
            'instance': instance, 'version': version, 'run_id': run_id, 'speed': speed,
            'mode': mode, 'msg': v.get('msg') or '', 'reason': reason,
        })
        raise RuntimeError('发车失败：车端已停止%s。未重发' %
                           ('（%s）' % reason if reason else '')) from exc
    if mode in ('ready', 'preparing'):
        ok, detail = _stop_quiet(ctx)
        ctx.emit({
            'event': 'failed', 'stage': 'start', 'error': str(exc), 'stop_requested': ok,
            'instance': instance, 'version': version, 'run_id': run_id, 'speed': speed,
            'mode': mode,
        })
        raise RuntimeError('发车未生效，车端仍为 %s。未重发；' % mode +
                           _stop_note(ok, detail)) from exc
    ok, detail = _stop_quiet(ctx)
    ctx.emit({
        'event': 'unknown', 'stage': 'start', 'error': str(exc), 'stop_requested': ok,
        'instance': instance, 'version': version, 'run_id': run_id, 'speed': speed,
        'mode': mode,
    })
    raise RuntimeError('发车结果未知：车端状态为 %s。未重发；' % mode +
                       _stop_note(ok, detail)) from exc


def _monitor(ctx, instance, version, run_id, speed, initial):
    v = initial
    last_sig = _sig(initial)
    failures = 0
    while True:
        if v is None:
            try:
                v = _get_vehicle(ctx)
                failures = 0
            except RuntimeError as exc:
                failures += 1
                if failures >= MAX_STATUS_FAILURES:
                    ok, detail = _stop_quiet(ctx)
                    ctx.emit({
                        'event': 'unknown', 'stage': 'monitor', 'error': str(exc),
                        'stop_requested': ok, 'instance': instance, 'version': version,
                        'run_id': run_id, 'speed': speed,
                    })
                    raise RuntimeError('监视期间无法读取车端状态，比赛运行状态未知。未重发；' +
                                       _stop_note(ok, detail)) from exc
                time.sleep(POLL_INTERVAL)
                continue

        inst_v = v.get('instance')
        mode = v.get('mode')
        if inst_v is not None and inst_v != instance:
            ctx.emit({
                'event': 'unknown', 'stage': 'monitor', 'stop_requested': False,
                'instance': instance, 'version': version, 'run_id': run_id,
                'speed': speed, 'mode': mode, 'observed_instance': inst_v,
                'error': '车端实例已变化：%s' % inst_v,
            })
            raise RuntimeError('比赛期间车端实例已变化（%s），本次运行状态未知；'
                               '未重发，请现场核实并使用硬件急停' % inst_v)
        rid_v = v.get('run_id')
        if rid_v != run_id:
            ctx.emit({
                'event': 'unknown', 'stage': 'monitor', 'stop_requested': False,
                'instance': instance, 'version': version, 'run_id': run_id,
                'speed': speed, 'mode': mode, 'observed_run_id': rid_v,
                'error': 'run_id 已变化：%s' % (rid_v or '空'),
            })
            raise RuntimeError('比赛期间 run_id 已变化（%s，当前状态 %s），无法确认本次运行结果；'
                               '未重发' % (rid_v or '空', mode))
        cur_v = _current(v)
        if cur_v is not None and cur_v != version:
            ok, detail = _stop_quiet(ctx)
            ctx.emit({
                'event': 'unknown', 'stage': 'monitor', 'stop_requested': ok,
                'instance': instance, 'version': version, 'run_id': run_id,
                'speed': speed, 'mode': mode, 'observed_version': cur_v,
                'error': '已部署版本已变化：%s' % cur_v,
            })
            raise RuntimeError('比赛期间已部署版本已变为 %s，运行状态未知；未重发；' % cur_v +
                               _stop_note(ok, detail))
        sp_v = v.get('speed')
        if sp_v is not None and sp_v != speed:
            ok, detail = _stop_quiet(ctx)
            ctx.emit({
                'event': 'unknown', 'stage': 'monitor', 'stop_requested': ok,
                'instance': instance, 'version': version, 'run_id': run_id,
                'speed': speed, 'mode': mode, 'observed_speed': sp_v,
                'error': '速度档异常：%s' % sp_v,
            })
            raise RuntimeError('比赛期间速度档异常（%s）；' % sp_v +
                               _stop_note(ok, detail))

        if mode == 'finished':
            _emit_status(ctx, v, instance, version, run_id, speed, 'finished', ok=True)
            return 0
        if mode == 'stopped':
            _emit_status(ctx, v, instance, version, run_id, speed, 'stopped', ok=False)
            return 1
        if mode in ('starting', 'running'):
            sig = _sig(v)
            if sig != last_sig:
                last_sig = sig
                _emit_status(ctx, v, instance, version, run_id, speed, 'progress',
                             stage='monitor')
        elif mode in ('preparing', 'ready'):
            ok, detail = _stop_quiet(ctx)
            ctx.emit({
                'event': 'unknown', 'stage': 'monitor', 'stop_requested': ok,
                'instance': instance, 'version': version, 'run_id': run_id,
                'speed': speed, 'mode': mode,
                'error': '车端状态异常：%s' % mode,
            })
            raise RuntimeError('比赛期间车端状态异常（%s），运行状态未知；' % mode +
                               _stop_note(ok, detail))
        else:
            ctx.emit({
                'event': 'unknown', 'stage': 'monitor', 'stop_requested': False,
                'instance': instance, 'version': version, 'run_id': run_id,
                'speed': speed, 'mode': mode,
                'error': '车端状态异常：%s' % mode,
            })
            raise RuntimeError('比赛期间车端状态异常（%s），运行状态未知；未重发' % mode)
        v = None
        time.sleep(POLL_INTERVAL)


def _interrupt(ctx, phase, prepare_sent, instance, version, run_id, speed):
    if phase == 'init' or not prepare_sent:
        ctx.emit({
            'event': 'interrupted', 'stage': phase, 'stop_requested': False,
            'instance': instance, 'version': version, 'run_id': run_id, 'speed': speed,
            'msg': '已中断，未发车',
        })
        return 130
    ok, detail = _stop_quiet(ctx)
    if phase == 'monitor':
        msg = '已中断监视并请求停车。' + _stop_note(ok, detail)
    elif phase == 'start':
        msg = '发车请求被中断，发车结果未知；已请求停止。' + _stop_note(ok, detail)
    else:
        msg = '已中断并取消准备，未发车。' + _stop_note(ok, detail)
    ctx.emit({
        'event': 'interrupted', 'stage': phase, 'stop_requested': ok,
        'instance': instance, 'version': version, 'run_id': run_id, 'speed': speed,
        'msg': msg,
    })
    return 130
