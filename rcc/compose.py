"""Compile named recordings into one timeline without modifying the car."""

import json
from pathlib import Path

from rcc.context import read_object


def register(subparsers):
    p = subparsers.add_parser('compose', help='组合已有动作，输出本地动作表')
    p.add_argument('plan', type=Path, help='包含 name、steps 的 JSON')
    p.add_argument('--out', type=Path, help='新文件，不覆盖已有文件')
    p.set_defaults(handler=run)


def compile_plan(plan, load):
    from car import teleop_record as tr

    name, steps = plan.get('name'), plan.get('steps')
    if (plan.get('version', 1) != 1 or not isinstance(name, str) or not name.strip()
            or not isinstance(steps, list) or not 1 <= len(steps) <= tr.MAX_BLOCKS):
        raise ValueError('需要 version=1、非空 name 和 1–500 个步骤')
    blocks = []
    cache = {}
    gap = 0
    for index, step in enumerate(steps, 1):
        if isinstance(step, dict) and set(step) == {'wait'}:
            wait = step['wait']
            if (not blocks or type(wait) not in (float, int) or not tr.MIN_PAUSE_SEC <= wait <= tr.MAX_GAP_SEC
                    or round(wait, 2) != wait or gap + wait > tr.MAX_GAP_SEC):
                raise ValueError(f'第 {index} 步：等待只能放在动作之间，0.20–30 秒，最多两位小数')
            gap = round(gap + wait, 2)
            continue
        if not isinstance(step, dict) or step.keys() - {'action', 'repeat'}:
            raise ValueError(f'第 {index} 步：仅支持 action、repeat 或 wait')
        source, repeat = step.get('action'), step.get('repeat', 1)
        if not isinstance(source, str) or not source.strip() or type(repeat) is not int or not 1 <= repeat <= 50:
            raise ValueError(f'第 {index} 步：需要动作名称，repeat 范围 1–50')
        if source not in cache:
            doc = load(source)
            parts, warnings, error = tr.validate_blocks(doc.get('blocks'))
            if warnings or error:
                raise ValueError(f'{source}：{error or warnings}')
            # Like an individual replay, ignore the lead-in of each clip.
            parts[0]['gap'] = 0
            cache[source] = parts
        parts = cache[source]
        if len(blocks) + repeat * len(parts) > tr.MAX_BLOCKS:
            raise ValueError('展开后超过 500 段')
        for _ in range(repeat):
            blocks.extend(dict(part) for part in parts)
            blocks[-len(parts)]['gap'] = gap
            gap = 0
    if gap:
        raise ValueError('最后一步不能是等待')
    cleaned, warnings, error = tr.validate_blocks(blocks)
    if warnings or error:
        raise ValueError(error or str(warnings))
    duration = tr.build_timeline(cleaned)[1]
    if duration > 120:
        raise ValueError('组合动作总时长超过 120 秒')
    return dict(version=1, name=name, blocks=cleaned, duration=duration, edited=True,
                seg={'custom': True}, notes='RCC 组合动作', drop_jitter=False)


def run(ctx, args):
    def load(name):
        recording = ctx.client.get('/api/recording', name=name).get('recording')
        if not isinstance(recording, dict):
            raise RuntimeError(f'车端未返回录制：{name}')
        return recording

    doc = compile_plan(read_object(args.plan), load)
    if args.out and not ctx.dry_run:
        with args.out.open('x', encoding='utf-8') as stream:
            json.dump(doc, stream, ensure_ascii=False, indent=2)
        ctx.emit(dict(path=args.out, duration=doc['duration'], count=len(doc['blocks'])))
    else:
        ctx.emit(doc)
    return 0
