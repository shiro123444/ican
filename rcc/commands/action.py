"""动作库：录制、查看、编辑、预检与回放。

回放的真实启动顺序固定为：预检（失败即拒绝，不提供跳过）→ 交互确认 →
单次 POST 启动（禁止自动重发）→ 定时心跳并轮询状态；Ctrl+C 或监控异常时
只尝试一次停止。绝不绕过预检或重试启动。
"""

import math
import os
import time

from rcc import actions


def _add_replay_args(parser):
    parser.add_argument("name", help="录制名称（车端 recordings 下的名字）")
    parser.add_argument("--from", dest="from_block", type=int, metavar="N",
                        help="起始段号（1 起，含）")
    parser.add_argument("--to", dest="to_block", type=int, metavar="N",
                        help="结束段号（含）")
    parser.add_argument("--scale", "--time-scale", dest="scale", type=float,
                        metavar="X", help="时间倍率 0.25–2.0（只缩放时长/停顿）")
    parser.add_argument("--include-gap", "--include-first-gap", dest="include_gap",
                        action="store_true", help="局部运行时也执行第一段的前停顿")
    parser.set_defaults(drop_jitter=None, jitter=None)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--drop-jitter", dest="drop_jitter", action="store_const",
                       const=True, help="回放时跳过短动作/短停顿（默认开）")
    group.add_argument("--keep-jitter", "--no-drop-jitter", "--no-jitter",
                       dest="drop_jitter", action="store_const", const=False,
                       help="回放时保留全部抖动")
    group.add_argument("--jitter", dest="jitter", choices=("on", "off", "1", "0"),
                       help="抖动过滤：on/1 剔除，off/0 保留")


def register(subparsers):
    parser = subparsers.add_parser("action", help="动作库：录制、编辑、预检与回放")
    parser.set_defaults(handler=run)
    sub = parser.add_subparsers(dest="action_cmd", metavar="子命令", required=True)

    p = sub.add_parser("list", help="列出车端录制")
    p.set_defaults(handler=run)

    p = sub.add_parser("show", help="查看一条录制（默认省略 raw）")
    p.add_argument("name")
    p.add_argument("--raw", action="store_true", help="包含原始 raw 采样")
    p.set_defaults(handler=run)

    p = sub.add_parser("record", help="开始录制，或 --stop 停止并保存")
    p.add_argument("name", nargs="?", help="录制名称（留空由车端生成时间戳名）")
    p.add_argument("--stop", dest="record_stop", action="store_true",
                   help="停止当前录制并保存")
    p.add_argument("--wait", action="store_true", help="开始后等待录制结束")
    p.add_argument("--poll-interval", type=float, default=1.0, metavar="SEC")
    p.add_argument("--timeout", type=float, default=0.0, metavar="SEC",
                   help="--wait 的最长等待时间，0 表示不限")
    p.set_defaults(handler=run)

    p = sub.add_parser("save", help="用本地 JSON/动作表覆盖已有录制")
    p.add_argument("name")
    p.add_argument("--file", "--blocks", dest="file", required=True,
                   help="本地 JSON：录制文档/动作数组/旧格式")
    p.add_argument("--notes", help="备注（留空沿用原录制/文件中的备注）")
    p.set_defaults(handler=run)

    p = sub.add_parser("preview", help="只读预览时间线，不发车")
    _add_replay_args(p)
    p.set_defaults(handler=run)

    p = sub.add_parser("check", help="回放预检（含硬件、冲突检查）")
    _add_replay_args(p)
    p.set_defaults(handler=run)

    p = sub.add_parser("run", help="预检、确认后真实回放并维持心跳")
    _add_replay_args(p)
    p.add_argument("--on-block", choices=("pause", "abort", "auto"),
                   help="遇障策略（默认由车端决定：pause）")
    p.add_argument("--beat", type=float, metavar="SEC",
                   help="心跳超时秒数（0=关闭；默认由车端决定）")
    p.add_argument("--heartbeat-interval", type=float, default=1.0, metavar="SEC")
    p.add_argument("--poll-interval", type=float, default=0.5, metavar="SEC")
    p.set_defaults(handler=run)

    p = sub.add_parser("status", help="查看回放状态")
    p.add_argument("--record", action="store_true", help="同时查看录制状态")
    p.set_defaults(handler=run)

    for cmd, text in (("pause", "暂停回放"), ("resume", "确认后继续回放"),
                      ("stop", "立即停止回放")):
        p = sub.add_parser(cmd, help=text)
        p.set_defaults(handler=run)

    p = sub.add_parser("import", help="读取本地/旧格式 JSON 并规范化，可写入车端已有录制")
    p.add_argument("file")
    p.add_argument("--name", help="写入车端已有录制名")
    p.add_argument("--notes", help="备注")
    p.add_argument("--out", help="另存规范化后的现代 JSON")
    p.set_defaults(handler=run)

    p = sub.add_parser("export", help="导出车端录制的现代 JSON（保留 raw）")
    p.add_argument("name")
    p.add_argument("--out", help="输出文件（默认 <name>.json；- 输出到 emit）")
    p.add_argument("--no-raw", action="store_true", help="不导出 raw 原始采样")
    p.set_defaults(handler=run)

    from rcc import compose
    compose.register(sub)


# ---- 公共辅助 --------------------------------------------------------------

def _check_dict(res, what):
    if not isinstance(res, dict):
        raise RuntimeError("%s：车端返回格式错误" % what)
    if res.get("ok") is False:
        raise RuntimeError(res.get("msg") or res.get("error") or ("%s失败" % what))
    return res


def _record_of(res, what="读取录制"):
    res = _check_dict(res, what)
    rec = res.get("recording", res)
    if not isinstance(rec, dict):
        raise RuntimeError("%s：车端返回格式错误" % what)
    return rec


def _drop_jitter(args):
    jitter = getattr(args, "jitter", None)
    if jitter is not None:
        return str(jitter).lower() in ("on", "1", "true", "yes")
    val = getattr(args, "drop_jitter", None)
    return True if val is None else bool(val)


def _validate_common(args):
    fi = getattr(args, "from_block", None)
    ti = getattr(args, "to_block", None)
    if fi is not None and fi < 1:
        raise ValueError("--from 必须 >= 1")
    if ti is not None and ti < 1:
        raise ValueError("--to 必须 >= 1")
    if fi is not None and ti is not None and fi > ti:
        raise ValueError("--from 不能大于 --to")
    scale = getattr(args, "scale", None)
    if scale is not None:
        if not math.isfinite(scale) or not actions.SCALE_MIN <= scale <= actions.SCALE_MAX:
            raise ValueError("--scale 必须在 %.2f–%.2f 之间" % (
                actions.SCALE_MIN, actions.SCALE_MAX))


def _replay_params(args):
    _validate_common(args)
    params = {
        "drop_jitter": "1" if _drop_jitter(args) else "0",
        "include_gap": "1" if getattr(args, "include_gap", False) else "0",
    }
    if getattr(args, "from_block", None) is not None:
        params["from"] = str(args.from_block)
    if getattr(args, "to_block", None) is not None:
        params["to"] = str(args.to_block)
    if getattr(args, "scale", None) is not None:
        params["scale"] = str(args.scale)
    return params


def _warnings(*groups):
    out = []
    for group in groups:
        if isinstance(group, (list, tuple)):
            for item in group:
                text = str(item)
                if text and text not in out:
                    out.append(text)
    return out


def _stop_once(ctx):
    """Ctrl+C/异常时尝试停止一次；不重试、不再发启动。"""
    try:
        res = ctx.client.post("/api/replay/stop")
        return res if isinstance(res, dict) else {"ok": False, "msg": "停止返回格式错误"}
    except Exception as exc:  # noqa: BLE001 - 清理阶段尽量给出原因
        return {"ok": False, "error": str(exc)}


def _record_stop_once(ctx):
    try:
        res = ctx.client.post("/api/record/stop")
        return res if isinstance(res, dict) else {"ok": False, "msg": "停止录制返回格式错误"}
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "error": str(exc)}


def _remote_save(ctx, name, blocks, notes, warnings, dry_run):
    """把 blocks 写到车端已存在录制（/api/recording/save）。"""
    name = actions.sanitize_name(name)
    if notes is None and not dry_run:
        try:
            rec = _record_of(ctx.client.get("/api/recording", name=name), "读取原录制")
            notes = rec.get("notes")
        except (RuntimeError, ValueError):
            notes = None
    body = {"blocks": blocks, "notes": "" if notes is None else str(notes)}
    summary = {
        "blocks": len(blocks),
        "duration": actions.blocks_total(blocks, include_first_gap=False),
        "notes": body["notes"],
        "warnings": list(warnings),
    }
    if dry_run:
        return {"ok": True, "dry_run": True, "name": name, "would_save": True,
                "summary": summary}
    result = _check_dict(ctx.client.post_json("/api/recording/save", body, name=name),
                         "保存录制")
    out = {"ok": True, "name": result.get("name") or name}
    out.update({k: v for k, v in result.items() if k not in ("ok", "name")})
    out["warnings"] = _warnings(out.get("warnings"), warnings)
    out["summary"] = summary
    return out


# ---- 子命令实现 ------------------------------------------------------------

def _cmd_list(ctx, args):
    res = _check_dict(ctx.client.get("/api/recordings"), "读取录制列表")
    out = {"ok": True}
    out.update(res)
    items = res.get("items")
    out["count"] = len(items) if isinstance(items, list) else 0
    ctx.emit(out)
    return 0


def _cmd_show(ctx, args):
    res = ctx.client.get("/api/recording", name=args.name)
    rec = _record_of(res)
    try:
        doc = actions.parse_document(rec, name=rec.get("name") or args.name)
        summary = actions.describe_document(doc)
        warns = doc.get("warnings") or []
    except ValueError as exc:
        doc = dict(rec)
        doc.setdefault("warnings", [])
        if str(exc) not in doc["warnings"]:
            doc["warnings"].append(str(exc))
        summary = actions.describe_document(doc)
        warns = [str(exc)]
    if not args.raw:
        doc.pop("raw", None)
    ctx.emit({"ok": True, "name": doc.get("name") or args.name,
              "recording": doc, "summary": summary,
              "warnings": _warnings(doc.get("warnings"), warns)})
    return 0


def _cmd_preview(ctx, args):
    params = _replay_params(args)
    rec = _record_of(ctx.client.get("/api/recording", name=args.name))
    doc = actions.parse_document(rec, name=rec.get("name") or args.name)
    plan = ctx.client.post_json("/api/replay/plan", {"blocks": doc["blocks"]}, **params)
    if not isinstance(plan, dict):
        raise RuntimeError("预览：车端返回格式错误")
    if plan.get("ok") is False and not plan.get("steps"):
        raise RuntimeError(plan.get("msg") or "预览失败")
    out = {"ok": bool(plan.get("ok", True)), "name": doc.get("name") or args.name,
           "preview": True, "summary": actions.describe_document(doc)}
    out.update({k: v for k, v in plan.items() if k != "ok"})
    out["warnings"] = _warnings(doc.get("warnings"), plan.get("warnings"))
    ctx.emit(out)
    return 0


def _cmd_check(ctx, args):
    params = _replay_params(args)
    params["name"] = args.name
    pre = ctx.client.get("/api/replay/preflight", **params)
    if not isinstance(pre, dict):
        raise RuntimeError("预检：车端返回格式错误")
    ok = bool(pre.get("ok") and pre.get("doc_ok", True))
    out = {"ok": ok, "name": args.name}
    out.update({k: v for k, v in pre.items() if k != "ok"})
    out["ok"] = ok
    ctx.emit(out)
    return 0 if ok else 1


def _cmd_run(ctx, args):
    params = _replay_params(args)
    hb = args.heartbeat_interval
    poll = args.poll_interval
    for label, value in (("--heartbeat-interval", hb), ("--poll-interval", poll)):
        if not math.isfinite(value) or value <= 0:
            raise ValueError("%s 必须是正数" % label)
    if args.beat is not None and (not math.isfinite(args.beat) or args.beat < 0):
        raise ValueError("--beat 不能为负数")
    name = args.name
    pre_params = dict(params, name=name)
    pre = _check_dict(ctx.client.get("/api/replay/preflight", **pre_params), "预检")
    if not pre.get("ok") or pre.get("doc_ok") is False:
        detail = pre.get("msg") or "预检未通过"
        conflicts = pre.get("conflicts") or []
        if conflicts:
            detail += "（冲突：%s）" % "、".join(map(str, conflicts))
        raise RuntimeError("回放预检未通过，已拒绝发车：" + detail)
    start_params = dict(params)
    start_params["name"] = name
    if args.on_block is not None:
        start_params["on_block"] = args.on_block
    if args.beat is not None:
        start_params["beat"] = str(args.beat)
    if ctx.dry_run:
        ctx.emit({"ok": True, "dry_run": True, "name": name,
                  "would_start": True, "params": start_params,
                  "preflight": pre})
        return 0
    drop = _drop_jitter(args)
    message = (
        "即将回放录制「%s」：第 %s–%s 段（共 %s 段），预计总时长 %.1fs，倍率 %s，"
        "剔除抖动=%s，遇障策略=%s，心跳超时=%s。\n"
        "请确认场地无人、急停在手，继续会让车辆真实运动。"
        % (name, pre.get("from", args.from_block or 1), pre.get("to", "末"),
           pre.get("blocks", "?"), float(pre.get("total") or 0.0),
           pre.get("scale", args.scale if args.scale is not None else 1.0),
           "开" if drop else "关", args.on_block or "pause",
           ("%gs" % args.beat) if args.beat is not None else "车端默认")
    )
    warns = _warnings(pre.get("warnings"))
    if warns:
        message += "\n提示：" + "；".join(warns[:5])
    if ctx.confirm(message) is not True:
        raise RuntimeError("操作已取消")

    try:
        start_res = ctx.client.post("/api/replay/start", **start_params)
    except KeyboardInterrupt:
        stop_res = _stop_once(ctx)
        ctx.emit({"ok": False, "interrupted": True, "name": name,
                  "stop": stop_res})
        return 130
    except Exception:
        stop_res = _stop_once(ctx)
        raise
    start_res = _check_dict(start_res, "启动回放")

    status = None
    try:
        next_beat = 0.0
        while True:
            status = _check_dict(ctx.client.get("/api/replay/status"), "读取回放状态")
            if not status.get("running"):
                break
            now = time.monotonic()
            if next_beat <= 0.0 or now >= next_beat:
                beat_res = _check_dict(ctx.client.post("/api/replay/beat"), "发送心跳")
                if beat_res.get("ok") is False:
                    raise RuntimeError(beat_res.get("msg") or "心跳被拒绝")
                next_beat = time.monotonic() + hb
            time.sleep(poll)
    except KeyboardInterrupt:
        stop_res = _stop_once(ctx)
        ctx.emit({"ok": False, "interrupted": True, "name": name,
                  "status": status, "stop": stop_res})
        return 130
    except Exception as exc:
        stop_res = _stop_once(ctx)
        detail = stop_res.get("msg") or stop_res.get("error") or "已尝试停止"
        raise RuntimeError("%s；停止结果：%s" % (exc, detail)) from exc

    state = status.get("state")
    reason = status.get("reason") or ""
    completed = state == "done" or reason == "完成"
    out = {"ok": completed, "name": status.get("name") or name,
           "state": state, "reason": reason,
           "elapsed": status.get("elapsed"), "total": status.get("total"),
           "progress": status.get("progress"), "status": status,
           "start": start_res}
    ctx.emit(out)
    return 0 if completed else 1


def _cmd_status(ctx, args):
    res = _check_dict(ctx.client.get("/api/replay/status"), "读取回放状态")
    out = {"ok": True}
    out.update(res)
    if args.record:
        out["record"] = _check_dict(ctx.client.get("/api/record/status"), "读取录制状态")
    ctx.emit(out)
    return 0


def _cmd_pause(ctx, args):
    if ctx.dry_run:
        ctx.emit({"ok": True, "dry_run": True, "target": ctx.client.base,
                  "path": "/api/replay/pause"})
        return 0
    res = ctx.client.post("/api/replay/pause")
    res = _check_dict(res, "暂停回放")
    out = {"ok": True}
    out.update(res)
    ctx.emit(out)
    return 0


def _cmd_resume(ctx, args):
    if ctx.dry_run:
        ctx.emit({"ok": True, "dry_run": True, "target": ctx.client.base,
                  "path": "/api/replay/resume"})
        return 0
    message = ("继续回放会让车辆重新运动。请确认前方道路已清空、急停在手。"
               "确认继续回放？")
    if ctx.confirm(message) is not True:
        raise RuntimeError("操作已取消")
    res = ctx.client.post("/api/replay/resume")
    res = _check_dict(res, "继续回放")
    out = {"ok": True}
    out.update(res)
    ctx.emit(out)
    return 0


def _cmd_stop(ctx, args):
    if ctx.dry_run:
        ctx.emit({"ok": True, "dry_run": True, "target": ctx.client.base,
                  "path": "/api/replay/stop"})
        return 0
    res = ctx.client.post("/api/replay/stop")
    res = _check_dict(res, "停止回放")
    out = {"ok": True}
    out.update(res)
    ctx.emit(out)
    return 0


def _cmd_record(ctx, args):
    poll = args.poll_interval
    if not math.isfinite(poll) or poll <= 0:
        raise ValueError("--poll-interval 必须是正数")
    if not math.isfinite(args.timeout) or args.timeout < 0:
        raise ValueError("--timeout 不能为负数")
    if args.record_stop:
        if args.wait:
            raise ValueError("--stop 不能与 --wait 同时使用")
        if ctx.dry_run:
            ctx.emit({"ok": True, "dry_run": True, "target": ctx.client.base,
                      "path": "/api/record/stop"})
            return 0
        res = _check_dict(ctx.client.post("/api/record/stop"), "停止录制")
        out = {"ok": True}
        out.update(res)
        ctx.emit(out)
        return 0

    name = actions.sanitize_name(args.name) if args.name else None
    params = {"name": name} if name else {}
    if ctx.dry_run:
        ctx.emit({"ok": True, "dry_run": True, "target": ctx.client.base,
                  "path": "/api/record/start", "params": params})
        return 0
    start_res = _check_dict(ctx.client.post("/api/record/start", **params), "开始录制")
    if not args.wait:
        out = {"ok": True, "waiting": False}
        out.update(start_res)
        ctx.emit(out)
        return 0

    started = time.monotonic()
    status = None
    try:
        while True:
            status = _check_dict(ctx.client.get("/api/record/status"), "读取录制状态")
            if not status.get("running"):
                break
            if args.timeout and time.monotonic() - started >= args.timeout:
                stop_res = _record_stop_once(ctx)
                raise RuntimeError("等待录制结束超时；停止结果：%s"
                                   % (stop_res.get("msg") or stop_res.get("error") or stop_res))
            time.sleep(poll)
    except KeyboardInterrupt:
        stop_res = _record_stop_once(ctx)
        ctx.emit({"ok": False, "interrupted": True, "status": status,
                  "stop": stop_res})
        return 130
    except Exception:
        raise

    stop_res = _check_dict(ctx.client.post("/api/record/stop"), "停止并保存录制")
    out = {"ok": True, "waiting": True, "start": start_res,
           "status": status, "stop": stop_res}
    ctx.emit(out)
    return 0


def _cmd_save(ctx, args):
    data = actions.load_json_file(args.file)
    doc = actions.parse_document(data, name=args.name, notes=args.notes)
    source_notes = doc.get("notes") if (args.notes is not None or
                                        (isinstance(data, dict) and "notes" in data)) else None
    out = _remote_save(ctx, args.name, doc["blocks"], source_notes,
                       doc.get("warnings") or [], ctx.dry_run)
    ctx.emit(out)
    return 0


def _cmd_import(ctx, args):
    data = actions.load_json_file(args.file)
    name = args.name or (data.get("name") if isinstance(data, dict) else None)
    doc = actions.parse_document(data, name=args.name, notes=args.notes)
    summary = actions.describe_document(doc)
    source_notes = doc.get("notes") if (args.notes is not None or
                                        (isinstance(data, dict) and "notes" in data)) else None
    out = {"ok": True, "dry_run": bool(ctx.dry_run), "name": doc.get("name") or name,
           "summary": summary, "warnings": list(doc.get("warnings") or []),
           "legacy_converted": bool(doc.get("legacy_converted"))}

    if args.out:
        if ctx.dry_run:
            out["would_write"] = os.path.abspath(os.path.expanduser(args.out))
        else:
            out["out"] = actions.write_json_file(args.out, doc)

    if args.name:
        saved = _remote_save(ctx, args.name, doc["blocks"], source_notes,
                             doc.get("warnings") or [], ctx.dry_run)
        out["save"] = saved
        out["ok"] = bool(saved.get("ok", True))

    if not args.out and not args.name:
        out["doc"] = doc
    ctx.emit(out)
    return 0 if out.get("ok") else 1


def _cmd_export(ctx, args):
    rec = _record_of(ctx.client.get("/api/recording", name=args.name))
    doc = actions.parse_document(rec, name=rec.get("name") or args.name)
    if args.no_raw:
        doc.pop("raw", None)
    summary = actions.describe_document(doc)
    if args.out == "-":
        ctx.emit({"ok": True, "name": doc.get("name") or args.name,
                  "summary": summary, "warnings": list(doc.get("warnings") or []),
                  "doc": doc})
        return 0
    path = args.out or (actions.sanitize_name(doc.get("name") or args.name) + ".json")
    expanded = os.path.abspath(os.path.expanduser(path))
    out = {"ok": True, "name": doc.get("name") or args.name,
           "summary": summary, "warnings": list(doc.get("warnings") or [])}
    if ctx.dry_run:
        out.update({"dry_run": True, "would_write": expanded})
    else:
        out["path"] = actions.write_json_file(path, doc)
    ctx.emit(out)
    return 0


_HANDLERS = {
    "list": _cmd_list,
    "show": _cmd_show,
    "record": _cmd_record,
    "save": _cmd_save,
    "preview": _cmd_preview,
    "check": _cmd_check,
    "run": _cmd_run,
    "status": _cmd_status,
    "pause": _cmd_pause,
    "resume": _cmd_resume,
    "stop": _cmd_stop,
    "import": _cmd_import,
    "export": _cmd_export,
}


def run(ctx, args):
    handler = _HANDLERS.get(getattr(args, "action_cmd", None))
    if handler is None:
        raise ValueError("未知动作库子命令：%s" % getattr(args, "action_cmd", ""))
    return handler(ctx, args)
