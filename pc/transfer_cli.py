#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""transfer_cli.py —— PC 间局域网文件传输的命令行工具（纯标准库，输出 JSON）。

它只和“本机控制台”的 /local/transfer/<action> JSON 接口通信，适合脚本化：
    python pc/transfer_cli.py status
    python pc/transfer_cli.py code
    python pc/transfer_cli.py pair 123456 --host 192.168.1.20
    python pc/transfer_cli.py share D:\\racecar_logs --mode ros
    python pc/transfer_cli.py list <peer-id>
    python pc/transfer_cli.py pull <peer-id> <share-id> run_001 notes.txt
    python pc/transfer_cli.py pull <peer-id> <share-id> --latest
    python pc/transfer_cli.py auto <peer-id> <share-id> --enable --dest D:\\recv
    python pc/transfer_cli.py retry <job-id>

成功时原样输出接口返回的 JSON（包含 "ok": true）；失败时输出
{"ok": false, "msg": "..."} 并返回非零退出码。默认连接 http://127.0.0.1:8090，
也可用环境变量 TRANSFER_URL / RACECAR_TRANSFER_URL 或 --url 指定。
"""
import argparse
import json
import os
import sys
import urllib.error
import urllib.parse
import urllib.request

DEFAULT_TIMEOUT = 20.0
DEFAULT_URL = (
    os.environ.get("TRANSFER_URL")
    or os.environ.get("RACECAR_TRANSFER_URL")
    or "http://127.0.0.1:8090"
)

EPILOG = """常用示例：
  python pc/transfer_cli.py status
  python pc/transfer_cli.py code
  python pc/transfer_cli.py pair 123456 --host 192.168.1.20 --port 8091
  python pc/transfer_cli.py pair 123456
  python pc/transfer_cli.py share D:\\racecar_logs --name 传感器日志 --mode ros
  python pc/transfer_cli.py share /home/me/logs --mode auto
  python pc/transfer_cli.py list <peer-id>
  python pc/transfer_cli.py pull <peer-id> <share-id> run_001 notes.txt
  python pc/transfer_cli.py pull <peer-id> <share-id> --latest --dest D:\\recv
  python pc/transfer_cli.py auto <peer-id> <share-id> --enable --dest D:\\recv
  python pc/transfer_cli.py auto <peer-id> <share-id> --disable
  python pc/transfer_cli.py retry <job-id>
  python pc/transfer_cli.py unshare <share-id>
  python pc/transfer_cli.py forget <peer-id>

说明：
  * 也支持 --url http://127.0.0.1:8090（默认本机 8090，控制台必须保持运行）。
  * pull --latest 优先选择最新一条已就绪的记录目录；没有目录时再选最新就绪文件。
    加 --include-files 可把普通文件也纳入比较。
  * auto 不填 --dest 时，启用前会自动读取当前接收目录或已有规则的保存目录。
"""


class JsonArgumentParser(argparse.ArgumentParser):
    """参数错误也输出 JSON，方便脚本解析。"""

    def error(self, message):
        emit_json({"ok": False, "msg": "参数错误：" + str(message)})
        self.exit(2)


def emit_json(obj):
    text = json.dumps(obj, ensure_ascii=False, indent=2)
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except (AttributeError, ValueError, OSError):
        pass
    try:
        sys.stdout.write(text + "\n")
        sys.stdout.flush()
    except UnicodeEncodeError:
        sys.stdout.write(json.dumps(obj, ensure_ascii=True, indent=2) + "\n")
        sys.stdout.flush()
    except BrokenPipeError:
        pass


def normalize_base_url(value):
    raw = str(value or "").strip() or "http://127.0.0.1:8090"
    if "://" not in raw:
        raw = "http://" + raw
    parsed = urllib.parse.urlsplit(raw)
    if parsed.scheme not in ("http", "https") or not parsed.netloc:
        raise ValueError("控制台地址无效：%s（示例：http://127.0.0.1:8090）" % raw)
    path = parsed.path.rstrip("/")
    if path.endswith("/transfer"):
        path = path[: -len("/transfer")]
    return urllib.parse.urlunsplit((parsed.scheme, parsed.netloc, path, "", ""))


def call_api(base_url, timeout, action, payload=None):
    """POST JSON 到 /local/transfer/<action>，始终返回 dict。"""
    url = "%s/local/transfer/%s" % (base_url, urllib.parse.quote(action, safe=""))
    body = json.dumps(payload if payload is not None else {}, ensure_ascii=False).encode("utf-8")
    request = urllib.request.Request(
        url,
        data=body,
        headers={
            "Content-Type": "application/json",
            "Accept": "application/json",
            "User-Agent": "racecar-transfer-cli",
        },
        method="POST",
    )
    timeout = max(1.0, float(timeout or DEFAULT_TIMEOUT))
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            raw = response.read()
    except urllib.error.HTTPError as exc:
        raw = b""
        try:
            raw = exc.read()
        except OSError:
            pass
        data = parse_json_bytes(raw)
        if isinstance(data, dict):
            data["ok"] = False
            if not data.get("msg"):
                data["msg"] = "控制台返回 HTTP %s" % exc.code
            return data
        return {"ok": False, "msg": "控制台返回 HTTP %s" % exc.code}
    except urllib.error.URLError as exc:
        reason = getattr(exc, "reason", exc)
        return {
            "ok": False,
            "msg": "无法连接本机控制台 %s（%s）。请确认控制台正在运行，且 --url 指向本机 127.0.0.1/localhost。"
                   % (base_url, reason),
        }
    except TimeoutError:
        return {"ok": False, "msg": "请求超时：本机控制台在 %.0f 秒内没有响应" % timeout}
    except OSError as exc:
        return {"ok": False, "msg": "请求本机控制台失败：%s" % exc}
    data = parse_json_bytes(raw)
    if not isinstance(data, dict):
        return {"ok": False, "msg": "本机控制台返回了无法解析的数据"}
    if "ok" not in data:
        data["ok"] = True
    return data


def parse_json_bytes(raw):
    if not raw:
        return None
    try:
        return json.loads(raw.decode("utf-8", "replace"))
    except (ValueError, UnicodeError):
        return None


def number(value):
    try:
        result = float(value)
    except (TypeError, ValueError):
        return 0.0
    return result if result == result else 0.0


def cmd_status(api, args):
    return api("state", {})


def cmd_code(api, args):
    return api("code", {})


def cmd_pair(api, args):
    payload = {"code": str(args.code).strip()}
    host = str(args.host or "").strip()
    if host:
        payload["host"] = host
    if args.port is not None:
        payload["port"] = args.port
    return api("pair", payload)


def cmd_forget(api, args):
    return api("forget", {"peer": args.peer})


def cmd_share(api, args):
    payload = {"path": args.path, "mode": args.mode}
    if args.name is not None:
        payload["name"] = args.name
    return api("share", payload)


def cmd_unshare(api, args):
    return api("unshare", {"share": args.share})


def cmd_list(api, args):
    return api("list", {"peer": args.peer})


def cmd_retry(api, args):
    return api("retry", {"id": args.id})


def cmd_pull(api, args):
    names = list(args.names or [])
    if args.latest and names:
        return {"ok": False, "msg": "使用 --latest 时不要再指定条目名"}
    if args.include_files and not args.latest:
        return {"ok": False, "msg": "--include-files 只能和 --latest 一起使用"}
    if not args.latest and not names:
        return {"ok": False, "msg": "请指定要拉取的顶层条目名，或使用 --latest 拉取最新就绪记录"}

    payload = {"peer": args.peer, "share": args.share}
    dest = str(args.dest or "").strip()
    if dest:
        payload["dest"] = dest
    if not args.latest:
        payload["names"] = names
        return api("pull", payload)

    listed = api("list", {"peer": args.peer})
    if not listed.get("ok"):
        return listed
    shares = listed.get("shares") if isinstance(listed.get("shares"), list) else []
    share = next((s for s in shares if isinstance(s, dict) and str(s.get("id")) == str(args.share)), None)
    if share is None:
        available = ", ".join(str(s.get("id")) for s in shares if isinstance(s, dict) and s.get("id"))
        suffix = "（可用：%s）" % available if available else ""
        return {"ok": False, "msg": "对端没有这个共享目录：%s%s" % (args.share, suffix)}
    items = share.get("items") if isinstance(share.get("items"), list) else []
    ready = [
        item for item in items
        if isinstance(item, dict) and item.get("ready") is True
        and isinstance(item.get("name"), str) and item.get("name")
    ]
    if not ready:
        if share.get("error"):
            return {"ok": False, "msg": str(share.get("error"))}
        return {"ok": False, "msg": "这个共享目录里没有已就绪的记录可拉取"}

    directories = [item for item in ready if item.get("dir") is True]
    if args.include_files or not directories:
        pool = ready
    else:
        pool = directories
    latest = max(pool, key=lambda item: (number(item.get("mtime")), number(item.get("size")), str(item.get("name"))))
    payload["names"] = [latest["name"]]
    pulled = api("pull", payload)
    if not pulled.get("ok"):
        return pulled
    result = {
        "ok": True,
        "peer": args.peer,
        "share": args.share,
        "name": latest["name"],
        "item": latest,
    }
    if isinstance(pulled.get("jobs"), list):
        result["jobs"] = pulled["jobs"]
    for key, value in pulled.items():
        if key not in result:
            result[key] = value
    return result


def cmd_auto(api, args):
    enabled = bool(args.enable)
    dest = str(args.dest or "").strip()
    if not dest:
        state = api("state", {})
        if state.get("ok"):
            rules = state.get("rules") if isinstance(state.get("rules"), list) else []
            rule = next(
                (
                    r for r in rules
                    if isinstance(r, dict)
                    and str(r.get("peer")) == str(args.peer)
                    and str(r.get("share")) == str(args.share)
                    and r.get("dest")
                ),
                None,
            )
            dest = str((rule or {}).get("dest") or state.get("dest") or "").strip()
        elif enabled:
            return {
                "ok": False,
                "msg": "无法读取默认接收目录：%s。请用 --dest 指定保存目录。"
                       % (state.get("msg") or "状态读取失败"),
            }
    if enabled and not dest:
        return {"ok": False, "msg": "未提供 --dest，且本机状态里没有默认接收目录"}
    payload = {
        "peer": args.peer,
        "share": args.share,
        "enabled": enabled,
        "dest": dest,
    }
    return api("auto", payload)


def build_parser():
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument(
        "--url",
        default=argparse.SUPPRESS,
        help="本机控制台地址（默认环境变量 TRANSFER_URL 或 http://127.0.0.1:8090）",
    )
    common.add_argument(
        "--timeout",
        type=float,
        default=argparse.SUPPRESS,
        help="单次请求超时秒数（默认 %.0f）" % DEFAULT_TIMEOUT,
    )

    parser = JsonArgumentParser(
        prog="transfer_cli.py",
        description="Racecar PC 间局域网文件传输命令行工具；所有输出均为 JSON。",
        epilog=EPILOG,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--url",
        default=DEFAULT_URL,
        help="本机控制台地址（默认环境变量 TRANSFER_URL 或 http://127.0.0.1:8090）",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=DEFAULT_TIMEOUT,
        help="单次请求超时秒数（默认 %.0f）" % DEFAULT_TIMEOUT,
    )
    sub = parser.add_subparsers(dest="command", metavar="<命令>", title="命令", required=True)

    def add(name, help_text, handler, aliases=None):
        p = sub.add_parser(name, aliases=aliases or [], parents=[common], help=help_text, description=help_text)
        p.set_defaults(handler=handler)
        return p

    p = add("status", "显示本机状态：名称/地址、配对码、共享、对端、任务、自动规则", cmd_status, aliases=["state"])
    p.set_defaults(handler=cmd_status)

    p = add("code", "生成 5 分钟有效的 6 位一次性配对码", cmd_code)
    p.set_defaults(handler=cmd_code)

    p = add("pair", "用对方生成的配对码配对设备；不填 --host 时自动广播发现", cmd_pair)
    p.add_argument("code", help="对方电脑生成的 6 位配对码")
    p.add_argument("--host", default=None, help="对方 IPv4 地址（可选；留空自动广播发现）")
    p.add_argument("--port", type=int, default=None, help="对方传输端口（可选，默认 8091）")
    p.set_defaults(handler=cmd_pair)

    p = add("forget", "断开并移除一台已配对设备（同时移除它的自动拉取规则）", cmd_forget)
    p.add_argument("peer", help="设备 id（配对成功时返回的 peer）")
    p.set_defaults(handler=cmd_forget)

    p = add("share", "在本机添加只读共享目录（录制端配置一次）", cmd_share)
    p.add_argument("path", help="要共享的现有目录绝对路径")
    p.add_argument("--name", default=None, help="对端显示的共享名称（可选，默认目录名）")
    p.add_argument("--mode", choices=["auto", "ros"], default="auto",
                   help="识别模式：auto 通用静默 3 秒（默认）；ros 要求每条记录有 metadata.yaml")
    p.set_defaults(handler=cmd_share)

    p = add("unshare", "取消本机共享目录（不会删除原文件）", cmd_unshare)
    p.add_argument("share", help="本机共享目录 id")
    p.set_defaults(handler=cmd_unshare)

    p = add("list", "查看对端设备的共享目录与顶层条目（含大小、时间、就绪/录制中）", cmd_list, aliases=["ls"])
    p.add_argument("peer", help="已配对设备 id")
    p.set_defaults(handler=cmd_list)

    p = add("pull", "拉取指定顶层条目，或用 --latest 拉取最新就绪记录", cmd_pull)
    p.add_argument("peer", help="已配对设备 id")
    p.add_argument("share", help="对端共享目录 id（可从 list 输出获取）")
    p.add_argument("names", nargs="*", metavar="NAME",
                   help="要拉取的顶层条目名（文件或整次记录目录）；与 --latest 二选一")
    p.add_argument("--latest", action="store_true",
                   help="自动选择最新一条已就绪记录（默认优先目录记录）")
    p.add_argument("--include-files", action="store_true",
                   help="配合 --latest：普通文件也参与最新比较（默认优先目录记录）")
    p.add_argument("--dest", default=None, help="接收目录绝对路径（可选，默认接收目录）")
    p.set_defaults(handler=cmd_pull)

    p = add("auto", "开启或关闭自动拉取规则（启用后拉取新增/变化/仍在录制的记录，跳过旧就绪记录）", cmd_auto)
    p.add_argument("peer", help="已配对设备 id")
    p.add_argument("share", help="对端共享目录 id")
    toggle = p.add_mutually_exclusive_group(required=True)
    toggle.add_argument("--enable", action="store_true", help="开启自动拉取")
    toggle.add_argument("--disable", action="store_true", help="关闭自动拉取")
    p.add_argument("--dest", default=None,
                   help="自动拉取的接收目录绝对路径（可选；启用时默认取状态里的默认接收目录）")
    p.set_defaults(handler=cmd_auto)

    p = add("retry", "重试一个失败的拉取任务", cmd_retry)
    p.add_argument("id", help="失败任务的 job id")
    p.set_defaults(handler=cmd_retry)

    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        base_url = normalize_base_url(args.url)
    except ValueError as exc:
        emit_json({"ok": False, "msg": str(exc)})
        return 1

    def api(action, payload=None):
        return call_api(base_url, args.timeout, action, payload)

    try:
        result = args.handler(api, args)
    except KeyboardInterrupt:
        result = {"ok": False, "msg": "已中断"}
        emit_json(result)
        return 130
    except Exception as exc:  # noqa: BLE001 - CLI 任何异常都以 JSON 返回
        result = {"ok": False, "msg": "执行失败：%s" % exc}
        emit_json(result)
        return 1
    if not isinstance(result, dict):
        result = {"ok": False, "msg": "内部错误：接口结果不是 JSON 对象"}
    emit_json(result)
    return 0 if result.get("ok") is True else 1


if __name__ == "__main__":
    sys.exit(main())
