#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""deploy.py —— 跨平台部署 car/ 到车端 ~/racecar/（macOS / Linux / Windows 通用）。

用法：
    python3 pc/deploy.py                   # 只预览要传的文件，不传输
    python3 pc/deploy.py --go              # 真正上传到车端
    python3 pc/deploy.py --go --check      # 上传并在车端运行 deploy_check.sh
    python3 pc/deploy.py --go --only racecar_web.py,racecar_ui.html
"""
import argparse
import os
import shlex
import sys

PC_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(PC_DIR)
ANNO_DIR = os.path.join(ROOT, "map_anno")
CAR_DIR = os.path.join(ROOT, "car")
if ANNO_DIR not in sys.path:
    sys.path.insert(0, ANNO_DIR)
import car_ssh  # noqa: E402

SKIP_PRESETS = {"index.json", "state.json"}


def parse_only_args(only_list):
    out = []
    seen = set()
    for item in (only_list or []):
        for part in str(item).split(","):
            name = part.strip()
            if name and name not in seen:
                seen.add(name)
                out.append(name)
    return out


def collect_deploy_plan(src_dir=CAR_DIR, only=None):
    """收集部署清单：顶层文件 +（未传 --only 时）term_assets/ 与出厂 presets/。"""
    if not os.path.isdir(src_dir):
        raise FileNotFoundError("找不到目录: %s" % src_dir)

    only_names = parse_only_args(only)
    all_top = sorted(
        os.path.join(src_dir, name)
        for name in os.listdir(src_dir)
        if os.path.isfile(os.path.join(src_dir, name))
    )
    by_name = {os.path.basename(p): p for p in all_top}

    if only_names:
        missing = [n for n in only_names if n not in by_name]
        if missing:
            raise FileNotFoundError("car/ 顶层下没有这些文件: %s" % ", ".join(missing))
        files = [by_name[n] for n in only_names]
        assets = []
        presets = []
    else:
        files = all_top
        asset_dir = os.path.join(src_dir, "term_assets")
        assets = sorted(
            os.path.join(asset_dir, name)
            for name in os.listdir(asset_dir)
            if os.path.isfile(os.path.join(asset_dir, name))
        ) if os.path.isdir(asset_dir) else []
        preset_dir = os.path.join(src_dir, "presets")
        presets = sorted(
            os.path.join(preset_dir, name)
            for name in os.listdir(preset_dir)
            if name not in SKIP_PRESETS and os.path.isfile(os.path.join(preset_dir, name))
        ) if os.path.isdir(preset_dir) else []

    if not (files or assets or presets):
        raise ValueError("没有文件可传")

    total_bytes = sum(os.path.getsize(p) for p in (files + assets + presets))
    return {
        "files": files,
        "assets": assets,
        "presets": presets,
        "total_bytes": total_bytes,
    }


def _upload_batches(cfg, local_paths, remote_dir, batch_size=30, label="文件"):
    target = remote_dir.rstrip("/") + "/"
    for idx in range(0, len(local_paths), batch_size):
        chunk = local_paths[idx:idx + batch_size]
        rc, out = car_ssh.car_upload(cfg, chunk, target, timeout=180)
        if rc != 0:
            raise RuntimeError("%s传输失败（rc=%d）：%s" % (label, rc, out.strip()[-300:]))


def run_deploy(go=False, check=False, only=None, car_json=None, src_dir=CAR_DIR):
    cfg, err = car_ssh.load_car_cfg(car_json or car_ssh.DEFAULT_CAR_JSON)
    if not cfg:
        print(car_ssh.car_hint(err), file=sys.stderr)
        return 1

    try:
        plan = collect_deploy_plan(src_dir=src_dir, only=only)
    except (FileNotFoundError, ValueError) as exc:
        print("错误：%s" % exc, file=sys.stderr)
        return 1

    ws = car_ssh.car_remote_ws(cfg)
    port = car_ssh.car_port(cfg)
    total_kb = plan["total_bytes"] / 1024.0
    print("目标: %s@%s:%d %s/" % (cfg["user"], cfg["host"], port, ws))
    print("文件: %d 个 + term_assets %d 个 + presets %d 个，共 %.1f KB"
          % (len(plan["files"]), len(plan["assets"]), len(plan["presets"]), total_kb))
    for p in plan["files"]:
        print("  %-34s %9.1f KB" % (os.path.basename(p), os.path.getsize(p) / 1024.0))
    for p in plan["assets"]:
        print("  term_assets/%-22s %9.1f KB" % (os.path.basename(p), os.path.getsize(p) / 1024.0))
    for p in plan["presets"]:
        print("  presets/%-26s %9.1f KB" % (os.path.basename(p), os.path.getsize(p) / 1024.0))

    if not go:
        print("\n只是预览。确认后加 --go 真传：")
        print("  python3 pc/deploy.py --go")
        return 0

    info = car_ssh.resolve_transport(cfg)
    if not info["mode"]:
        print("错误：%s" % info["err"], file=sys.stderr)
        return 1
    print("传输方式: %s" % info["mode"])
    print("开始传输...")

    try:
        if plan["files"]:
            rc, out = car_ssh.car_exec(cfg, "mkdir -p %s" % shlex.quote(ws), timeout=30)
            if rc != 0:
                raise RuntimeError("远程建目录失败（rc=%d）：%s" % (rc, out.strip()[-200:]))
            _upload_batches(cfg, plan["files"], ws, label="顶层")
        if plan["assets"]:
            rdir = ws.rstrip("/") + "/term_assets"
            rc, out = car_ssh.car_exec(cfg, "mkdir -p %s" % shlex.quote(rdir), timeout=30)
            if rc != 0:
                raise RuntimeError("远程建 term_assets 目录失败：%s" % out.strip()[-200:])
            _upload_batches(cfg, plan["assets"], rdir, label="term_assets ")
        if plan["presets"]:
            rdir = ws.rstrip("/") + "/presets"
            rc, out = car_ssh.car_exec(cfg, "mkdir -p %s" % shlex.quote(rdir), timeout=30)
            if rc != 0:
                raise RuntimeError("远程建 presets 目录失败：%s" % out.strip()[-200:])
            _upload_batches(cfg, plan["presets"], rdir, label="presets ")
    except RuntimeError as exc:
        print("失败：%s" % exc, file=sys.stderr)
        return 1

    print("传输完成 ✅")

    if check:
        print("\n跑车上自检 deploy_check.sh ...")
        rc, out = car_ssh.car_exec(cfg, "cd %s && bash deploy_check.sh" % shlex.quote(ws), timeout=60)
        if out:
            print(out, end="" if out.endswith("\n") else "\n")
        if rc != 0:
            return rc if rc > 0 else 1
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description="把 car/ 部署到车端 ~/racecar/")
    ap.add_argument("--go", action="store_true", help="真正传输（默认仅预览）")
    ap.add_argument("--check", action="store_true", help="传完后运行车上 deploy_check.sh")
    ap.add_argument("--only", action="append", default=[], help="只传指定文件名（可逗号分隔或重复传）")
    ap.add_argument("--car-json", default=None, help="指定 car.json 路径")
    args = ap.parse_args(argv)
    return run_deploy(go=args.go, check=args.check, only=args.only, car_json=args.car_json)


if __name__ == "__main__":
    sys.exit(main())
