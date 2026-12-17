#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""car_ssh.py —— 跨平台车端 SSH / SCP / 隧道抽象层（纯标准库）。

设计原则：
  * macOS / Linux 优先使用系统自带 OpenSSH（ssh / scp / ssh-keyscan / ssh-keygen），
    不需要安装 PuTTY；若用户手动装了 plink/pscp 且设 transport="putty" 也可切换；
  * Windows 默认优先 PuTTY（plink / pscp），无 PuTTY 时自动回落到系统 OpenSSH；
  * macOS/Linux 上即使 car.json 保留着 Windows 模板里的 C:\\...\\plink.exe 路径，
    在 transport="auto" 下会自动忽略无效的 Windows 路径并切换 OpenSSH；
  * 密码通过临时 SSH_ASKPASS 脚本注入（绝不走命令行明文，也不传给 passphrase/yes-no）；
  * 若配置了 hostkey，会在执行前严格校对并写入独立 known_hosts（不污染 ~/.ssh/known_hosts），
    指纹不匹配时立即 fail closed。
"""
import contextlib
import json
import os
import re
import shutil
import stat
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CAR_JSON = os.path.join(HERE, "car.json")
DEFAULT_KNOWN_HOSTS = os.path.join(HERE, ".car_known_hosts")

DEFAULT_PUTTY_DIR = r"C:\Program Files\PuTTY"
_WIN_PATH_RE = re.compile(r"^[A-Za-z]:[\\/]")
_SHA256_RE = re.compile(r"SHA256:([A-Za-z0-9+/=]+)")
_MD5_RE = re.compile(r"(?:MD5:)?([0-9a-fA-F]{2}(?::[0-9a-fA-F]{2}){15})")


def _looks_like_win_path(value):
    s = str(value or "").strip()
    if not s:
        return False
    if _WIN_PATH_RE.match(s) or "\\" in s:
        return True
    if s.lower().endswith(".exe"):
        return True
    return False


def resolve_bin(configured, fallback_name, platform=None):
    """按目标平台解析可执行文件路径；POSIX 下自动忽略 Windows .exe / 盘符路径。"""
    plat = platform or sys.platform
    val = str(configured or "").strip()
    if val:
        if plat != "win32" and _looks_like_win_path(val) and not os.path.isfile(val):
            val = ""
    if val:
        exp = os.path.expanduser(val)
        if os.sep in exp or "/" in exp or _WIN_PATH_RE.match(exp):
            return exp if os.path.isfile(exp) else None
        hit = shutil.which(exp)
        if hit:
            return hit
        if plat == "win32" and not exp.lower().endswith(".exe"):
            hit = shutil.which(exp + ".exe")
            if hit:
                return hit
    if fallback_name:
        hit = shutil.which(fallback_name)
        if hit:
            return hit
        if plat == "win32" and fallback_name in ("plink", "pscp"):
            cand = os.path.join(DEFAULT_PUTTY_DIR, fallback_name + ".exe")
            if os.path.isfile(cand):
                return cand
    return None


def load_car_cfg(path=None):
    """读取并校验 car.json，返回 (cfg_or_None, err_str)。"""
    p = os.path.abspath(os.path.expanduser(path or DEFAULT_CAR_JSON))
    if not os.path.isfile(p):
        return None, "%s 不存在" % os.path.relpath(p, os.path.dirname(HERE))
    try:
        with open(p, "r", encoding="utf-8") as fh:
            cfg = json.load(fh)
    except (OSError, ValueError) as exc:
        return None, "car.json 解析失败：%s" % exc
    if not isinstance(cfg, dict):
        return None, "car.json 顶层必须是 JSON 对象"
    if not str(cfg.get("host") or "").strip():
        return None, "car.json 里 host 为空"
    if not str(cfg.get("user") or "").strip():
        return None, "car.json 里 user 为空"
    return cfg, ""


def car_port(cfg):
    try:
        port = int((cfg or {}).get("port") or 22)
    except (TypeError, ValueError):
        port = 22
    return port if 1 <= port <= 65535 else 22


def car_remote_ws(cfg):
    ws = str((cfg or {}).get("remote_ws") or "/home/bianbu/racecar").strip()
    if ws != "/":
        ws = ws.rstrip("/")
    return ws or "/home/bianbu/racecar"


def car_hint(err="", platform=None):
    plat = platform or sys.platform
    why = err or "car.json 不可用"
    if plat == "win32":
        return (
            "车端未配置：%s\n"
            "  1) copy map_anno\\car.example.json map_anno\\car.json\n"
            "  2) 若用 PuTTY，填好 plink / pscp 路径（Windows 10/11 无 PuTTY 也会尝试系统 ssh/scp）\n"
            "  3) python map_anno\\car_doctor.py 自检（双击 map_anno\\car_doctor.cmd 也行）"
            % why
        )
    return (
        "车端未配置：%s\n"
        "  1) cp map_anno/car.example.json map_anno/car.json\n"
        "  2) 确认 host / user / password（macOS/Linux 默认使用系统自带 ssh/scp，无需改 plink/pscp）\n"
        "  3) python3 map_anno/car_doctor.py 自检（或运行 ./map_anno/car_doctor.sh）"
        % why
    )


def _resolve_identity(cfg, plat):
    raw = str((cfg or {}).get("identity_file") or "").strip()
    if not raw:
        return None
    if plat != "win32" and _looks_like_win_path(raw) and not os.path.isfile(raw):
        return None
    return os.path.abspath(os.path.expanduser(raw))


def has_default_ssh_key():
    ssh_dir = os.path.expanduser("~/.ssh")
    if not os.path.isdir(ssh_dir):
        return None
    for name in ("id_ed25519", "id_ecdsa", "id_rsa"):
        cand = os.path.join(ssh_dir, name)
        if os.path.isfile(cand):
            return cand
    return None


def resolve_transport(cfg=None, platform=None):
    """返回选中的传输方案 {'mode', 'ssh', 'scp', 'keyscan', 'keygen', 'identity_file', 'err'}。"""
    plat = platform or sys.platform
    cfg = cfg or {}
    pref = str(cfg.get("transport") or "auto").strip().lower()
    if pref not in ("auto", "openssh", "putty"):
        return {
            "mode": None, "ssh": None, "scp": None,
            "keyscan": None, "keygen": None, "identity_file": None,
            "err": "car.json 里 transport=%r 无效（应为 auto / openssh / putty）" % pref,
        }

    ssh_bin = resolve_bin(cfg.get("ssh"), "ssh", plat)
    scp_bin = resolve_bin(cfg.get("scp"), "scp", plat)
    plink_bin = resolve_bin(cfg.get("plink"), "plink", plat)
    pscp_bin = resolve_bin(cfg.get("pscp"), "pscp", plat)
    keyscan_bin = resolve_bin(cfg.get("ssh_keyscan"), "ssh-keyscan", plat)
    keygen_bin = resolve_bin(cfg.get("ssh_keygen"), "ssh-keygen", plat)
    id_file = _resolve_identity(cfg, plat)

    openssh_ok = bool(ssh_bin and scp_bin)
    putty_ok = bool(plink_bin and pscp_bin)

    chosen = None
    if pref == "openssh":
        if openssh_ok:
            chosen = "openssh"
        else:
            err = "transport=openssh，但找不到系统 ssh/scp"
    elif pref == "putty":
        if putty_ok:
            chosen = "putty"
        else:
            err = "transport=putty，但找不到 plink/pscp"
    else:
        if plat == "win32":
            if putty_ok:
                chosen = "putty"
            elif openssh_ok:
                chosen = "openssh"
        else:
            if openssh_ok:
                chosen = "openssh"
            elif putty_ok:
                chosen = "putty"
        if not chosen:
            err = (
                "找不到可用的 SSH 工具（需要 ssh+scp 或 PuTTY plink+pscp）"
            )

    if chosen == "openssh":
        return {
            "mode": "openssh", "ssh": ssh_bin, "scp": scp_bin,
            "keyscan": keyscan_bin, "keygen": keygen_bin,
            "identity_file": id_file, "err": "",
        }
    if chosen == "putty":
        return {
            "mode": "putty", "ssh": plink_bin, "scp": pscp_bin,
            "keyscan": None, "keygen": None,
            "identity_file": id_file, "err": "",
        }
    return {
        "mode": None, "ssh": None, "scp": None,
        "keyscan": keyscan_bin, "keygen": keygen_bin,
        "identity_file": id_file, "err": err,
    }


def normalize_fingerprint(fp):
    """统一主机指纹格式：SHA256:xxxx（去末尾 '='）或 MD5:aa:bb:...（小写）。"""
    s = str(fp or "").strip()
    if not s:
        return ""
    m = _SHA256_RE.search(s)
    if m:
        return "SHA256:" + m.group(1).rstrip("=")
    m2 = _MD5_RE.search(s)
    if m2:
        return "MD5:" + m2.group(1).lower()
    return s


def _host_token(host, port):
    h = str(host).strip()
    return h if int(port) == 22 else "[%s]:%d" % (h, int(port))


def _line_hosts(line):
    s = line.strip()
    if not s or s.startswith("#"):
        return []
    parts = s.split()
    if len(parts) < 3:
        return []
    return [x.strip() for x in parts[0].split(",") if x.strip()]


def _line_fingerprint(line, keygen_bin, algo="sha256"):
    if not keygen_bin:
        return ""
    cmd = [keygen_bin, "-E", algo, "-lf", "-"]
    try:
        p = subprocess.run(cmd, input=line.strip() + "\n", capture_output=True,
                           text=True, encoding="utf-8", errors="replace", timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        return ""
    if p.returncode != 0:
        return ""
    return normalize_fingerprint(p.stdout)


def ensure_openssh_hostkey(cfg, info, known_hosts=None):
    """校验并缓存 OpenSSH 主机公钥指纹。

    返回 (ok, kh_path, err)：
      * 未配置 hostkey：直接返回 (True, kh_path, "")，调用方走 StrictHostKeyChecking=accept-new；
      * 配置了 hostkey：先查 kh_path 缓存；未命中再 ssh-keyscan 并按 SHA256/MD5 精确核对，
        不匹配时立即 fail closed，绝不覆盖接受假冒主机。
    """
    kh_raw = known_hosts or (cfg or {}).get("known_hosts") or DEFAULT_KNOWN_HOSTS
    kh_path = os.path.abspath(os.path.expanduser(kh_raw))
    parent = os.path.dirname(kh_path) or "."
    os.makedirs(parent, exist_ok=True)

    raw_want = str((cfg or {}).get("hostkey") or "").strip()
    if not raw_want:
        return True, kh_path, ""

    want = normalize_fingerprint(raw_want)
    algo = "md5" if want.startswith("MD5:") else "sha256"
    host = str(cfg["host"]).strip()
    port = car_port(cfg)
    tok = _host_token(host, port)
    match_tokens = {tok}
    if port == 22:
        match_tokens.add(host)

    keygen_bin = (info or {}).get("keygen") or resolve_bin(None, "ssh-keygen")
    keyscan_bin = (info or {}).get("keyscan") or resolve_bin(None, "ssh-keyscan")
    if not keygen_bin or not keyscan_bin:
        return False, None, "缺少 ssh-keygen / ssh-keyscan，无法校验 hostkey"

    existing_lines = []
    if os.path.isfile(kh_path):
        try:
            with open(kh_path, "r", encoding="utf-8", errors="replace") as fh:
                existing_lines = fh.readlines()
        except OSError:
            existing_lines = []
        for ln in existing_lines:
            hosts = set(_line_hosts(ln))
            if hosts & match_tokens:
                if _line_fingerprint(ln, keygen_bin, algo=algo) == want:
                    return True, kh_path, ""

    try:
        scan = subprocess.run(
            [keyscan_bin, "-T", "5", "-p", str(port), host],
            capture_output=True, text=True, encoding="utf-8",
            errors="replace", timeout=10)
    except subprocess.TimeoutExpired:
        return False, None, "ssh-keyscan 连接 %s:%d 超时" % (host, port)
    except OSError as exc:
        return False, None, "ssh-keyscan 启动失败：%s" % exc

    key_lines = [
        ln.strip() for ln in (scan.stdout or "").splitlines()
        if ln.strip() and not ln.strip().startswith("#")
    ]
    if not key_lines:
        detail = (scan.stderr or "").strip() or ("退出码 %d" % scan.returncode)
        return False, None, "无法获取 %s:%d 的主机公钥（%s）" % (host, port, detail[-200:])

    offered = []
    matched_line = None
    for ln in key_lines:
        fp = _line_fingerprint(ln, keygen_bin, algo=algo)
        if fp:
            offered.append(fp)
        if fp and fp == want and matched_line is None:
            parts = ln.split(None, 2)
            if len(parts) >= 3:
                matched_line = "%s %s %s\n" % (tok, parts[1], parts[2])
            else:
                matched_line = ln + "\n"

    if matched_line is None:
        return (
            False, None,
            "hostkey does not match：预期 %s，远端返回 [%s]"
            % (want, ", ".join(offered) if offered else "无有效指纹")
        )

    kept = [ln for ln in existing_lines if not (set(_line_hosts(ln)) & match_tokens)]
    kept.append(matched_line)
    tmp = "%s.tmp.%d" % (kh_path, os.getpid())
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as fh:
            fh.writelines(kept)
        if os.name == "posix":
            os.chmod(tmp, stat.S_IRUSR | stat.S_IWUSR)
        os.replace(tmp, kh_path)
    finally:
        if os.path.exists(tmp):
            try:
                os.remove(tmp)
            except OSError:
                pass
    return True, kh_path, ""


def create_askpass_dir(password):
    """创建隔离的临时 SSH_ASKPASS 目录与 env，返回 (env, tmpdir)。调用方负责删除 tmpdir。"""
    env = os.environ.copy()
    pw = str(password or "")
    if not pw:
        return env, None

    tmpdir = tempfile.mkdtemp(prefix="racecar_ssh_")
    if os.name == "posix":
        os.chmod(tmpdir, 0o700)

    pwfile = os.path.join(tmpdir, "pw")
    fd = os.open(pwfile, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(pw + "\n")

    if os.name == "nt":
        script = os.path.join(tmpdir, "askpass.cmd")
        with open(script, "w", encoding="utf-8", newline="\r\n") as fh:
            fh.write(
                "@echo off\r\n"
                "echo %~1 | findstr /i \"passphrase yes/no continue\" >nul && exit /b 1\r\n"
                "type \"%RACECAR_SSH_PWFILE%\"\r\n"
            )
    else:
        script = os.path.join(tmpdir, "askpass.sh")
        sfd = os.open(script, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o700)
        with os.fdopen(sfd, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(
                "#!/bin/sh\n"
                "case \"$1\" in\n"
                "  *passphrase*|*Passphrase*|*continue\\ connecting*|*yes/no*) exit 1 ;;\n"
                "  *) /bin/cat \"$RACECAR_SSH_PWFILE\" ;;\n"
                "esac\n"
            )
        os.chmod(script, 0o700)

    env["SSH_ASKPASS"] = script
    env["SSH_ASKPASS_REQUIRE"] = "force"
    env.setdefault("DISPLAY", "racecar:0")
    env["RACECAR_SSH_PWFILE"] = pwfile
    return env, tmpdir


@contextlib.contextmanager
def askpass_context(password):
    env, tmpdir = create_askpass_dir(password)
    try:
        yield env
    finally:
        if tmpdir:
            shutil.rmtree(tmpdir, ignore_errors=True)


def _openssh_common_opts(cfg, info, kh_path):
    strict = "yes" if str((cfg or {}).get("hostkey") or "").strip() else "accept-new"
    opts = [
        "-o", "ConnectTimeout=10",
        "-o", "ServerAliveInterval=15",
        "-o", "ServerAliveCountMax=3",
        "-o", "UserKnownHostsFile=%s" % kh_path,
        "-o", "StrictHostKeyChecking=%s" % strict,
    ]
    if str((cfg or {}).get("password") or ""):
        opts += [
            "-o", "BatchMode=no",
            "-o", "PubkeyAuthentication=yes",
            "-o", "PasswordAuthentication=yes",
            "-o", "KbdInteractiveAuthentication=yes",
            "-o", "NumberOfPasswordPrompts=1",
        ]
    else:
        opts += ["-o", "BatchMode=yes"]
    if (info or {}).get("identity_file"):
        opts += ["-i", info["identity_file"]]
    return opts


def _run_proc(cmd, timeout=40, env=None, detach_tty=False):
    kw = {
        "capture_output": True,
        "text": True,
        "timeout": timeout,
        "encoding": "utf-8",
        "errors": "replace",
    }
    if env is not None:
        kw["env"] = env
    if detach_tty:
        kw["stdin"] = subprocess.DEVNULL
        if os.name == "posix":
            kw["start_new_session"] = True
    try:
        p = subprocess.run(cmd, **kw)
        return p.returncode, (p.stdout or "") + (p.stderr or "")
    except subprocess.TimeoutExpired:
        return -1, "超时（%ss）" % timeout
    except OSError as exc:
        return -2, "启动失败: %s" % exc


def is_hostkey_mismatch(out):
    low = str(out or "").lower()
    return (
        "does not match" in low
        or ("host key" in low and ("match" in low or "changed" in low or "verification failed" in low))
        or "offending " in low
    )


def is_auth_failure(out):
    low = str(out or "").lower()
    return (
        "access denied" in low
        or "wrong password" in low
        or "permission denied" in low
        or "authentication failed" in low
    )


def car_exec(cfg, remote_cmd, timeout=40, platform=None, known_hosts=None):
    """在车端执行单行 shell 命令，返回 (rc, combined_output)。"""
    info = resolve_transport(cfg, platform=platform)
    if not info["mode"]:
        return -2, info["err"]

    host = str(cfg["host"]).strip()
    user = str(cfg["user"]).strip()
    port = car_port(cfg)
    pw = str(cfg.get("password") or "")
    target = "%s@%s" % (user, host)

    if info["mode"] == "putty":
        key = str(cfg.get("hostkey") or "").strip()
        cmd = [info["ssh"], "-ssh", "-batch", "-P", str(port)]
        if pw:
            cmd += ["-pw", pw]
        if key:
            cmd += ["-hostkey", key]
        cmd += [target, remote_cmd]
        return _run_proc(cmd, timeout=timeout)

    ok_hk, kh_path, hk_err = ensure_openssh_hostkey(cfg, info, known_hosts=known_hosts)
    if not ok_hk:
        return -3, hk_err
    opts = _openssh_common_opts(cfg, info, kh_path)
    cmd = [info["ssh"], "-p", str(port), *opts, target, remote_cmd]
    with askpass_context(pw) as env:
        return _run_proc(cmd, timeout=timeout, env=env, detach_tty=True)


def _needs_scp_legacy_fallback(rc, out):
    if rc == 0:
        return False
    low = str(out or "").lower()
    return (
        "subsystem request failed" in low
        or "sftp-server" in low
        or "protocol error" in low
        or "sftp connection" in low
    )


def car_upload(cfg, local_paths, remote_path, timeout=120, platform=None, known_hosts=None):
    """上传一个或多个本地文件到车端 remote_path，返回 (rc, output)。"""
    if isinstance(local_paths, (str, bytes, os.PathLike)):
        paths = [os.fspath(local_paths)]
    else:
        paths = [os.fspath(p) for p in local_paths]
    if not paths:
        return -2, "没有待上传文件"

    info = resolve_transport(cfg, platform=platform)
    if not info["mode"]:
        return -2, info["err"]

    host = str(cfg["host"]).strip()
    user = str(cfg["user"]).strip()
    port = car_port(cfg)
    pw = str(cfg.get("password") or "")
    target = "%s@%s:%s" % (user, host, remote_path)

    if info["mode"] == "putty":
        key = str(cfg.get("hostkey") or "").strip()
        cmd = [info["scp"], "-batch", "-P", str(port)]
        if pw:
            cmd += ["-pw", pw]
        if key:
            cmd += ["-hostkey", key]
        cmd += [*paths, target]
        return _run_proc(cmd, timeout=timeout)

    ok_hk, kh_path, hk_err = ensure_openssh_hostkey(cfg, info, known_hosts=known_hosts)
    if not ok_hk:
        return -3, hk_err
    opts = _openssh_common_opts(cfg, info, kh_path)
    cmd = [info["scp"], "-P", str(port), *opts, *paths, target]
    with askpass_context(pw) as env:
        rc, out = _run_proc(cmd, timeout=timeout, env=env, detach_tty=True)
        if _needs_scp_legacy_fallback(rc, out):
            cmd_legacy = [info["scp"], "-O", "-P", str(port), *opts, *paths, target]
            rc2, out2 = _run_proc(cmd_legacy, timeout=timeout, env=env, detach_tty=True)
            return rc2, out2
        return rc, out


def car_download(cfg, remote_path, local_path, timeout=120, platform=None, known_hosts=None):
    """从车端下载单个文件到本地 local_path，返回 (rc, output)。"""
    info = resolve_transport(cfg, platform=platform)
    if not info["mode"]:
        return -2, info["err"]

    host = str(cfg["host"]).strip()
    user = str(cfg["user"]).strip()
    port = car_port(cfg)
    pw = str(cfg.get("password") or "")
    src = "%s@%s:%s" % (user, host, remote_path)

    if info["mode"] == "putty":
        key = str(cfg.get("hostkey") or "").strip()
        cmd = [info["scp"], "-batch", "-P", str(port)]
        if pw:
            cmd += ["-pw", pw]
        if key:
            cmd += ["-hostkey", key]
        cmd += [src, os.fspath(local_path)]
        return _run_proc(cmd, timeout=timeout)

    ok_hk, kh_path, hk_err = ensure_openssh_hostkey(cfg, info, known_hosts=known_hosts)
    if not ok_hk:
        return -3, hk_err
    opts = _openssh_common_opts(cfg, info, kh_path)
    cmd = [info["scp"], "-P", str(port), *opts, src, os.fspath(local_path)]
    with askpass_context(pw) as env:
        rc, out = _run_proc(cmd, timeout=timeout, env=env, detach_tty=True)
        if _needs_scp_legacy_fallback(rc, out):
            cmd_legacy = [info["scp"], "-O", "-P", str(port), *opts, src, os.fspath(local_path)]
            rc2, out2 = _run_proc(cmd_legacy, timeout=timeout, env=env, detach_tty=True)
            return rc2, out2
        return rc, out


def build_tunnel_command(cfg, listen_host, local_port, remote_port=None, platform=None, known_hosts=None):
    """构建非交互 -L 端口转发命令与运行环境：返回 (cmd, env, cleanup_dir, err)。"""
    info = resolve_transport(cfg, platform=platform)
    if not info["mode"]:
        return None, None, None, info["err"]

    rport = int(remote_port or local_port)
    host = str(cfg["host"]).strip()
    user = str(cfg["user"]).strip()
    port = car_port(cfg)
    pw = str(cfg.get("password") or "")
    target = "%s@%s" % (user, host)
    spec = "%s:%d:127.0.0.1:%d" % (listen_host, int(local_port), rport)

    if info["mode"] == "putty":
        key = str(cfg.get("hostkey") or "").strip()
        cmd = [info["ssh"], "-ssh", "-batch", "-P", str(port)]
        if pw:
            cmd += ["-pw", pw]
        if key:
            cmd += ["-hostkey", key]
        cmd += ["-L", spec, "-N", target]
        return cmd, None, None, ""

    ok_hk, kh_path, hk_err = ensure_openssh_hostkey(cfg, info, known_hosts=known_hosts)
    if not ok_hk:
        return None, None, None, hk_err
    opts = _openssh_common_opts(cfg, info, kh_path)
    cmd = [info["ssh"], "-p", str(port), "-o", "ExitOnForwardFailure=yes", *opts, "-L", spec, "-N", target]
    env, cleanup_dir = create_askpass_dir(pw)
    return cmd, env, cleanup_dir, ""
