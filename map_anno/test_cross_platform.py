#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""macOS / Linux / Windows 跨平台主机控制工具链回归测试（纯标准库）。"""
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "map_anno"))
sys.path.insert(0, os.path.join(ROOT, "pc"))

import car_ssh   # noqa: E402
import deploy    # noqa: E402
import net_util  # noqa: E402
import serve     # noqa: E402

PASS = 0
FAIL = 0


def ok(cond, msg):
    global PASS, FAIL
    if cond:
        PASS += 1
    else:
        FAIL += 1
        print("  FAIL:", msg)


def _free_tcp_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


# ---------------------------------------------------------------------------
# 1. car_ssh：跨平台传输解析与路径兼容
# ---------------------------------------------------------------------------
def test_car_ssh_transport_resolution():
    print("\n[1] car_ssh 跨平台传输与路径解析")
    win_cfg = {
        "host": "10.42.0.241",
        "port": 22,
        "user": "bianbu",
        "password": "bianbu",
        "plink": r"C:\Program Files\PuTTY\plink.exe",
        "pscp": r"C:\Program Files\PuTTY\pscp.exe",
        "transport": "auto",
    }

    orig_which = shutil.which
    orig_isfile = os.path.isfile
    try:
        shutil.which = lambda name: ("/usr/bin/" + name) if name in ("ssh", "scp", "ssh-keyscan", "ssh-keygen") else None
        for plat in ("darwin", "linux"):
            info = car_ssh.resolve_transport(win_cfg, platform=plat)
            ok(info["mode"] == "openssh", f"{plat}: 自动选择 OpenSSH (got {info})")
            ok(info["ssh"] == "/usr/bin/ssh" and info["scp"] == "/usr/bin/scp",
               f"{plat}: 忽略 Windows .exe 路径并选用系统 ssh/scp")

        # Windows 无 PuTTY 时回落 OpenSSH；有 PuTTY 时优先 PuTTY
        shutil.which = lambda name: ("C:\\Windows\\System32\\OpenSSH\\" + name + ".exe") if name in ("ssh", "scp") else None
        os.path.isfile = lambda p: False
        info_w_ssh = car_ssh.resolve_transport(win_cfg, platform="win32")
        ok(info_w_ssh["mode"] == "openssh", f"win32 无 PuTTY 时回落 OpenSSH (got {info_w_ssh})")

        os.path.isfile = lambda p: "PuTTY" in str(p)
        info_w_putty = car_ssh.resolve_transport(win_cfg, platform="win32")
        ok(info_w_putty["mode"] == "putty", f"win32 有 PuTTY 时优先 PuTTY (got {info_w_putty})")

        bad = car_ssh.resolve_transport({"transport": "invalid"}, platform="darwin")
        ok(bad["mode"] is None and "无效" in bad["err"], "非法 transport 值应被拒绝")
    finally:
        shutil.which = orig_which
        os.path.isfile = orig_isfile


# ---------------------------------------------------------------------------
# 2. car_ssh：hostkey 指纹归一化、缓存命中与错配 fail closed
# ---------------------------------------------------------------------------
def test_car_ssh_hostkey_pinning():
    print("\n[2] car_ssh hostkey 校验与 fail-closed")
    if not shutil.which("ssh-keygen"):
        print("  SKIP: 缺少 ssh-keygen")
        return

    tmp = tempfile.mkdtemp(prefix="test_hk_")
    orig_run = subprocess.run
    try:
        kp = os.path.join(tmp, "host_ed25519")
        orig_run(["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-f", kp], check=True)
        pub = open(kp + ".pub", "r", encoding="utf-8").read().strip()
        lf = orig_run(["ssh-keygen", "-lf", kp + ".pub"], capture_output=True, text=True, check=True)
        fp = car_ssh.normalize_fingerprint(lf.stdout)
        ok(fp.startswith("SHA256:") and len(fp) > 15, f"指纹提取正常 ({fp})")
        ok(car_ssh.normalize_fingerprint(fp + "==") == fp, "去掉末尾填充 '=' 后指纹一致")

        kh = os.path.join(tmp, "known_hosts")
        cfg = {"host": "10.42.0.241", "port": 2224, "user": "bianbu", "hostkey": fp + "="}
        info = {"mode": "openssh", "keygen": shutil.which("ssh-keygen"), "keyscan": "/usr/bin/ssh-keyscan"}

        scan_calls = []

        def fake_run(cmd, *a, **kw):
            if cmd and os.path.basename(cmd[0]) == "ssh-keyscan":
                scan_calls.append(list(cmd))
                parts = pub.split()
                line = "[10.42.0.241]:2224 %s %s\n" % (parts[0], parts[1])
                return subprocess.CompletedProcess(cmd, 0, stdout=line, stderr="")
            return orig_run(cmd, *a, **kw)

        subprocess.run = fake_run
        ok1, path1, err1 = car_ssh.ensure_openssh_hostkey(cfg, info, known_hosts=kh)
        ok(ok1 and path1 == kh and err1 == "", f"首次扫描并核对指纹通过: {err1}")
        ok(len(scan_calls) == 1, "首次校验调用一次 ssh-keyscan")
        if os.name == "posix":
            ok((os.stat(kh).st_mode & 0o777) == 0o600, "known_hosts 文件权限为 0600")

        # 命中缓存不再调用 ssh-keyscan
        ok2, _p2, _e2 = car_ssh.ensure_openssh_hostkey(cfg, info, known_hosts=kh)
        ok(ok2 and len(scan_calls) == 1, "二次校验命中缓存，不重复 keyscan")

        # 指纹不匹配必须 fail closed
        bad_cfg = dict(cfg, hostkey="SHA256:AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA")
        ok_bad, _pb, err_bad = car_ssh.ensure_openssh_hostkey(bad_cfg, info, known_hosts=kh)
        ok((not ok_bad) and car_ssh.is_hostkey_mismatch(err_bad),
           f"hostkey 不匹配必须 fail closed (err={err_bad})")
        # 并且原有缓存行不应被假指纹覆盖
        ok(open(kh, "r", encoding="utf-8").read().strip().endswith(pub.split()[1]),
           "fail-closed 后原 known_hosts 不被污染")
    finally:
        subprocess.run = orig_run
        shutil.rmtree(tmp, ignore_errors=True)


# ---------------------------------------------------------------------------
# 3. car_ssh：SSH_ASKPASS 隔离、scp -O 回落与 serve 委托
# ---------------------------------------------------------------------------
def test_car_ssh_askpass_and_scp_fallback():
    print("\n[3] car_ssh ASKPASS 安全边界、scp -O 回落与 serve 委托")
    pw = "b!anbu$2026`"
    leaked_dir = None
    with car_ssh.askpass_context(pw) as env:
        ask = env["SSH_ASKPASS"]
        leaked_dir = os.path.dirname(ask)
        ok(env.get("SSH_ASKPASS_REQUIRE") == "force", "启用 SSH_ASKPASS_REQUIRE=force")
        if os.name == "posix":
            ok((os.stat(leaked_dir).st_mode & 0o777) == 0o700, "askpass 目录权限 0700")
            r_pw = subprocess.run([ask, "bianbu@10.42.0.241's password:"], env=env, capture_output=True, text=True)
            ok(r_pw.returncode == 0 and r_pw.stdout == pw + "\n", "密码提示准确输出含特殊字符的密码")
            r_pp = subprocess.run([ask, "Enter passphrase for key '/Users/u/.ssh/id_ed25519':"], env=env, capture_output=True, text=True)
            ok(r_pp.returncode != 0 and r_pp.stdout == "", "passphrase 提示必须拒绝输出密码")
            r_yn = subprocess.run([ask, "Are you sure you want to continue connecting (yes/no)?"], env=env, capture_output=True, text=True)
            ok(r_yn.returncode != 0 and r_yn.stdout == "", "yes/no 确认提示必须拒绝输出密码")

    ok(leaked_dir is not None and not os.path.exists(leaked_dir), "退出 context 后彻底销毁 askpass 临时目录")

    # Mock _run_proc 验证 ssh -p / scp -P / scp -O 回落与 serve.py 委托
    orig_run_proc = car_ssh._run_proc
    orig_ensure_hk = car_ssh.ensure_openssh_hostkey
    orig_which = shutil.which
    calls = []
    try:
        shutil.which = lambda name: ("/usr/bin/" + name) if name in ("ssh", "scp", "ssh-keyscan", "ssh-keygen") else None
        car_ssh.ensure_openssh_hostkey = lambda cfg, info, known_hosts=None: (True, "/tmp/kh_test", "")

        def mock_run(cmd, timeout=40, env=None, detach_tty=False):
            calls.append(list(cmd))
            if os.path.basename(cmd[0]) == "scp" and "-O" not in cmd:
                return 1, "ssh: subsystem request failed on channel 0\nscp: Connection closed"
            return 0, "OK"

        car_ssh._run_proc = mock_run
        cfg = {"host": "10.42.0.241", "port": 2224, "user": "bianbu", "password": "pw", "hostkey": "SHA256:abc"}

        rc, out = serve.car_plink(cfg, "echo ANNO_OK")
        ok(rc == 0 and out == "OK" and os.path.basename(calls[0][0]) == "ssh" and "-p" in calls[0] and "2224" in calls[0],
           f"serve.car_plink 在 OpenSSH 下传 -p 2224 (got {calls[0] if calls else None})")

        rc2, out2 = serve.car_pscp(cfg, "/tmp/a.pgm", "/home/bianbu/a.pgm")
        ok(rc2 == 0 and out2 == "OK" and len(calls) == 3, "无 sftp-server 时 scp 自动回落 -O")
        ok(os.path.basename(calls[1][0]) == "scp" and "-P" in calls[1] and "-O" not in calls[1], "首次尝试不带 -O 且用 -P")
        ok(os.path.basename(calls[2][0]) == "scp" and calls[2][1] == "-O", "第二次重试带 -O")

        rc3, out3 = serve.car_pscp_down(cfg, "/home/bianbu/b.pgm", "/tmp/b.pgm")
        ok(rc3 == 0 and out3 == "OK" and calls[4][1] == "-O", "car_pscp_down 同样支持 -O 回落")
    finally:
        car_ssh._run_proc = orig_run_proc
        car_ssh.ensure_openssh_hostkey = orig_ensure_hk
        shutil.which = orig_which


# ---------------------------------------------------------------------------
# 4. car_doctor.py 离线跨平台自检
# ---------------------------------------------------------------------------
def test_car_doctor_offline():
    print("\n[4] car_doctor.py --offline 跨平台校验")
    tmp = tempfile.mkdtemp(prefix="test_doc_")
    try:
        doc_p = os.path.join(ROOT, "map_anno", "car_doctor.py")
        ex = json.load(open(os.path.join(ROOT, "map_anno", "car.example.json"), "r", encoding="utf-8"))
        ok(ex.get("password") == "", "连接模板不携带密码")
        cfg_p = os.path.join(tmp, "car.json")
        with open(cfg_p, "w", encoding="utf-8") as fh:
            json.dump(dict(ex, password="offline-test-only"), fh)

        p1 = subprocess.run([sys.executable, doc_p, "--offline", "--car-json", cfg_p],
                            capture_output=True, text=True, encoding="utf-8", errors="replace")
        ok(p1.returncode == 0 and "OpenSSH" in p1.stdout,
           f"模板填入模拟密码后应通过 car_doctor --offline:\n{p1.stdout}\n{p1.stderr}")

        # 留空 password + 指定真实存在的 identity_file 也应通过（WARN 而非 FAIL）
        key_p = os.path.join(tmp, "id_fake")
        open(key_p, "w", encoding="utf-8").write("KEY")
        ex2 = dict(ex, password="", identity_file=key_p)
        cfg_p2 = os.path.join(tmp, "car_key.json")
        with open(cfg_p2, "w", encoding="utf-8") as fh:
            json.dump(ex2, fh)
        p2 = subprocess.run([sys.executable, doc_p, "--offline", "--car-json", cfg_p2],
                            capture_output=True, text=True, encoding="utf-8", errors="replace")
        ok(p2.returncode == 0 and "SSH 密钥认证" in p2.stdout,
           f"identity_file 存在且密码为空应通过自检:\n{p2.stdout}")

        # 既无密码也无不存在的 identity_file 必须失败
        ex3 = dict(ex, password="", identity_file=os.path.join(tmp, "missing_key"))
        cfg_p3 = os.path.join(tmp, "car_bad.json")
        with open(cfg_p3, "w", encoding="utf-8") as fh:
            json.dump(ex3, fh)
        p3 = subprocess.run([sys.executable, doc_p, "--offline", "--car-json", cfg_p3],
                            capture_output=True, text=True, encoding="utf-8", errors="replace")
        ok(p3.returncode != 0, "缺认证且私钥不存在时 car_doctor 必须返回非 0")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


# ---------------------------------------------------------------------------
# 5. pc/deploy.py 清单、--only 与 --go --check 流程
# ---------------------------------------------------------------------------
def test_pc_deploy():
    print("\n[5] pc/deploy.py 跨平台部署清单与流程")
    tmp = tempfile.mkdtemp(prefix="test_dep_")
    orig_exec = car_ssh.car_exec
    orig_upload = car_ssh.car_upload
    orig_res = car_ssh.resolve_transport
    try:
        src = os.path.join(tmp, "car")
        os.makedirs(os.path.join(src, "term_assets"), exist_ok=True)
        os.makedirs(os.path.join(src, "presets", "backups"), exist_ok=True)
        for name in ("racecar_web.py", "racecar_ui.html", "motion_math.py"):
            open(os.path.join(src, name), "w", encoding="utf-8").write("x")
        open(os.path.join(src, "term_assets", "xterm.js"), "w", encoding="utf-8").write("js")
        for pname in ("factory_nav.yaml", "index.json", "state.json"):
            open(os.path.join(src, "presets", pname), "w", encoding="utf-8").write("p")
        open(os.path.join(src, "presets", "backups", "old.yaml"), "w", encoding="utf-8").write("bak")

        plan = deploy.collect_deploy_plan(src_dir=src)
        top_names = [os.path.basename(p) for p in plan["files"]]
        preset_names = [os.path.basename(p) for p in plan["presets"]]
        ok(top_names == ["motion_math.py", "racecar_ui.html", "racecar_web.py"], f"顶层文件列表: {top_names}")
        ok(len(plan["assets"]) == 1 and os.path.basename(plan["assets"][0]) == "xterm.js", "包含 term_assets")
        ok(preset_names == ["factory_nav.yaml"], f"presets 跳过运行时文件与 backups (got {preset_names})")

        plan_only = deploy.collect_deploy_plan(src_dir=src, only=["racecar_web.py,racecar_ui.html"])
        ok([os.path.basename(p) for p in plan_only["files"]] == ["racecar_web.py", "racecar_ui.html"]
           and plan_only["assets"] == [] and plan_only["presets"] == [],
           "--only 仅选指定顶层文件")

        car_cfg_p = os.path.join(tmp, "car.json")
        json.dump({"host": "10.42.0.241", "user": "bianbu", "password": "pw", "remote_ws": "/home/bianbu/rc"},
                  open(car_cfg_p, "w", encoding="utf-8"))

        exec_calls = []
        up_calls = []
        car_ssh.resolve_transport = lambda cfg, platform=None: {"mode": "openssh", "err": ""}
        car_ssh.car_exec = lambda cfg, cmd, timeout=40: (exec_calls.append(cmd) or (0, "DEPLOY_OK"))
        car_ssh.car_upload = lambda cfg, paths, remote, timeout=180: (up_calls.append((paths, remote)) or (0, "OK"))

        rc_dry = deploy.run_deploy(go=False, check=False, car_json=car_cfg_p, src_dir=src)
        ok(rc_dry == 0 and len(exec_calls) == 0 and len(up_calls) == 0, "默认预览模式零远端操作")

        rc_go = deploy.run_deploy(go=True, check=True, car_json=car_cfg_p, src_dir=src)
        ok(rc_go == 0 and len(up_calls) == 3, f"--go 上传顶层+term_assets+presets 三批 (got {len(up_calls)})")
        ok(any("deploy_check.sh" in c for c in exec_calls), "--check 执行 deploy_check.sh")
    finally:
        car_ssh.car_exec = orig_exec
        car_ssh.car_upload = orig_upload
        car_ssh.resolve_transport = orig_res
        shutil.rmtree(tmp, ignore_errors=True)


# ---------------------------------------------------------------------------
# 6. pc/net_util 与 pc/forward.py 端到端端口中继生命周期
# ---------------------------------------------------------------------------
class _MockCarHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *a):
        pass

    def do_GET(self):
        body = json.dumps({"ok": True, "mock": "car_web"}).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


def test_net_util_and_forward_e2e():
    print("\n[6] pc/net_util 与 pc/forward.py 端到端启动/转发/状态/停止")
    brds = net_util.broadcast_targets()
    ok(len(brds) >= 1 and brds[0] == "255.255.255.255", f"broadcast_targets 首项为全局广播: {brds}")
    for ip in net_util.lan_ipv4_addrs():
        ok(not ip.startswith("127.") and not ip.startswith("169.254."), f"合法 LAN IP: {ip}")

    # 验证 SO_REUSEPORT 允许双 UDP socket 共享发现端口（macOS/Linux 核心兼容点）
    s1 = net_util.bind_udp_discovery(0)
    uport = s1.getsockname()[1]
    s2 = None
    try:
        s2 = net_util.bind_udp_discovery(uport)
        ok(s2 is not None, f"SO_REUSEPORT 允许两路并发绑定同一 UDP 端口 {uport}")
    finally:
        s1.close()
        if s2 is not None:
            s2.close()

    mock_srv = ThreadingHTTPServer(("127.0.0.1", 0), _MockCarHandler)
    mock_port = mock_srv.server_address[1]
    threading.Thread(target=mock_srv.serve_forever, daemon=True).start()
    fwd_port = _free_tcp_port()
    fwd_py = os.path.join(ROOT, "pc", "forward.py")
    try:
        p_start = subprocess.run(
            [sys.executable, fwd_py, "start",
             "--mode", "relay", "--listen", "127.0.0.1",
             "--car-ip", "127.0.0.1", "--car-port", str(mock_port),
             "--port", str(fwd_port)],
            capture_output=True, text=True, timeout=15,
        )
        ok(p_start.returncode == 0 and "HTTP 200" in p_start.stdout,
           f"forward start 成功并完成 HTTP 200 自检:\n{p_start.stdout}\n{p_start.stderr}")

        with urllib.request.urlopen(f"http://127.0.0.1:{fwd_port}/api/status", timeout=5) as r:
            proxied = json.loads(r.read().decode("utf-8"))
        ok(proxied.get("ok") is True and proxied.get("mock") == "car_web", f"中继返回真实 mock 响应: {proxied}")

        p_stat = subprocess.run([sys.executable, fwd_py, "status", "--port", str(fwd_port)],
                                capture_output=True, text=True, timeout=5)
        ok(p_stat.returncode == 0 and "listening=True" in p_stat.stdout, f"forward status 在线: {p_stat.stdout}")

        p_stop = subprocess.run([sys.executable, fwd_py, "stop", "--port", str(fwd_port)],
                                capture_output=True, text=True, timeout=10)
        ok(p_stop.returncode == 0 and not net_util.tcp_port_open("127.0.0.1", fwd_port),
           f"forward stop 释放端口 {fwd_port}:\n{p_stop.stdout}")
    finally:
        subprocess.run([sys.executable, fwd_py, "stop", "--port", str(fwd_port)],
                       capture_output=True, timeout=5)
        for ext in ("pid", "log"):
            fp = os.path.join(ROOT, "pc", f"forward_{fwd_port}.{ext}")
            if os.path.exists(fp):
                os.remove(fp)
        mock_srv.shutdown()
        mock_srv.server_close()


def main():
    test_car_ssh_transport_resolution()
    test_car_ssh_hostkey_pinning()
    test_car_ssh_askpass_and_scp_fallback()
    test_car_doctor_offline()
    test_pc_deploy()
    test_net_util_and_forward_e2e()
    print(f"\n结果：{PASS} 通过，{FAIL} 失败")
    sys.exit(0 if FAIL == 0 else 1)


if __name__ == "__main__":
    main()
