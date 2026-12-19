"""Local-console LAN transfers. Only the read-only peer protocol listens on LAN."""
import hashlib
import http.client
import ipaddress
import json
import os
import queue
import re
import secrets
import socket
import stat
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path, PureWindowsPath

import net_util


PORT = 8091
PROBE = b'Racecar-transfer/1'
QUIET = 3
BLOCK = 1024 * 1024


def require(condition, message):
    if not condition:
        raise ValueError(message)


def worker(target):
    thread = threading.Thread(target=target, daemon=True)
    thread.start()
    return thread


def address(host):
    ip = ipaddress.IPv4Address(host)
    require((ip.is_private or ip.is_link_local) and not ip.is_unspecified
            and not ip.is_multicast and not ip.is_reserved, '请使用局域网 IPv4 地址')
    return str(ip)


def component(name):
    require(isinstance(name, str) and name and name not in ('.', '..')
            and not re.search(r'[\\/:\x00-\x1f]', name), '无效文件名')
    if os.name == 'nt':
        require(not name.endswith((' ', '.')) and not re.search(r'[<>"|?*]', name)
                and not (os.path.isreserved(name) if hasattr(os.path, 'isreserved')
                         else PureWindowsPath(name).is_reserved()), 'Windows 不支持文件名：' + name)
    return name


def child(root, relative):
    path = root
    for part in relative.split('/'):
        path = path / component(part)
        require(not path.is_symlink() and not getattr(os.path, 'isjunction', lambda p: False)(path),
                '不能访问链接')
    require(path.resolve() == path, '路径发生变化')
    return path


def snapshot(root, name, mode):
    """A selection is one top-level file or one complete recording tree."""
    path = child(root, component(name))
    entries = []
    pending = False
    ros = False
    latest = 0
    size = 0

    def visit(p):
        nonlocal pending, ros, latest, size
        info = p.lstat()
        if stat.S_ISLNK(info.st_mode) or getattr(info, 'st_file_attributes', 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT:
            return
        directory = stat.S_ISDIR(info.st_mode)
        if not directory and not stat.S_ISREG(info.st_mode):
            return
        latest = max(latest, info.st_mtime)
        n = 0 if directory else info.st_size
        size += n
        entries.append(dict(path=p.relative_to(root).as_posix(), size=n, dir=directory,
                            stamp=str(info.st_mtime_ns), inode=str(info.st_ino)))
        if directory:
            for item in sorted(p.iterdir()):
                visit(item)
        else:
            if p.name == 'metadata.yaml' and n:
                ros = True
            if p.suffix in ('.db3', '.mcap') and (p != path or mode == 'ros'):
                meta = p.parent / 'metadata.yaml'
                if not meta.is_file() or meta.is_symlink() or not meta.stat().st_size:
                    pending = True
            if p.name.endswith(('.part', '.tmp', '.active', '.partial', '-wal', '-journal')):
                pending = True

    visit(path)
    require(entries, '没有可传输的文件')
    version = hashlib.sha256(json.dumps(entries).encode()).hexdigest()
    return dict(name=name, size=size, mtime=latest, dir=entries[0]['dir'], version=version,
                ready=not pending and (mode != 'ros' or ros) and time.time() - latest >= QUIET,
                entries=entries)


def catalog(share):
    root = Path(share['path'])
    result = dict(id=share['id'], name=share['name'], mode=share['mode'], items=[], error='')
    try:
        require(root.resolve() == root, '共享目录已改变')
        for p in root.iterdir():
            if p.name.startswith('.') or p.is_symlink() or not (p.is_file() or p.is_dir()):
                continue
            try:
                item = snapshot(root, p.name, share['mode'])
            except (FileNotFoundError, ValueError):
                continue
            del item['entries']
            result['items'].append(item)
        result['items'].sort(key=lambda i: i['mtime'], reverse=True)
    except (OSError, ValueError):
        result['error'] = '共享目录不可用，请检查路径和读取权限'
    return result


@contextmanager
def request(peer, method, payload, timeout=10):
    # Direct HTTP: never forward the pairing code or file contents to a system proxy.
    conn = http.client.HTTPConnection(address(peer['host']), peer['port'], timeout=timeout)
    try:
        conn.request('POST', '/' + method, json.dumps(payload).encode(),
                     {'Authorization': 'Bearer ' + peer.get('token', ''),
                      'Content-Type': 'application/json'})
        response = conn.getresponse()
        if response.status != 200:
            raise ValueError(json.loads(response.read(4096))['msg'])
        yield response
    finally:
        conn.close()


def rpc(peer, method, **payload):
    with request(peer, method, payload) as resp:
        return json.loads(resp.read())


def discover(port, own_id):
    candidates = set()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        sock.settimeout(.2)
        for host in net_util.broadcast_targets():
            try:
                sock.sendto(PROBE, (host, port))
            except OSError:
                pass
        end = time.monotonic() + 1.2
        while time.monotonic() < end:
            try:
                data, addr = sock.recvfrom(256)
                if data.startswith(PROBE + b':') and data.split(b':')[-1] != own_id.encode():
                    candidates.add(address(addr[0]))
            except (OSError, ValueError):
                continue
    require(candidates, '未发现配对中的设备，请生成配对码或填写对端 IP')
    require(len(candidates) == 1, '发现多个配对地址，请指定对端 IP')
    return candidates.pop()


class PeerHandler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, status, data):
        body = json.dumps(data).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        service = self.server.service
        self.connection.settimeout(30)
        try:
            host = address(self.client_address[0])
            length = int(self.headers.get('Content-Length', 0))
            require(0 < length <= 65536 and self.headers.get_content_type() == 'application/json',
                    '请求格式错误')
            data = json.loads(self.rfile.read(length))
            require(isinstance(data, dict), '请求格式错误')
            if self.path == '/pair':
                result = service.accept(host, data)
            else:
                with service.lock:
                    token = self.headers.get('Authorization', '')
                    allowed = any(secrets.compare_digest('Bearer ' + p['token'], token)
                                  for p in service.peers.values())
                require(allowed, '设备未配对或授权已撤销，请重新配对')
                if self.path == '/file':
                    return self.stream(service, data)
                result = service.read(self.path, data)
        except (ValueError, TypeError, KeyError, OSError) as exc:
            msg = str(exc) if isinstance(exc, ValueError) else '文件已变化或请求无效'
            return self.reply(400, {'msg': msg})
        self.reply(200, result)

    def stream(self, service, data):
        root = Path(service.share(data['share'])['path'])
        path = child(root, data['path'])
        require(not data['path'].startswith('.') and path.is_file(), '文件不可用')
        with path.open('rb') as f:
            info = os.fstat(f.fileno())
            offset = int(data['offset'])
            require(str(info.st_mtime_ns) == data['stamp'] and str(info.st_ino) == data['inode']
                    and info.st_size == data['size'] and 0 <= offset <= info.st_size,
                    '文件已变化，请刷新列表')
            remaining = info.st_size - offset
            self.send_response(200)
            self.send_header('Content-Length', str(remaining))
            self.send_header('Content-Type', 'application/octet-stream')
            self.end_headers()
            if remaining:
                try:
                    self.connection.sendfile(f, offset, remaining)
                except OSError:
                    self.close_connection = True


class Transfer:
    def __init__(self, config, port=PORT, bind=''):
        self.config = Path(config).resolve()
        self.lock = threading.RLock()
        self.stop = threading.Event()
        self.queue = queue.Queue()
        self.jobs = {}
        self.scanning = threading.Lock()
        self.cached = {}
        self.changes = {}
        self.code = self.warning = ''
        self.deadline = self.attempts = 0
        self.name = socket.gethostname()
        self.ips = net_util.lan_ipv4_addrs()
        self.dest = str(Path.home() / 'Downloads' / 'Racecar')
        data = json.loads(self.config.read_text('utf-8')) if self.config.exists() else {}
        self.id = data.get('id', secrets.token_hex(12))
        self.peers = data.get('peers', {})
        self.shares = data.get('shares', {})
        self.rules = data.get('rules', [])
        self.server = ThreadingHTTPServer((bind, port), PeerHandler)
        self.port = self.server.server_port
        self.server.service = self
        worker(self.server.serve_forever)
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.udp.bind((bind, self.port))
            self.udp.settimeout(.5)
            worker(self.listen)
        except OSError as exc:
            self.warning = 'UDP 发现不可用，请填写 IP：%s' % exc
        self.threads = [worker(self.monitor), worker(self.run)]

    def close(self):
        self.stop.set()
        self.queue.put(None)
        self.udp.close()
        self.server.shutdown()
        self.server.server_close()
        for t in self.threads:
            t.join(1)

    def save(self):
        with self.lock:
            data = dict(id=self.id, peers=self.peers, shares=self.shares, rules=self.rules)
            self.config.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.config.with_suffix('.tmp')
            with tmp.open('w', encoding='utf-8') as f:
                os.chmod(tmp, 0o600)
                json.dump(data, f, ensure_ascii=False, indent=2)
            tmp.replace(self.config)

    def listen(self):
        while not self.stop.is_set():
            try:
                data, addr = self.udp.recvfrom(128)
                if data == PROBE and self.deadline > time.monotonic():
                    self.udp.sendto(PROBE + b':' + self.id.encode(), addr)
            except socket.timeout:
                continue
            except OSError:
                break

    def remember(self, host, data, token):
        device = data['id']
        require(re.fullmatch('[0-9a-f]{24}', device) and device != self.id, '设备编号无效或与本机重复')
        require(re.fullmatch('[0-9a-f]{64}', token), '配对失败')
        port = int(data['port'])
        require(0 < port < 65536, '端口无效')
        with self.lock:
            self.peers[device] = dict(id=device, name=str(data['name'])[:128], host=host,
                                      port=port, token=token)
            self.save()
        return dict(peer=device)

    def accept(self, host, data):
        with self.lock:
            require(self.deadline > time.monotonic(), '请在对端重新生成配对码')
            self.attempts += 1
            if self.attempts >= 5:
                self.deadline = 0
            require(secrets.compare_digest(self.code, data['code']), '配对码错误')
            token = secrets.token_hex(32)
            self.remember(host, data, token)
            self.deadline = 0
            return dict(id=self.id, name=self.name, port=self.port, token=token)

    def share(self, sid):
        with self.lock:
            require(sid in self.shares, '共享已取消')
            return self.shares[sid]

    def read(self, method, data):
        if method == '/list':
            # Coalesce concurrent browser refreshes and background sync requests.
            with self.lock:
                shares = [s for s in self.shares.values() if data.get('share') in (None, s['id'])]
            results = []
            with self.scanning:
                for s in shares:
                    key = s['id']
                    when, previous, listing = self.cached.get(key, (0, None, None))
                    if previous is not s or time.monotonic() - when >= 1:
                        listing = catalog(s)
                        now = time.monotonic()
                        # An open Windows file can grow without changing its mtime.
                        # Observe size and file identity too, including across cache refreshes.
                        prior = self.changes.get(key, {})
                        current = {}
                        for item in listing['items']:
                            name, version = item['name'], item['version']
                            last, changed = prior.get(name, (version, now - QUIET))
                            if version != last:
                                changed = now
                            current[name] = version, changed
                            if now - changed < QUIET:
                                item['ready'] = False
                        self.changes[key] = current
                        self.cached[key] = now, s, listing
                    results.append(listing)
            return dict(shares=results)
        require(method == '/manifest', '未知请求')
        share = self.share(data['share'])
        item = snapshot(Path(share['path']), data['name'], share['mode'])
        require(item['ready'] and not item['name'].startswith('.'), '文件尚未就绪')
        return item

    def state(self):
        with self.lock:
            expires = max(0, int(self.deadline - time.monotonic()))
            return dict(name=self.name, port=self.port, ips=self.ips, dest=self.dest,
                        warning=self.warning, code=self.code if expires else '', expires=expires,
                        shares=list(self.shares.values()),
                        peers=[{k: v for k, v in p.items() if k != 'token'} for p in self.peers.values()],
                        rules=[{k: v for k, v in r.items() if k != 'seen'} for r in self.rules],
                        jobs=[dict(j) for j in reversed(list(self.jobs.values()))])

    def destination(self, dest):
        path = Path(dest or self.dest).expanduser()
        require(path.is_absolute(), '请填写绝对路径')
        path = path.resolve()
        with self.lock:
            for s in self.shares.values():
                root = Path(s['path'])
                require(root != path and root not in path.parents and path not in root.parents,
                        '接收目录不能与本机共享目录重叠')
        return str(path)

    def remote(self, pid, sid):
        shares = rpc(self.peers[pid], 'list', share=sid)['shares']
        share = next((s for s in shares if s['id'] == sid), None)
        require(share, '对端已取消共享')
        require(not share['error'], share['error'])
        return share['items']

    def action(self, action, data):
        require(isinstance(data, dict), '请输入 JSON 对象')
        pid, sid = data.get('peer'), data.get('share')
        if action == 'state':
            return self.state()
        if action == 'code':
            with self.lock:
                self.code = '%06d' % secrets.randbelow(1000000)
                self.deadline = time.monotonic() + 300
                self.attempts = 0
                return dict(code=self.code, expires=300)
        if action == 'pair':
            code = str(data['code'])
            require(re.fullmatch('[0-9]{6}', code), '请输入 6 位配对码')
            port = int(data.get('port') or PORT)
            require(0 < port <= 65535, '请填写有效端口')
            host = address(data['host']) if data.get('host') else discover(port, self.id)
            other = rpc(dict(host=host, port=port), 'pair', id=self.id, name=self.name,
                        port=self.port, code=code)
            return self.remember(host, other, other['token'])
        if action == 'share':
            root = Path(data['path']).expanduser()
            require(root.is_absolute() and root.is_dir(), '请填写现有目录的绝对路径')
            root = root.resolve()
            require(root.name and root not in self.config.parents, '请单独选择数据目录，避免共享控制台配置')
            mode = data.get('mode', 'auto')
            require(mode in ('auto', 'ros'), '未知录制模式')
            with self.lock:
                for dest in [r['dest'] for r in self.rules] + [j['dest'] for j in self.jobs.values()]:
                    path = Path(dest)
                    require(path != root and path not in root.parents and root not in path.parents,
                            '与接收目录冲突')
                sid = next((k for k, s in self.shares.items() if Path(s['path']) == root), secrets.token_hex(6))
                self.shares[sid] = dict(id=sid, name=data.get('name') or root.name, path=str(root), mode=mode)
                self.save()
                return dict(share=sid)
        if action == 'unshare':
            with self.lock:
                self.shares.pop(sid, None)
                self.save()
                return {}
        if action == 'retry':
            job = self.jobs[data['id']]
            require(job['status'] == 'error', '仅能重试失败任务')
            return self.action('pull', dict(peer=job['peer'], share=job['share'],
                                            names=[job['name']], dest=job['dest']))
        require(pid in self.peers, '请先配对设备')
        if action == 'forget':
            with self.lock:
                self.peers.pop(pid)
                self.rules = [r for r in self.rules if r['peer'] != pid]
                self.save()
                return {}
        if action == 'list':
            return rpc(self.peers[pid], 'list')
        if action == 'auto':
            if data['enabled']:
                dest = self.destination(data.get('dest'))
                seen = {i['name']: i['version'] for i in self.remote(pid, sid) if i['ready']}
            with self.lock:
                self.rules = [r for r in self.rules if (r['peer'], r['share']) != (pid, sid)]
                if data['enabled']:
                    self.rules.append(dict(peer=pid, share=sid, dest=dest, seen=seen, error=''))
                self.save()
                return {}
        require(action == 'pull', '未知操作')
        names = data['names']
        require(isinstance(names, list) and names, '请选择文件')
        dest = self.destination(data.get('dest'))
        items = {i['name']: i for i in self.remote(pid, sid)}
        require(all(n in items and items[n]['ready'] for n in names), '记录已移除或仍在写入')
        return dict(jobs=[self.enqueue(pid, sid, dest, items[n]) for n in names])

    def enqueue(self, pid, sid, dest, item, automatic=False):
        name = component(item['name'])
        ident = dict(peer=pid, share=sid, dest=dest, name=name, version=item['version'])
        with self.lock:
            for job in reversed(list(self.jobs.values())):
                if not all(job[k] == v for k, v in ident.items()):
                    continue
                if job['status'] in ('queued', 'running'):
                    return job['id']
                if automatic and job['status'] == 'error' and time.monotonic() < job['retry_after']:
                    return job['id']
                break
            jid = secrets.token_hex(6)
            job = dict(ident, id=jid, status='queued', done=0, total=item['size'], speed=0,
                       path='', error='')
            self.jobs[jid] = job
            self.queue.put(job)
            return jid

    def monitor(self):
        pending = {}
        with ThreadPoolExecutor(max_workers=4) as pool:
            while not self.stop.wait(2):
                with self.lock:
                    rules = list(self.rules)
                pending = {key: task for key, task in pending.items() if not task.done()}
                for rule in rules:
                    key = (rule['peer'], rule['share'])
                    if key not in pending:
                        pending[key] = pool.submit(self.check_rule, rule)

    def check_rule(self, rule):
        pid, sid = rule['peer'], rule['share']
        try:
            items = self.remote(pid, sid)
            with self.lock:
                if self.stop.is_set() or not any(r is rule for r in self.rules):
                    return
                rule['error'] = ''
                for item in items:
                    if item['ready'] and item['version'] != rule['seen'].get(item['name']):
                        self.enqueue(pid, sid, rule['dest'], item, automatic=True)
        except Exception as exc:
            rule['error'] = str(exc)

    def run(self):
        while not self.stop.is_set():
            job = self.queue.get()
            if job is None:
                return
            job.update(status='running', speed=0)
            try:
                self.download(job)
                with self.lock:
                    for rule in self.rules:
                        if all(rule[k] == job[k] for k in ('peer', 'share', 'dest')):
                            rule['seen'][job['name']] = job['version']
                            self.save()
                    job.update(status='done', speed=0)
            except Exception as exc:
                job.update(status='error', error=str(exc), speed=0, retry_after=time.monotonic() + 30)
            finally:
                with self.lock:
                    completed = [k for k, j in self.jobs.items() if j['status'] in ('done', 'error')]
                    for k in completed[:-100]:
                        self.jobs.pop(k)

    def download(self, job):
        peer = self.peers[job['peer']]
        name, sid, version = job['name'], job['share'], job['version']
        manifest = rpc(peer, 'manifest', share=sid, name=name)
        require(manifest['version'] == version, '记录已变化，请重新拉取')
        dest = Path(self.destination(job['dest']))
        dest.mkdir(parents=True, exist_ok=True)
        key = hashlib.sha256(json.dumps([peer['id'], sid, name, version]).encode()).hexdigest()[:24]
        stage = child(dest, '.racecar-' + key + '.part')
        stage.mkdir(exist_ok=True)
        paths = set()
        files = []
        for entry in manifest['entries']:
            rel = entry['path']
            require(rel.split('/')[0] == name, '记录目录不一致')
            path = child(stage, rel)
            require(path not in paths, '文件名冲突：' + rel)
            paths.add(path)
            if entry['dir']:
                path.mkdir(exist_ok=True)
            else:
                files.append((path, entry))

        started = time.monotonic()
        received = 0

        def fetch(pair):
            nonlocal received
            path, entry = pair
            size = entry['size']
            with path.open('ab') as f:
                offset = f.tell()
                require(offset <= size, '残留文件过大，请移除临时目录：' + str(stage))
                with self.lock:
                    job['done'] += offset
                if offset == size:
                    return
                with request(peer, 'file', dict(entry, offset=offset, share=sid), 30) as response:
                    require(response.length == size - offset, '文件大小已变化')
                    while offset < size:
                        require(not self.stop.is_set() and self.peers.get(peer['id']) is peer, '传输已停止')
                        chunk = response.read(min(BLOCK, size - offset))
                        require(chunk, '连接中断，可重试续传')
                        f.write(chunk)
                        offset += len(chunk)
                        with self.lock:
                            job['done'] += len(chunk)
                            received += len(chunk)
                            job['speed'] = int(received / max(.01, time.monotonic() - started))

        with ThreadPoolExecutor(max_workers=4) as pool:
            for _ in pool.map(fetch, files):
                pass
        require(rpc(peer, 'manifest', share=sid, name=name)['version'] == version,
                '传输期间记录已变化，请重新拉取')
        # Publish a complete recording in one rename. Never merge with an older run.
        target = child(dest, name)
        index = 1
        while target.exists():
            p = Path(name)
            target = child(dest, '%s (%d)%s' % (p.stem, index, p.suffix))
            index += 1
        child(stage, name).rename(target)
        stage.rmdir()
        job['path'] = str(target)
