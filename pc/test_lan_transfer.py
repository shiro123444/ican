"""Run with python -m unittest discover -s pc -p test_lan_transfer.py."""
import http.client
import json
import os
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import lan_transfer as lan
import local_console


def settle(root):
    for p in [root, *root.rglob('*')]:
        os.utime(p, (1000000000, 1000000000))


class TransferTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name).resolve()
        self.src = self.base / '传感器'
        self.src.mkdir()
        self.dest = self.base / '收到'
        self.a = self.device('a')
        self.b = self.device('b')
        self.sid = self.a.action('share', dict(path=str(self.src)))['share']
        self.pair = dict(host='127.0.0.1', port=self.a.port, code=self.a.action('code', {})['code'])
        self.pid = self.b.action('pair', self.pair)['peer']
        self.args = dict(peer=self.pid, share=self.sid, dest=str(self.dest))

    def device(self, name):
        d = lan.Transfer(self.base / (name + '.json'), 0, '127.0.0.1')
        self.addCleanup(d.close)
        return d

    def finish(self):
        until = time.monotonic() + 9
        while time.monotonic() < until:
            jobs = self.b.state()['jobs']
            if jobs and jobs[0]['status'] in ('done', 'error'):
                self.assertEqual(jobs[0]['status'], 'done', jobs[0]['error'])
                return Path(jobs[0]['path'])
            time.sleep(.05)
        self.fail(str(self.b.state()))

    def test_auto_ros(self):
        old = self.src / '历史数据.txt'
        old.write_bytes(b'old')
        run = self.src / '第1圈'
        bag = run / 'bag'
        bag.mkdir(parents=True)
        (bag / 'run.db3').write_bytes(os.urandom(2 * lan.BLOCK + 17))
        (run / 'done.txt').touch()
        settle(self.src)
        with self.assertRaises(ValueError):
            self.b.action('pull', dict(self.args, names=[run.name]))
        self.b.action('auto', dict(self.args, enabled=True))
        (bag / 'metadata.yaml').write_text('ok')
        output = self.finish()
        self.assertEqual(output.name, run.name)
        self.assertEqual((output / 'bag/run.db3').read_bytes(), (bag / 'run.db3').read_bytes())
        self.assertFalse((self.dest / old.name).exists())
        self.assertTrue((output / 'done.txt').is_file())
        self.assertEqual(set(self.b.rules[0]['seen']), {old.name, run.name})

    def test_resume_and_collision(self):
        src = self.src / '数据.bin'
        src.write_bytes(os.urandom(3 * lan.BLOCK + 39))
        settle(self.src)
        self.dest.mkdir()
        (self.dest / src.name).write_bytes(b'previous')
        send = lan.socket.socket.sendfile
        offsets = []

        def interrupt(sock, f, offset, count):
            offsets.append(offset)
            return send(sock, f, offset, count if offset else lan.BLOCK)

        with patch.object(lan.socket.socket, 'sendfile', interrupt):
            job = self.b.action('pull', dict(self.args, names=[src.name]))['jobs'][0]
            until = time.monotonic() + 5
            while self.b.jobs[job]['status'] != 'error' and time.monotonic() < until:
                time.sleep(.05)
            self.assertEqual(self.b.jobs[job]['status'], 'error')
            self.b.action('retry', dict(id=job))
            output = self.finish()
        self.assertEqual(offsets, [0, lan.BLOCK])
        self.assertEqual(output.read_bytes(), src.read_bytes())
        self.assertEqual((self.dest / src.name).read_bytes(), b'previous')

    def test_pair_and_revoke(self):
        with self.assertRaises(ValueError):
            self.b.action('pair', self.pair)
        self.assertNotIn('token', self.b.state()['peers'][0])
        restored = self.device('b')
        self.assertEqual(restored.action('list', self.args)['shares'][0]['id'], self.sid)
        self.a.action('forget', dict(peer=self.b.id))
        with self.assertRaises(ValueError):
            restored.action('list', self.args)

    def test_auto_restart_and_version(self):
        src = self.src / 'scan.csv'
        src.write_bytes(b'first')
        settle(self.src)
        self.b.action('auto', dict(self.args, enabled=True))
        # Restore the saved rule into another receiver, with no browser or job history.
        self.b.stop.set()
        other = self.device('b')
        rule = other.rules[0]
        other.check_rule(rule)
        self.assertEqual(other.state()['jobs'], [])
        src.write_bytes(b'updated record')
        settle(self.src)  # A writer may update size without advancing mtime.
        with patch.object(lan.time, 'monotonic', return_value=time.monotonic() + 2):
            self.assertFalse(other.remote(self.pid, self.sid)[0]['ready'])
        # Check the saved rule against the new stable version via the real background worker.
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            jobs = other.state()['jobs']
            if jobs and jobs[0]['status'] == 'done':
                break
            time.sleep(.05)
        self.assertTrue(jobs, '更新未触发自动拉取')
        self.assertEqual(jobs[0]['status'], 'done', jobs[0]['error'])
        other.check_rule(rule)
        self.assertEqual(len(other.state()['jobs']), 1)
        self.assertEqual(Path(jobs[0]['path']).read_bytes(), src.read_bytes())

    def test_discovery(self):
        self.a.action('code', {})
        with patch.object(lan.net_util, 'broadcast_targets', return_value=['127.0.0.1']):
            self.assertEqual(lan.discover(self.a.port, self.b.id), '127.0.0.1')

    def test_scope(self):
        for path in ['../secret', '/abs', 'C:x', 'run/../../test', 'a\\b']:
            with self.assertRaises(ValueError):
                lan.child(self.src, path)
        with self.assertRaises(ValueError):
            self.a.action('share', dict(path=str(self.base)))
        with self.assertRaises(ValueError):
            self.a.destination(str(self.src / 'recv'))

    def test_management_is_local(self):
        srv = local_console.ThreadingHTTPServer(('127.0.0.1', 0), local_console.Handler)
        srv.transfer = self.a
        lan.worker(srv.serve_forever)
        self.addCleanup(srv.server_close)
        self.addCleanup(srv.shutdown)
        for port, origin, expected in [(srv.server_port, None, 200),
                                       (srv.server_port, 'http://example.org', 403),
                                       (self.a.port, None, 400)]:
            conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
            headers = {'Content-Type': 'application/json'}
            if origin:
                headers['Origin'] = origin
            try:
                conn.request('POST', '/local/transfer/state', b'{}', headers)
                resp = conn.getresponse()
                self.assertEqual(resp.status, expected)
                self.assertEqual('peers' in json.loads(resp.read()), expected == 200)
            finally:
                conn.close()


if __name__ == '__main__':
    unittest.main()
