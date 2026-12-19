"""Offline startup/activation with localhost only, no physical camera or ROS."""
from pathlib import Path
from http.client import HTTPConnection
import json
import socket
import subprocess
import sys
import tempfile
import time
import unittest

CAR = Path(__file__).resolve().parents[1] / 'car'
sys.path.insert(0, str(CAR))
import web_boot


class BootTest(unittest.TestCase):
    def test_linux_metrics(self):
        with tempfile.TemporaryDirectory() as tmp:
            proc = Path(tmp)
            (proc / 'self').mkdir()
            (proc / 'self/status').write_text('VmRSS: 2048 kB')
            (proc / 'stat').write_text('cpu 30 0 10 100 0 0 0 0')
            (proc / 'uptime').write_text('4500.2 300.0')
            (proc / 'meminfo').write_text('MemTotal: 100 kB\nMemAvailable: 75 kB\nSwapTotal: 0 kB\nSwapFree: 0 kB')
            meter = web_boot.Resources(proc)
            (proc / 'stat').write_text('cpu 60 0 20 160 0 0 0 0')
            meter.last = -1
            data = meter.read(tmp, True)
            self.assertEqual(data['cpu'], 40)
            self.assertEqual(data['memory'], [25600, 102400])
            self.assertEqual(data['swap'], [0, 0])
            self.assertEqual(data['rss'], 2097152)
            self.assertEqual(data['uptime'], 4500)

    def test_lite_and_activation(self):
        with tempfile.TemporaryDirectory() as tmp:
            with socket.socket() as sock:
                sock.bind(('127.0.0.1', 0))
                port = sock.getsockname()[1]
            flag = web_boot.preference(tmp)
            flag.touch()
            host = f'127.0.0.1:{port}'
            headers = {'Origin': 'http://' + host, 'X-Racecar-System': '1'}
            def request(method, path, hdr=None):
                con = HTTPConnection(host, timeout=2)
                try:
                    con.request(method, path, headers=hdr or {})
                    res = con.getresponse()
                    return res.status, res.read()
                finally:
                    con.close()
            def wait_mode(lite):
                deadline = time.monotonic() + 15
                while time.monotonic() < deadline:
                    if proc.poll() is not None:
                        self.fail(proc.stdout.read().decode(errors='replace')[-1600:])
                    try:
                        status, body = request('GET', '/api/system')
                        if status == 200 and json.loads(body)['lite'] == lite:
                            return
                    except OSError:
                        pass
                    time.sleep(.08)
                self.fail('mode timeout')
            proc = subprocess.Popen([sys.executable, '-B', '-u', str(CAR / 'racecar_web.py'),
                '--host', '127.0.0.1', '--port', str(port), '--workspace', tmp,
                '--no-discovery', '--no-camera', '--no-daemon-autostart', '--replay-service', 'local',
                '--blackboxd-url', 'http://127.0.0.1:1'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            try:
                wait_mode(True)
                self.assertIn(b'/api/system', request('GET', '/')[1])
                self.assertEqual(request('POST', '/api/teleop/stop')[0], 503)
                self.assertEqual(request('POST', '/api/system/start')[0], 403)
                self.assertEqual(request('POST', '/api/system/boot', dict(headers, **{'X-Boot-Mode':'full'}))[0], 200)
                self.assertFalse(flag.exists())
                self.assertEqual(request('POST', '/api/system/start', headers)[0], 202)
                wait_mode(False)
                self.assertEqual(request('GET', '/system')[0], 200)
                self.assertEqual(request('POST', '/api/system/boot', dict(headers, **{'X-Boot-Mode':'lite'}))[0], 200)
                self.assertTrue(flag.exists())
            finally:
                proc.terminate()
                proc.communicate(timeout=12)


if __name__ == '__main__':
    unittest.main()
