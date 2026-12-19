import contextlib
import io
import json
import tempfile
import threading
import unittest
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from unittest.mock import patch
from urllib.parse import unquote

from rcc.__main__ import main
from rcc.client import Client
from rcc.compose import compile_plan


class CommandTest(unittest.TestCase):
    def test_unattended_start_does_not_prepare(self):
        with patch('sys.stdin.isatty', return_value=False), \
                patch.object(Client, '_request', side_effect=AssertionError):
            code, result = self.invoke('race', '--car', 'localhost:8088')
        self.assertEqual(code, 1)
        self.assertIn('交互终端', result['error'])

    def test_profile_scopes_web_options_and_stop_target(self):
        with tempfile.TemporaryDirectory() as folder, patch('rcc.context.ROOT', Path(folder)), \
                patch.object(Client, '_request', side_effect=AssertionError):
            path = Path(folder) / 'rcc.local.json'
            path.write_text('{"demo":{"car":"localhost:8200","commands":{"web":{"port":8100}}}}')
            flags = ['--profile', 'demo', '--dry-run']
            self.assertEqual(self.invoke('web', *flags)[1]['url'], 'http://127.0.0.1:8100')
            self.assertEqual(self.invoke('stop', *flags)[1]['target'], 'http://localhost:8200')

    def test_composition_gap_repeat_bounds_and_no_source_mutation(self):
        source = dict(blocks=[dict(speed=50, steer=0, dur=1, gap=5)])
        plan = dict(name='组合', steps=[{'action': '直行'}, {'wait': 1.5}, {'action': '直行', 'repeat': 2}])
        result = compile_plan(plan, lambda name: source)
        self.assertEqual(result['duration'], 4.5)
        self.assertEqual(source['blocks'][0]['gap'], 5)
        plan['steps'][-1]['repeat'] = 5000
        with self.assertRaises(ValueError):
            compile_plan(plan, lambda name: source)

    def invoke(self, *argv):
        with contextlib.redirect_stdout(io.StringIO()) as stream:
            code = main([*argv, '--json'])
        return code, json.loads(stream.getvalue())

    def test_job_and_cli_override_profile(self):
        with tempfile.TemporaryDirectory() as folder, patch('rcc.context.ROOT', Path(folder)):
            root = Path(folder)
            (root / 'rcc.local.json').write_text(json.dumps({'dev': {'options': {
                'shift-xy': [1, 2], 'port': 9001, 'field': '场地 1.yaml'}}}), encoding='utf8')
            job = root / 'job.json'
            job.write_text('{"options":{"port":9002, "shift-xy":[-0.3, 0.5]}}')
            code, out = self.invoke('--profile', 'dev', 'web', '--config', str(job),
                                    '--port', '9003', '--dry-run')
        self.assertEqual(code, 0)
        self.assertEqual(out['url'], 'http://127.0.0.1:9003')
        self.assertIn(str(Path('场地 1.yaml').resolve()), out['argv'])
        self.assertEqual(out['argv'][-3:], ['--shift-xy', '-0.3', '0.5'])

    def test_stop_dry_run_never_connects_or_uses_ssh_port(self):
        with tempfile.TemporaryDirectory() as folder, patch('rcc.context.ROOT', Path(folder)), \
                patch.object(Client, '_request', side_effect=AssertionError):
            path = Path(folder) / 'map_anno/car.json'
            path.parent.mkdir()
            path.write_text('{"host":"local.invalid", "port":2222}')
            code, out = self.invoke('stop', '--dry-run')
        self.assertEqual(code, 0)
        self.assertEqual(out['target'], 'http://local.invalid:8088')

    def test_no_shell_and_no_host_override(self):
        with patch('subprocess.Popen', side_effect=AssertionError):
            code, out = self.invoke('web', 'console', '--dry-run', '--json', '--', '--host', '0.0.0.0')
        self.assertEqual(code, 1)
        self.assertIn('透传', out['error'])

    def test_client_identity_query_and_no_retry(self):
        calls = []

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                calls.append((self.headers.get('X-Drive-Client'), unquote(self.path)))
                self.send_response(200 if len(calls) == 1 else 409)
                self.end_headers()
                self.wfile.write(b'{"ok":true}' if len(calls) == 1 else b'{"ok":false,"msg":"busy"}')

            def log_message(self, *args):
                pass

        with HTTPServer(('127.0.0.1', 0), Handler) as server:
            thread = threading.Thread(target=server.serve_forever, args=(0.01,), daemon=True)
            thread.start()
            try:
                client = Client(f'127.0.0.1:{server.server_port}')
                client.post('/test', name='中文 + 空格')
                with self.assertRaisesRegex(RuntimeError, 'busy'):
                    client.post('/other')
            finally:
                server.shutdown()
                thread.join()
        self.assertEqual(calls, [(client.driver, '/test?name=中文 + 空格'), (client.driver, '/other')])
