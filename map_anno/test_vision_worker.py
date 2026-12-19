"""Offline fault injection. No physical camera, ROS or vehicle connection."""
from pathlib import Path
import json
import os
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'car'))
import vision_worker as vision
from vision import CameraStream, NearField


def synthetic(sock, device, *args):
    import cv2
    import numpy as np
    image = np.zeros((120, 160, 3), dtype=np.uint8)
    image[:, :, 1] = 250
    handle = Mock()
    handle.read.return_value = (True, image)
    with patch.object(CameraStream, '_open', return_value=handle):
        vision._worker(sock, device, *args)


def fault_once(sock, path, *args):
    marker = Path(path)
    if marker.exists():
        fault = marker.read_text()
        marker.unlink()
        vision._receive(sock)
        if fault == 'hang':
            threading.Event().wait(20)
        os._exit(7)
    synthetic(sock, path, *args)


class TestVision(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.marker = Path(directory.name) / 'fault'
        self.near = NearField(directory.name)
        self.near.set_cfg(enable=True)
        self.bridge = Mock()

    def start(self, worker=synthetic):
        c = vision.VisionClient(str(self.marker), 160, 120, 1., 75, 15, self.near,
                                self.bridge, worker=worker, timeout=2.)
        self.addCleanup(lambda: self.assertTrue(c.stop()))
        c.acquire()
        c.perception.watch(1)
        return c

    def until(self, test):
        deadline = time.monotonic() + 12
        while not test():
            if time.monotonic() > deadline:
                self.fail('condition timed out')
            time.sleep(.025)

    def test_idle_wake_and_release(self):
        self.near.set_cfg(enable=False)
        c = vision.VisionClient(str(self.marker), 160, 120, 1., 75, 15, self.near,
                                self.bridge, worker=synthetic, idle_seconds=.25)
        self.addCleanup(lambda: self.assertTrue(c.stop()))
        self.assertTrue(c.idle)
        self.assertIsNone(c.process)
        c.acquire()
        self.until(lambda: c.jpeg())
        c.release()
        self.until(lambda: c.idle)
        self.assertIsNone(c.process)
        c.perception.set_publish(True)
        self.until(lambda: self.bridge.publish_road.called)
        c.perception.set_publish(False)
        self.until(lambda: c.idle)
        self.near.set_cfg(enable=True)
        self.until(lambda: c.available)
        self.assertEqual(c.restarts, 0)

    def test_stream_handoff_and_resume(self):
        c = self.start()
        c.perception.set_publish(True)
        self.until(lambda: c.jpeg() and c.perception.jpeg() and
                   c.perception.status()['road']['traffic_light'] == 'GREEN')
        self.assertTrue(c.jpeg().startswith(bytes.fromhex('ffd8')))
        self.assertTrue(self.bridge.publish_road.called)
        self.assertFalse(self.near.blocks())
        first = c.process.pid
        self.assertTrue(c.pause())
        self.assertIsNone(c.process)
        self.assertIsNone(c.jpeg())
        self.assertTrue(self.near.blocks())
        c.resume()
        self.until(lambda: c.available and c.jpeg())
        self.assertNotEqual(c.process.pid, first)
        self.assertEqual(c.restarts, 0)

    def test_crash_restarts_without_losing_configuration(self):
        self.marker.write_text('exit')
        c = self.start(fault_once)
        c.perception.set_params({'rate': 7.5})
        self.until(lambda: c.restarts and c.jpeg())
        self.assertEqual(c.restarts, 1)
        self.assertEqual(c.perception.status()['params']['rate'], 7.5)

    def test_hang_does_not_block_status(self):
        self.marker.write_text('hang')
        c = self.start(fault_once)
        self.until(lambda: not self.marker.exists())
        before = time.monotonic()
        self.assertFalse(c.available)
        self.assertTrue(self.near.blocks())
        self.assertIsNone(c.jpeg())
        self.assertLess(time.monotonic() - before, .2)
        self.until(lambda: c.restarts and c.available)

    def test_http_stop_during_hung_worker_and_restart_latch(self):
        import racecar_web as web
        self.marker.write_text('hang')
        c = self.start(fault_once)
        bridge = Mock()
        bridge.lock_state.return_value = {}
        with (patch.dict(web.CONFIG, workspace=str(self.marker.parent), require_stop_reset=False),
              patch.object(web, 'proc_snapshot', return_value=()),
              patch.object(web, 'REPLAY', None)):
            handler = web.make_handler(c, bridge)
            with ThreadingHTTPServer(('127.0.0.1', 0), handler) as server:
                thread = threading.Thread(target=server.serve_forever, daemon=True)
                thread.start()
                conn = HTTPConnection('127.0.0.1', server.server_port, timeout=1)
                try:
                    self.until(lambda: not self.marker.exists())
                    conn.request('POST', '/api/teleop/stop')
                    self.assertTrue(json.loads(conn.getresponse().read())['ok'])
                    bridge.stop_command.assert_called_once()
                    self.assertEqual(c.restarts, 0)
                finally:
                    conn.close()
                    server.shutdown()
                    thread.join(1)
            handler.manager.latch.write_text('stop')
            manager = web.make_handler(c, bridge).manager
            self.assertEqual(manager.mode, 'idle')
            self.assertFalse(manager.latch.exists())
            manager.mode = 'stopped'
            manager.stopping = True
            manager.latch.write_text('stop')
            with self.assertRaises(ValueError):
                manager.command('test', 1, .3, self.fail)
            manager.stopping = False
            bridge._jog_until = 0
            self.assertEqual(manager.command('test', 2, .3, lambda: 'ready'), 'ready')
            self.assertFalse(manager.latch.exists())
            web.CONFIG['require_stop_reset'] = True
            manager.latch.write_text('stop')
            manager = web.make_handler(c, bridge).manager
            self.assertEqual(manager.mode, 'stopped')
            with self.assertRaises(ValueError):
                manager.command('test', 1, .3, self.fail)
            with self.assertRaises(ValueError):
                with manager.request('/api/jog', {}):
                    self.fail('unexpected unlock')
            self.assertTrue(manager.latch.exists())

    def test_reader_owns_release(self):
        entered, unblock = threading.Event(), threading.Event()
        cap = Mock()
        def read():
            entered.set()
            unblock.wait(5)
            return True, object()
        cap.read.side_effect = read
        with patch.object(CameraStream, '_open', return_value=cap):
            camera = CameraStream(0, 10, 10)
            try:
                self.assertTrue(entered.wait(2))
                self.assertFalse(camera.stop())
                cap.release.assert_not_called()
            finally:
                unblock.set()
                self.assertTrue(camera.stop())
        cap.release.assert_called_once()

    def test_stale_and_obstacle(self):
        self.assertTrue(self.near.blocks())
        self.near.update((0, [0.] * 384), time.monotonic() - 2)
        self.assertTrue(self.near.blocks())
        for _ in range(2):
            self.near.update((0, [1.] * 384), time.monotonic())
        self.assertTrue(self.near.blocks())
        for _ in range(3):
            self.near.update((0, [0.] * 384), time.monotonic())
        self.assertFalse(self.near.blocks())


if __name__ == '__main__':
    unittest.main()
