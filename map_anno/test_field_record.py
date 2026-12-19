"""Exercise the actual writer/decoder without ROS or a physical camera."""
import csv
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch
import uuid
import zipfile

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'car'))
from run_store import RunStore, options, read
from task1_record import Recorder
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'pc'))
from review_runs import review


class FieldRecordTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.store = RunStore(self.root)
        self.plan = self.root / 'release'
        self.plan.mkdir()
        for name in ('task1_record.py', 'field.pgm', 'field.yaml', 'plan_safe.json', 'car_params.json'):
            (self.plan / name).touch()

    def start(self, **query):
        return self.store.begin(uuid.uuid4().hex, self.plan, 'field', 'safe', options(query))

    def test_segment_positions_and_streams(self):
        (self.plan / 'field.pgm').write_bytes(b'P5\n10 10\n255\n' + b'\xff' * 100)
        (self.plan / 'plan_safe.json').write_text('{"track":[[0,0,0],[1,0.25,0.25]]}')
        run = self.start()
        camera = Recorder(run.folder, 'camera', run.opts)
        task = Recorder(run.folder, 'task', run.opts)
        image = np.full((480, 640, 3), (90, 130, 45), np.uint8)
        for seq, captured in enumerate((50., 50.01, 50.1, 61.)):
            camera.frame(seq, captured, image)
            camera.offer('vision', (json.dumps(dict(sequence=seq, captured=captured, light='RED')), [], 3.))
        task.offer('command', (.65, .123, .5, .55, .03, 'RUN'))
        task.offer('status', json.dumps(dict(x=1., y=2., phase='DONE', recoveries=2)))
        camera.close()
        task.close()
        self.store.end('finished', '已完赛', dict(phase='DONE', recoveries=2))
        summary = read(run.folder / 'summary.json')
        self.assertFalse(summary['partial'], summary)
        self.assertEqual(summary['reports']['camera']['sampled_out'], 1)
        with (run.folder / 'frames.csv').open() as file:
            rows = list(csv.DictReader(file))
        self.assertEqual([r['index'] for r in rows], ['0', '1', '0'])
        self.assertEqual([float(r['captured']) for r in rows], [50., 50.1, 61.])
        self.assertEqual(len(set(r['segment'] for r in rows)), 2)
        for row in rows:
            cap = cv2.VideoCapture(str(run.folder / row['segment']))
            cap.set(cv2.CAP_PROP_POS_FRAMES, int(row['index']))
            ok, decoded = cap.read()
            cap.release()
            self.assertTrue(ok)
            self.assertLess(np.abs(decoded.astype(float) - image).mean(), 4)
        self.assertIn('0.123', (run.folder / 'control.csv').read_text())
        self.assertIn('DONE', (run.folder / 'trajectory.csv').read_text())
        self.assertEqual(len((run.folder / 'vision.jsonl').read_text().splitlines()), 4)
        path = self.root / 'trip.zip'
        with zipfile.ZipFile(path, 'w') as archive:
            for file in run.folder.rglob('*'):
                archive.write(file, file.relative_to(run.folder))
        self.assertEqual(review(path, self.root)['frames'], 3)
        cap = cv2.VideoCapture(str(path.with_suffix('.mp4')))
        self.assertTrue(cap.read()[0])
        cap.release()

    def test_overflow_and_io_failure(self):
        run = self.start(record_system='0')
        entered, resume = threading.Event(), threading.Event()
        def blocked(*args):
            entered.set()
            resume.wait(2)
            raise OSError('模拟写入失败')
        with patch.object(Recorder, '_write', blocked):
            worker = Recorder(run.folder, 'camera', run.opts)
            worker.frame(1, 1, None)
            self.assertTrue(entered.wait(1))
            for seq in range(2, 30):
                worker.frame(seq, seq, None)
            self.assertGreater(worker.stats['dropped_frames'], 0)
            resume.set()
            worker.close()
        self.store.end('cancelled', 'test', {})
        item, = self.store.listing()['items']
        self.assertTrue(item['partial'])
        self.assertIn('模拟写入失败', str(item['warnings']))

    def test_disabled_low_space_and_recovery(self):
        self.assertIsNone(self.start(record_enabled='0'))
        with patch('task1_record.RESERVE', 2**62):
            self.assertIsNone(self.start())
        self.assertIn('空间不足', self.store.error)
        run = self.start(record_system='0')
        (run.folder / 'camera_001.part.avi').write_bytes(b'partial')
        recovered = RunStore(self.root)
        recovered.recover()
        item, = recovered.listing()['items']
        self.assertTrue(item['partial'])
        self.assertEqual(item['result'], 'interrupted')
        self.assertTrue((run.folder / 'camera_001.part.avi').exists())

    def test_retention_respects_protection(self):
        with patch.dict(os.environ, TASK1_KEEP_RUNS='1'):
            first = self.start()
            self.store.end('cancelled', 'test', {})
            self.store.pin(first.folder.name, True)
            second = self.start()
            self.store.end('cancelled', 'test', {})
            self.start()
            self.store.end('cancelled', 'test', {})
            self.assertTrue(first.folder.exists())
            self.assertFalse(second.folder.exists())

    def test_same_second_eviction_uses_start_time(self):
        with patch.dict(os.environ, TASK1_KEEP_RUNS='2'), \
                patch('run_store.time.strftime', return_value='20261219_120000_'), \
                patch('run_store.time.time', side_effect=[10.1, 10.2, 10.3, 10.4, 10.5, 10.6]):
            for digit in 'f01':
                self.store.begin(digit*32, self.plan, 'field', 'safe', options({'record_system': '0'}))
                self.store.end('cancelled', 'test', {})
            self.assertEqual([p.name[-1] for p in self.store.folders()], ['1', '0'])


if __name__ == '__main__':
    unittest.main()
