"""整页离线遥控回归：python map_anno/test_web_joystick.py（Playwright + Chromium 或 Edge）。"""
import sys
import unittest
from pathlib import Path
from urllib.parse import urlsplit

try:
    from playwright.sync_api import sync_playwright
except ImportError:
    sync_playwright = None


HTML = Path(__file__).resolve().parents[1] / 'car' / 'racecar_ui.html'
STOP = '/api/teleop/stop'


@unittest.skipUnless(sync_playwright, '需安装 playwright 和浏览器')
class JoystickTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        pw = sync_playwright().start()
        cls.addClassCleanup(pw.stop)
        opts = {}
        if sys.platform == 'win32' and not Path(pw.chromium.executable_path).exists():
            opts['channel'] = 'msedge'
        cls.browser = pw.chromium.launch(**opts)
        cls.addClassCleanup(cls.browser.close)

    def setUp(self):
        self.page = p = self.browser.new_page(has_touch=True, viewport={'width': 390, 'height': 844})
        self.addCleanup(p.close)
        self.errors = []
        p.on('pageerror', lambda err: self.errors.append(str(err)))
        # 所有请求由测试拦截；不访问真实的控制台、摄像头或 ROS。
        def reply(route):
            if route.request.url == 'http://car.test/':
                route.fulfill(path=HTML, content_type='text/html; charset=utf-8')
            else:
                route.fulfill(json={'ok': True, 'hostname': 'offline', 'version': 9, 'driver_ready': True})

        p.route('**/*', reply)
        p.set_default_timeout(3000)
        p.goto('http://car.test/')
        self.assertEqual(self.errors, [])
        p.wait_for_function('CONN.started && STATUS.hostname')
        p.evaluate("go('drive')")
        base = p.locator('#joyBase')
        base.scroll_into_view_if_needed()
        self.rect = base.bounding_box()
        self.assertIsNotNone(self.rect)

    def tearDown(self):
        self.assertEqual(self.errors, [])

    def move(self, x, y):
        r = self.rect
        self.page.mouse.move(r['x'] + (1 + x) * r['width'] / 2,
                             r['y'] + (1 - y) * r['height'] / 2)

    def start(self, x=0, y=0):
        self.move(x, y)
        self.page.mouse.down()

    def expect_post(self, path):
        return self.page.expect_request(lambda r: r.method == 'POST' and urlsplit(r.url).path == path)

    def focus_select(self):
        self.page.evaluate("$('#foldGuard').open=true; $('#guardLease').focus({preventScroll:true})")
        self.assertTrue(self.page.evaluate("document.activeElement===$('#guardLease')"))

    def test_ground_speeds_and_stop_before_lift(self):
        self.start()
        for y, pwm in ((.2, 1553), (-.2, 1395)):
            with self.expect_post('/api/teleop') as req:
                self.move(0, y)
            self.assertEqual(urlsplit(req.value.url).query, f'lin={pwm}&ang=90')
            with self.expect_post(STOP):
                self.move(0, 0)
            self.assertTrue(self.page.evaluate('JOY.active && !moveCount()'))
        self.page.mouse.up()

    def test_horizontal_jitter_and_diagonal(self):
        self.start()
        for x, y in ((.9, .08), (-.8, -.08)):
            self.move(x, y)
            cmd = self.page.evaluate('cmd()')
            self.assertEqual(cmd['lin'], 1500)
            self.assertGreater((cmd['ang'] - 90) * x, 0)
        self.move(.5, .5)
        self.assertTrue(self.page.evaluate('cmd().lin===1553 && cmd().ang>90'))
        with self.expect_post(STOP):
            self.page.mouse.up()

    def test_saved_low_limits_and_full_deflection(self):
        p = self.page
        p.evaluate("lsSet('rc-spdFwd','20'); lsSet('rc-spdBack','101'); loadPrefs()")
        self.start()
        for y, pwm in ((1, 1520), (-1, 1399)):
            self.move(0, y)
            self.assertEqual(p.evaluate('cmd().lin'), pwm)
            self.assertIn('低于实测档', p.locator('#joyState').inner_text())
        p.evaluate("$('#spdFwd').value=180; $('#spdBack').value=170")
        for y, pwm in ((1, 1680), (-1, 1330)):
            self.move(0, y)
            self.assertEqual(p.evaluate('cmd().lin'), pwm)
        p.mouse.up()

    def test_keyboard_takeover_and_held_key_cannot_restart(self):
        p = self.page
        p.keyboard.down('w')
        with self.expect_post(STOP):
            self.start()
        self.move(0, -.5)
        p.keyboard.down('w')  # 按住时的自动重复
        self.assertEqual(p.evaluate('cmd().lin'), 1395)
        with self.expect_post(STOP):
            p.mouse.up()
        self.assertEqual(p.evaluate('moveCount()'), 0)
        p.keyboard.up('w')
        self.start(0, .4)
        p.keyboard.down('a')
        self.assertTrue(p.evaluate('!JOY.active && cmd().lin===1500 && cmd().ang<90'))
        p.mouse.up()
        with self.expect_post(STOP):
            p.keyboard.up('a')

    def test_cancel_capture_loss_blur_and_space(self):
        p = self.page
        for event in ('pointercancel', 'lostpointercapture', 'blur', 'space'):
            with self.subTest(event=event):
                self.start(0, .4)
                with self.expect_post(STOP):
                    if event == 'space':
                        self.focus_select()
                        p.keyboard.press('Space')
                    elif event == 'blur':
                        p.evaluate("window.dispatchEvent(new Event('blur'))")
                    else:
                        p.evaluate("ev=>$('#joyBase').dispatchEvent(new PointerEvent(ev,{pointerId:JOY.id}))", event)
                self.assertTrue(p.evaluate('!JOY.active && !moveCount()'))
                p.mouse.up()

    def test_navigation_and_demo_release_input(self):
        p = self.page
        self.start(0, .4)
        with self.expect_post(STOP):
            p.evaluate("go('cam')")
        p.mouse.up()
        p.keyboard.down('w')
        with self.expect_post(STOP):
            p.evaluate("setCamSub('perc')")
        p.keyboard.up('w')
        p.evaluate("go('drive'); simShowOpen()")
        p.keyboard.down('w')
        self.assertEqual(p.evaluate('moveCount()'), 0)
        p.keyboard.up('w')

    def test_stop_with_stale_replay_clears_manual_heartbeat(self):
        p = self.page
        for source in ('keyboard', 'stick'):
            with self.subTest(source=source):
                if source == 'keyboard':
                    p.keyboard.down('w')
                else:
                    self.start(0, .4)
                p.evaluate("REC_UI.run={running:true,state:'playing'}")
                with self.expect_post(STOP), self.expect_post('/api/replay/stop'):
                    p.keyboard.press('Space')
                p.keyboard.up('w')
                p.mouse.up()
                self.assertTrue(p.evaluate('!JOY.active && !moveCount() && !Object.keys(kDown).length'))
                self.assertEqual(p.evaluate('cmd()'), {'lin': 1500, 'ang': 90})

    def test_replay_space_over_select_and_stop_button(self):
        p = self.page
        self.focus_select()
        p.evaluate("REC_UI.run={running:true,state:'playing'}")
        with self.expect_post('/api/replay/stop'), self.expect_post(STOP):
            p.keyboard.press('Space')
        p.evaluate('document.activeElement.blur()')
        p.keyboard.down('w')
        with self.expect_post(STOP), self.expect_post('/api/replay/stop'):
            p.evaluate("$('#replayBanner button.btn.danger').click()")
        self.assertEqual(p.evaluate('moveCount()'), 0)
        p.keyboard.up('w')

    def test_jog_interrupted(self):
        p = self.page
        for action in ('blur', 'pagehide', 'space', 'navigate'):
            with self.subTest(action=action):
                with self.expect_post('/api/jog'):
                    p.evaluate("jog('back')")
                with self.expect_post(STOP):
                    if action == 'space':
                        self.focus_select()
                        p.keyboard.press('Space')
                    elif action == 'navigate':
                        p.evaluate("go('cam')")
                    else:
                        p.evaluate('event=>window.dispatchEvent(new Event(event))', action)

    def test_space_cancels_replay_start_hold(self):
        p = self.page
        p.evaluate("""recOpenStart({total:1,move_total:1,gap_total:0,warnings:[]},false);
                      $('#recStartClear').checked=true; recStartClearChange();""")
        p.locator('#recStartHold').dispatch_event('pointerdown', {'pointerId': 8})
        self.assertTrue(p.evaluate('!!REC_UI.holdTimer'))
        with self.expect_post(STOP):
            p.keyboard.press('Space')
        self.assertTrue(p.evaluate('!REC_UI.holdTimer && !REC_UI.startCtx'))

    def test_late_jog_response_after_stop(self):
        p = self.page
        pending = []
        p.route('**/api/jog?*', lambda route: pending.append(route))
        with self.expect_post('/api/jog'):
            p.evaluate("() => { void jog('fwd'); }")
        with self.expect_post(STOP):
            p.evaluate("window.dispatchEvent(new Event('blur'))")
        with self.expect_post(STOP):
            pending.pop().fulfill(json={'ok': True, 'ms': 1000})
        self.assertFalse(p.evaluate('manualActive()'))

    def test_late_replay_start_cannot_restart_heartbeat(self):
        p = self.page
        pending = []
        p.route('**/api/replay/start?*', lambda route: pending.append(route))
        with self.expect_post('/api/replay/start'):
            p.evaluate("""() => {
                recOpenStart({total:1,move_total:1,gap_total:0,warnings:[]},false);
                void recStartConfirmed();
            }""")
        with self.expect_post(STOP), self.expect_post('/api/replay/stop'):
            p.keyboard.press('Space')
        with self.expect_post(STOP), self.expect_post('/api/replay/stop'):
            pending.pop().fulfill(json={'ok': True, 'running': True, 'beat_timeout': 15})
        self.assertTrue(p.evaluate('!REC_UI.startCtx && !REC_UI.beatTimer'))
        # 急停前的状态轮询在急停后才返回，不能重新给回放续期。
        p.evaluate('REC_UI.run={running:true,beat_timeout:15}; recBeatStart()')
        self.assertFalse(p.evaluate('!!REC_UI.beatTimer'))


if __name__ == '__main__':
    unittest.main()
