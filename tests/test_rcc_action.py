import argparse
import json
import os
import tempfile
import unittest
from unittest import mock

from rcc import actions, compose
from rcc.commands import action


class FakeClient:
    """只记录调用并返回预设值；绝不访问网络或实车。"""

    base = "http://fake-racecar.local:8088"

    def __init__(self, get_routes=None, post_routes=None, json_routes=None):
        self.get_routes = get_routes or {}
        self.post_routes = post_routes or {}
        self.json_routes = json_routes or {}
        self.calls = []

    def _next(self, method, path, params=None, body=None):
        self.calls.append((method, path, params or {}, body))
        routes = ({("GET"): self.get_routes, ("POST"): self.post_routes,
                   ("POST_JSON"): self.json_routes})[method]
        if path not in routes:
            raise AssertionError("unexpected fake call %s %s" % (method, path))
        item = routes[path]
        if callable(item):
            return item(params or {}, body)
        if isinstance(item, list):
            if not item:
                raise AssertionError("fake route exhausted: %s %s" % (method, path))
            value = item.pop(0)
        else:
            value = item
        if isinstance(value, Exception):
            raise value
        return value

    def get(self, path, **params):
        return self._next("GET", path, params)

    def post(self, path, **params):
        return self._next("POST", path, params)

    def post_json(self, path, body, **params):
        return self._next("POST_JSON", path, params, body)

    def count(self, method, path):
        return sum(1 for m, p, _, _ in self.calls if m == method and p == path)


class FakeCtx:
    def __init__(self, client, dry_run=False, confirm_result=True, confirm_exc=None):
        self.client = client
        self.dry_run = dry_run
        self.json = False
        self.verbose = False
        self.confirm_result = confirm_result
        self.confirm_exc = confirm_exc
        self.confirms = []
        self.emitted = []

    def emit(self, data):
        self.emitted.append(data)

    def confirm(self, message):
        self.confirms.append(message)
        if self.confirm_exc is not None:
            raise self.confirm_exc
        return self.confirm_result


DOC = {
    "version": 1, "name": "demo", "duration": 1.5,
    "blocks": [
        {"id": 1, "gap": 0, "speed": 60, "steer": 0, "dur": 0.8},
        {"id": 2, "gap": 0.4, "speed": 50, "steer": -20, "dur": 0.7},
    ],
    "raw": [[0.8, 60, 0], [0.4, 0, 0], [0.7, 50, -20]],
    "notes": "测试",
    "drop_jitter": True,
    "warnings": [],
}
PRE_OK = {
    "ok": True, "doc_ok": True, "hw_ok": True, "msg": "可以回放",
    "from": 1, "to": 2, "blocks": 2, "total": 1.2, "scale": 1.0,
    "warnings": [], "conflicts": [], "steps": [{"kind": "move", "block": 1, "dur": 0.8}],
}
STATUS_DONE = {"ok": True, "running": False, "state": "done", "reason": "完成",
               "name": "demo", "elapsed": 1.2, "total": 1.2, "progress": 1.0}


def make_args(**kwargs):
    base = dict(action_cmd=None)
    base.update(kwargs)
    return argparse.Namespace(**base)


class ParserTests(unittest.TestCase):
    def build(self):
        root = argparse.ArgumentParser()
        subs = root.add_subparsers(dest="command")
        action.register(subs)
        return root

    def test_register_all_subcommands_and_compose(self):
        root = self.build()
        expected = {"list", "show", "record", "save", "preview", "check",
                    "run", "status", "pause", "resume", "stop", "import",
                    "export", "compose"}
        for cmd in expected:
            args = root.parse_args(["action", cmd, *self.sample_argv(cmd)])
            self.assertEqual(args.command, "action")
            self.assertEqual(args.action_cmd, cmd)
            self.assertTrue(callable(args.handler))

    @staticmethod
    def sample_argv(cmd):
        return {
            "show": ["demo"], "record": ["demo"], "save": ["demo", "--file", "x.json"],
            "preview": ["demo"], "check": ["demo"], "run": ["demo"],
            "import": ["x.json"], "export": ["demo"], "compose": ["plan.json"],
        }.get(cmd, [])

    def test_replay_flags_parse(self):
        args = self.build().parse_args([
            "action", "run", "demo", "--from", "1", "--to", "2", "--scale", "0.5",
            "--keep-jitter", "--include-gap", "--on-block", "abort", "--beat", "5",
        ])
        self.assertEqual((args.from_block, args.to_block, args.scale), (1, 2, 0.5))
        self.assertFalse(args.drop_jitter)
        self.assertTrue(args.include_gap)
        self.assertEqual(args.on_block, "abort")
        self.assertEqual(args.beat, 5.0)
        self.assertIs(args.handler, action.run)

    def test_compose_registered_on_action_subparsers(self):
        args = self.build().parse_args(["action", "compose", "plan.json", "--out", "o.json"])
        self.assertIs(args.handler, compose.run)
        self.assertEqual(args.plan.name, "plan.json")


class ActionsUnitTests(unittest.TestCase):
    def test_validate_blocks_neutral_becomes_gap_and_clamps(self):
        blocks, warns, err = actions.validate_blocks([
            {"speed": 60, "steer": 0, "dur": 0.5, "gap": 0},
            {"speed": 0, "steer": 0, "dur": 0.3, "gap": 0.1},
            {"speed": 999, "steer": 99, "dur": 40, "gap": 0},
        ])
        self.assertIsNone(err)
        self.assertEqual(blocks[0]["dur"], 0.5)
        self.assertEqual(blocks[1]["gap"], 0.4)
        self.assertEqual(blocks[1]["speed"], actions.SPEED_MAX)
        self.assertEqual(blocks[1]["steer"], actions.STEER_LIMIT)
        self.assertTrue(any("已修正" in w for w in warns))
        # validate_blocks 会把超长时长夹到 30s，不会自动拆分
        self.assertEqual(len(blocks), 2)
        self.assertEqual(blocks[1]["dur"], actions.MAX_BLOCK_SEC)
        self.assertEqual(blocks[1]["gap"], 0.4)

    def test_legacy_raw_rebuilds_blocks(self):
        doc = actions.parse_document({
            "name": "old", "raw": [[0.5, 60, 0], [0.3, 0, 0], [0.4, -50, 10]],
        })
        self.assertEqual(doc["version"], 1)
        self.assertTrue(doc["legacy_converted"])
        self.assertEqual(len(doc["blocks"]), 2)
        self.assertEqual(doc["blocks"][0]["speed"], 60)
        self.assertEqual(doc["blocks"][1]["gap"], 0.3)
        self.assertEqual(doc["blocks"][1]["speed"], -50)

    def test_legacy_samples_with_raw_pwm_and_angle(self):
        doc = actions.parse_document({
            "name": "old-samples",
            "samples": [[0.0, 1560, 90], [0.5, 1560, 90],
                        [0.8, 1440, 110], [1.2, 1500, 90]],
        })
        self.assertTrue(doc["legacy_converted"])
        self.assertEqual([b["speed"] for b in doc["blocks"]], [60, -60])
        self.assertEqual(doc["blocks"][1]["steer"], 20.0)
        self.assertAlmostEqual(doc["blocks"][0]["dur"], 0.8)
        self.assertAlmostEqual(doc["blocks"][1]["dur"], 0.4)

    def test_legacy_block_aliases_and_plain_array(self):
        doc = actions.parse_document([
            {"lin": 1560, "ang": 90, "duration": 0.6, "pause": 0.2},
        ])
        self.assertEqual(doc["blocks"][0]["speed"], 60)
        self.assertEqual(doc["blocks"][0]["steer"], 0.0)
        self.assertEqual(doc["blocks"][0]["dur"], 0.6)
        self.assertEqual(doc["blocks"][0]["gap"], 0.2)

    def test_timeline_scale_range_jitter(self):
        blocks = actions.validate_blocks(DOC["blocks"])[0]
        run = actions.filter_jitter(blocks)
        summ = actions.timeline_summary(run, 1, 2, 0.5, include_first_gap=False)
        self.assertEqual(summ["from"], 1)
        self.assertEqual(summ["to"], 2)
        self.assertEqual(summ["total"], 0.95)
        self.assertEqual(summ["scale"], 0.5)
        # 第 2 段 gap 0.4 仍在，第一段 gap 被跳过
        self.assertEqual([s["kind"] for s in summ["steps"]], ["move", "gap", "move"])
        # 短动作/短停顿被标记跳过或清零
        jit = actions.filter_jitter([
            {"speed": 60, "steer": 0, "dur": 0.05, "gap": 0.1},
            {"speed": 60, "steer": 0, "dur": 0.5, "gap": 0.1},
        ])
        self.assertTrue(jit[0].get("_skip"))
        self.assertEqual(jit[0]["gap"], 0.0)

    def test_parse_document_rejects_bad_input(self):
        with self.assertRaises(ValueError):
            actions.parse_document("nope")
        with self.assertRaises(ValueError):
            actions.parse_document({"blocks": [{"speed": "x"}]})
        with self.assertRaises(ValueError):
            actions.parse_document({"blocks": [{"speed": 0, "steer": 0, "dur": 1}]})


class ActionCommandTests(unittest.TestCase):
    def test_list_and_show(self):
        client = FakeClient(get_routes={
            "/api/recordings": {"ok": True, "dir": "/r", "items": [{"name": "demo"}]},
            "/api/recording": {"ok": True, "recording": dict(DOC)},
        })
        ctx = FakeCtx(client)
        self.assertEqual(action.run(ctx, make_args(action_cmd="list")), 0)
        self.assertEqual(ctx.emitted[-1]["count"], 1)

        args = make_args(action_cmd="show", name="demo", raw=False)
        self.assertEqual(action.run(ctx, args), 0)
        rec = ctx.emitted[-1]["recording"]
        self.assertNotIn("raw", rec)
        self.assertEqual(ctx.emitted[-1]["summary"]["blocks"], 2)

        args = make_args(action_cmd="show", name="demo", raw=True)
        ctx = FakeCtx(client)
        self.assertEqual(action.run(ctx, args), 0)
        self.assertIn("raw", ctx.emitted[-1]["recording"])

    def test_show_legacy_derives_blocks(self):
        client = FakeClient(get_routes={
            "/api/recording": {"ok": True, "recording": {
                "name": "old", "raw": [[0.5, 60, 0], [0.3, 0, 0], [0.4, -50, 10]]}},
        })
        ctx = FakeCtx(client)
        self.assertEqual(action.run(ctx, make_args(action_cmd="show", name="old", raw=False)), 0)
        self.assertEqual(len(ctx.emitted[-1]["recording"]["blocks"]), 2)

    def test_preview_uses_plan_and_passes_range_scale_jitter(self):
        client = FakeClient(
            get_routes={"/api/recording": {"ok": True, "recording": dict(DOC)}},
            json_routes={"/api/replay/plan": {"ok": True, "doc_ok": True, "total": 0.5,
                                               "from": 1, "to": 2, "steps": [{"kind": "move"}]}},
        )
        ctx = FakeCtx(client)
        args = make_args(action_cmd="preview", name="demo", from_block=1, to_block=2,
                         scale=0.5, drop_jitter=False, jitter=None, include_gap=True)
        self.assertEqual(action.run(ctx, args), 0)
        method, path, params, body = client.calls[-1]
        self.assertEqual((method, path), ("POST_JSON", "/api/replay/plan"))
        self.assertEqual(params, {"from": "1", "to": "2", "scale": "0.5",
                                  "drop_jitter": "0", "include_gap": "1"})
        self.assertEqual(len(body["blocks"]), 2)
        self.assertEqual(ctx.emitted[-1]["total"], 0.5)

    def test_preview_rejects_bad_range_and_scale(self):
        client = FakeClient()
        ctx = FakeCtx(client)
        with self.assertRaises(ValueError):
            action.run(ctx, make_args(action_cmd="preview", name="demo", from_block=3,
                                      to_block=2, scale=None, drop_jitter=None,
                                      jitter=None, include_gap=False))
        with self.assertRaises(ValueError):
            action.run(ctx, make_args(action_cmd="preview", name="demo", from_block=None,
                                      to_block=None, scale=3.0, drop_jitter=None,
                                      jitter=None, include_gap=False))
        self.assertEqual(client.calls, [])

    def test_check_returns_nonzero_without_raising(self):
        client = FakeClient(get_routes={
            "/api/replay/preflight": {"ok": False, "doc_ok": True, "msg": "前方有障碍",
                                      "warnings": ["近"], "conflicts": []},
        })
        ctx = FakeCtx(client)
        args = make_args(action_cmd="check", name="demo", from_block=1, to_block=2,
                         scale=None, drop_jitter=None, jitter=None, include_gap=False)
        self.assertEqual(action.run(ctx, args), 1)
        self.assertFalse(ctx.emitted[-1]["ok"])
        self.assertEqual(ctx.emitted[-1]["msg"], "前方有障碍")

    def test_run_dry_run_preflights_without_confirm_or_start(self):
        client = FakeClient(get_routes={"/api/replay/preflight": dict(PRE_OK)})
        ctx = FakeCtx(client, dry_run=True)
        args = make_args(action_cmd="run", name="demo", from_block=1, to_block=2,
                         scale=0.5, drop_jitter=True, jitter=None, include_gap=False,
                         on_block="pause", beat=15.0, heartbeat_interval=1.0, poll_interval=0.5)
        self.assertEqual(action.run(ctx, args), 0)
        self.assertEqual(ctx.emitted[-1]["dry_run"], True)
        self.assertEqual(ctx.confirms, [])
        self.assertEqual(client.count("POST", "/api/replay/start"), 0)
        self.assertEqual(client.calls[0][1], "/api/replay/preflight")
        self.assertEqual(client.calls[0][2]["scale"], "0.5")

    def test_run_refuses_failed_preflight(self):
        pre = dict(PRE_OK, ok=False, msg="激光不新鲜")
        client = FakeClient(get_routes={"/api/replay/preflight": pre})
        ctx = FakeCtx(client)
        args = make_args(action_cmd="run", name="demo", from_block=None, to_block=None,
                         scale=None, drop_jitter=None, jitter=None, include_gap=False,
                         on_block=None, beat=None, heartbeat_interval=1.0, poll_interval=0.5)
        with self.assertRaises(RuntimeError):
            action.run(ctx, args)
        self.assertEqual(ctx.confirms, [])
        self.assertEqual(client.count("POST", "/api/replay/start"), 0)

    def test_run_confirm_start_heartbeat_and_finish(self):
        client = FakeClient(
            get_routes={
                "/api/replay/preflight": dict(PRE_OK),
                "/api/replay/status": [
                    {"ok": True, "running": True, "state": "playing", "progress": 0.2},
                    dict(STATUS_DONE),
                ],
            },
            post_routes={
                "/api/replay/start": {"ok": True, "total": 1.2},
                "/api/replay/beat": {"ok": True},
            },
        )
        ctx = FakeCtx(client)
        args = make_args(action_cmd="run", name="demo", from_block=1, to_block=2,
                         scale=0.5, drop_jitter=False, jitter=None, include_gap=True,
                         on_block="abort", beat=15.0, heartbeat_interval=1.0, poll_interval=0.01)
        with mock.patch("rcc.commands.action.time.sleep"):
            self.assertEqual(action.run(ctx, args), 0)
        self.assertEqual(len(ctx.confirms), 1)
        self.assertEqual(client.count("POST", "/api/replay/start"), 1)
        self.assertEqual(client.count("POST", "/api/replay/beat"), 1)
        params = [c for c in client.calls if c[0] == "POST" and c[1] == "/api/replay/start"][0][2]
        self.assertEqual(params["from"], "1")
        self.assertEqual(params["to"], "2")
        self.assertEqual(params["scale"], "0.5")
        self.assertEqual(params["drop_jitter"], "0")
        self.assertEqual(params["include_gap"], "1")
        self.assertEqual(params["on_block"], "abort")
        self.assertEqual(params["beat"], "15.0")
        self.assertTrue(ctx.emitted[-1]["ok"])
        self.assertEqual(ctx.emitted[-1]["state"], "done")

    def test_run_ctrl_c_stops_once_and_returns_130(self):
        client = FakeClient(
            get_routes={
                "/api/replay/preflight": dict(PRE_OK),
                "/api/replay/status": {"ok": True, "running": True, "state": "playing"},
            },
            post_routes={
                "/api/replay/start": {"ok": True},
                "/api/replay/beat": {"ok": True},
                "/api/replay/stop": {"ok": True},
            },
        )
        ctx = FakeCtx(client)
        args = make_args(action_cmd="run", name="demo", from_block=None, to_block=None,
                         scale=None, drop_jitter=None, jitter=None, include_gap=False,
                         on_block=None, beat=None, heartbeat_interval=1.0, poll_interval=0.5)
        with mock.patch("rcc.commands.action.time.sleep", side_effect=KeyboardInterrupt):
            self.assertEqual(action.run(ctx, args), 130)
        self.assertEqual(client.count("POST", "/api/replay/start"), 1)
        self.assertEqual(client.count("POST", "/api/replay/stop"), 1)
        self.assertTrue(ctx.emitted[-1]["interrupted"])

    def test_run_never_retries_start_on_error(self):
        client = FakeClient(
            get_routes={"/api/replay/preflight": dict(PRE_OK)},
            post_routes={
                "/api/replay/start": RuntimeError("连接断开"),
                "/api/replay/stop": {"ok": True},
            },
        )
        ctx = FakeCtx(client)
        args = make_args(action_cmd="run", name="demo", from_block=None, to_block=None,
                         scale=None, drop_jitter=None, jitter=None, include_gap=False,
                         on_block=None, beat=None, heartbeat_interval=1.0, poll_interval=0.5)
        with self.assertRaises(RuntimeError):
            action.run(ctx, args)
        self.assertEqual(client.count("POST", "/api/replay/start"), 1)
        self.assertLessEqual(client.count("POST", "/api/replay/stop"), 1)

    def test_run_status_error_attempts_stop_once(self):
        client = FakeClient(
            get_routes={
                "/api/replay/preflight": dict(PRE_OK),
                "/api/replay/status": RuntimeError("断线"),
            },
            post_routes={
                "/api/replay/start": {"ok": True},
                "/api/replay/stop": {"ok": True},
            },
        )
        ctx = FakeCtx(client)
        args = make_args(action_cmd="run", name="demo", from_block=None, to_block=None,
                         scale=None, drop_jitter=None, jitter=None, include_gap=False,
                         on_block=None, beat=None, heartbeat_interval=1.0, poll_interval=0.5)
        with self.assertRaises(RuntimeError):
            action.run(ctx, args)
        self.assertEqual(client.count("POST", "/api/replay/start"), 1)
        self.assertEqual(client.count("POST", "/api/replay/stop"), 1)

    def test_run_aborted_returns_nonzero(self):
        client = FakeClient(
            get_routes={
                "/api/replay/preflight": dict(PRE_OK),
                "/api/replay/status": {"ok": True, "running": False,
                                       "state": "aborted", "reason": "避障暂停超时"},
            },
            post_routes={"/api/replay/start": {"ok": True}},
        )
        ctx = FakeCtx(client)
        args = make_args(action_cmd="run", name="demo", from_block=None, to_block=None,
                         scale=None, drop_jitter=None, jitter=None, include_gap=False,
                         on_block=None, beat=None, heartbeat_interval=1.0, poll_interval=0.5)
        self.assertEqual(action.run(ctx, args), 1)
        self.assertFalse(ctx.emitted[-1]["ok"])

    def test_confirm_cancel_prevents_start(self):
        client = FakeClient(get_routes={"/api/replay/preflight": dict(PRE_OK)})
        ctx = FakeCtx(client, confirm_exc=RuntimeError("操作已取消"))
        args = make_args(action_cmd="run", name="demo", from_block=None, to_block=None,
                         scale=None, drop_jitter=None, jitter=None, include_gap=False,
                         on_block=None, beat=None, heartbeat_interval=1.0, poll_interval=0.5)
        with self.assertRaises(RuntimeError):
            action.run(ctx, args)
        self.assertEqual(client.count("POST", "/api/replay/start"), 0)

    def test_pause_resume_stop(self):
        client = FakeClient(post_routes={
            "/api/replay/pause": {"ok": True, "state": "paused_user"},
            "/api/replay/resume": {"ok": True, "state": "playing"},
            "/api/replay/stop": {"ok": True, "running": False},
        })
        ctx = FakeCtx(client)
        self.assertEqual(action.run(ctx, make_args(action_cmd="pause")), 0)
        self.assertEqual(action.run(ctx, make_args(action_cmd="stop")), 0)
        # 继续需要确认
        self.assertEqual(action.run(ctx, make_args(action_cmd="resume")), 0)
        self.assertEqual(len(ctx.confirms), 1)
        self.assertEqual(client.count("POST", "/api/replay/get_dummy"), 0)
        self.assertEqual(client.count("POST", "/api/replay/pause"), 1)
        self.assertEqual(client.count("POST", "/api/replay/resume"), 1)
        self.assertEqual(client.count("POST", "/api/replay/stop"), 1)

    def test_resume_dry_run_and_cancel_do_not_post(self):
        client = FakeClient()
        ctx = FakeCtx(client, dry_run=True)
        self.assertEqual(action.run(ctx, make_args(action_cmd="resume")), 0)
        self.assertEqual(ctx.confirms, [])
        self.assertEqual(client.calls, [])
        ctx = FakeCtx(client, confirm_exc=RuntimeError("操作已取消"))
        with self.assertRaises(RuntimeError):
            action.run(ctx, make_args(action_cmd="resume"))
        self.assertEqual(client.calls, [])

    def test_status_with_record(self):
        client = FakeClient(get_routes={
            "/api/replay/status": {"ok": True, "running": False, "state": "idle"},
            "/api/record/status": {"ok": True, "running": False, "samples": 0},
        })
        ctx = FakeCtx(client)
        self.assertEqual(action.run(ctx, make_args(action_cmd="status", record=True)), 0)
        self.assertIn("record", ctx.emitted[-1])
        self.assertEqual(ctx.emitted[-1]["state"], "idle")

    def test_record_start_stop_and_dry_run(self):
        client = FakeClient(
            get_routes={"/api/record/status": {"ok": True, "running": False}},
            post_routes={
                "/api/record/start": {"ok": True, "name": "rec1"},
                "/api/record/stop": {"ok": True, "name": "rec1", "blocks": 2},
            },
        )
        ctx = FakeCtx(client)
        args = make_args(action_cmd="record", name="rec1", record_stop=False, wait=False,
                         poll_interval=1.0, timeout=0.0)
        self.assertEqual(action.run(ctx, args), 0)
        self.assertEqual(ctx.emitted[-1]["name"], "rec1")
        self.assertEqual(action.run(ctx, make_args(action_cmd="record", name=None,
                                                   record_stop=True, wait=False,
                                                   poll_interval=1.0, timeout=0.0)), 0)
        self.assertEqual(client.count("POST", "/api/record/start"), 1)
        self.assertEqual(client.count("POST", "/api/record/stop"), 1)
        dry = FakeCtx(FakeClient(), dry_run=True)
        self.assertEqual(action.run(dry, make_args(action_cmd="record", name="x",
                                                   record_stop=False, wait=False,
                                                   poll_interval=1.0, timeout=0.0)), 0)
        self.assertEqual(dry.client.calls, [])

    def test_record_wait_finishes_and_saves(self):
        client = FakeClient(
            get_routes={"/api/record/status": [
                {"ok": True, "running": True, "name": "rec1"},
                {"ok": True, "running": False, "auto_stopped": True, "name": "rec1"},
            ]},
            post_routes={
                "/api/record/start": {"ok": True, "name": "rec1"},
                "/api/record/stop": {"ok": True, "name": "rec1", "blocks": 2},
            },
        )
        ctx = FakeCtx(client)
        args = make_args(action_cmd="record", name="rec1", record_stop=False, wait=True,
                         poll_interval=0.01, timeout=0.0)
        with mock.patch("rcc.commands.action.time.sleep"):
            self.assertEqual(action.run(ctx, args), 0)
        self.assertEqual(client.count("POST", "/api/record/stop"), 1)
        self.assertTrue(ctx.emitted[-1]["waiting"])

    def test_record_wait_ctrl_c_stops_and_returns_130(self):
        client = FakeClient(
            get_routes={"/api/record/status": {"ok": True, "running": True}},
            post_routes={
                "/api/record/start": {"ok": True, "name": "rec1"},
                "/api/record/stop": {"ok": True, "name": "rec1"},
            },
        )
        ctx = FakeCtx(client)
        args = make_args(action_cmd="record", name="rec1", record_stop=False, wait=True,
                         poll_interval=0.01, timeout=0.0)
        with mock.patch("rcc.commands.action.time.sleep", side_effect=KeyboardInterrupt):
            self.assertEqual(action.run(ctx, args), 130)
        self.assertEqual(client.count("POST", "/api/record/stop"), 1)
        self.assertTrue(ctx.emitted[-1]["interrupted"])

    def test_save_legacy_file_posts_blocks_and_preserves_notes(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "old.json")
            with open(path, "w", encoding="utf-8") as fh:
                json.dump({"raw": [[0.5, 60, 0], [0.3, 0, 0], [0.4, -50, 10]]}, fh)
            client = FakeClient(
                get_routes={"/api/recording": {"ok": True, "recording": {"name": "demo",
                                                                        "notes": "原备注"}}},
                json_routes={"/api/recording/save": {"ok": True, "name": "demo", "blocks": []}},
            )
            ctx = FakeCtx(client)
            args = make_args(action_cmd="save", name="demo", file=path, notes=None)
            self.assertEqual(action.run(ctx, args), 0)
            method, call_path, params, body = client.calls[-1]
            self.assertEqual((method, call_path), ("POST_JSON", "/api/recording/save"))
            self.assertEqual(params, {"name": "demo"})
            self.assertEqual(body["notes"], "原备注")
            self.assertEqual(len(body["blocks"]), 2)

    def test_save_dry_run_does_not_post(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "blocks.json")
            with open(path, "w", encoding="utf-8") as fh:
                json.dump([{"speed": 60, "steer": 0, "dur": 0.5, "gap": 0}], fh)
            client = FakeClient()
            ctx = FakeCtx(client, dry_run=True)
            args = make_args(action_cmd="save", name="demo", file=path, notes="新备注")
            self.assertEqual(action.run(ctx, args), 0)
            self.assertEqual(client.calls, [])
            self.assertTrue(ctx.emitted[-1]["dry_run"])

    def test_import_legacy_writes_out_and_saves(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = os.path.join(tmp, "legacy.json")
            out = os.path.join(tmp, "modern.json")
            with open(src, "w", encoding="utf-8") as fh:
                json.dump({"name": "old", "notes": "来自旧文件",
                           "raw": [[0.5, 60, 0], [0.3, 0, 0], [0.4, -50, 10]]}, fh)
            client = FakeClient(json_routes={
                "/api/recording/save": {"ok": True, "name": "demo"},
            })
            ctx = FakeCtx(client)
            args = make_args(action_cmd="import", file=src, name="demo", notes=None, out=out)
            self.assertEqual(action.run(ctx, args), 0)
            self.assertTrue(os.path.isfile(out))
            with open(out, encoding="utf-8") as fh:
                doc = json.load(fh)
            self.assertEqual(doc["version"], 1)
            self.assertEqual(len(doc["blocks"]), 2)
            self.assertTrue(doc["legacy_converted"])
            body = [c for c in client.calls if c[0] == "POST_JSON"][0][3]
            self.assertEqual(body["notes"], "来自旧文件")
            self.assertEqual(len(body["blocks"]), 2)

    def test_import_without_destination_emits_document_and_dry_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = os.path.join(tmp, "blocks.json")
            out = os.path.join(tmp, "out.json")
            with open(src, "w", encoding="utf-8") as fh:
                json.dump([{"speed": 60, "steer": 0, "dur": 0.5, "gap": 0}], fh)
            ctx = FakeCtx(FakeClient())
            args = make_args(action_cmd="import", file=src, name=None, notes=None, out=None)
            self.assertEqual(action.run(ctx, args), 0)
            self.assertEqual(ctx.emitted[-1]["doc"]["blocks"][0]["speed"], 60)
            ctx2 = FakeCtx(FakeClient(), dry_run=True)
            args2 = make_args(action_cmd="import", file=src, name=None, notes=None, out=out)
            self.assertEqual(action.run(ctx2, args2), 0)
            self.assertFalse(os.path.exists(out))
            self.assertIn("would_write", ctx2.emitted[-1])

    def test_export_writes_modern_json_and_respects_no_raw_and_dry_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = os.path.join(tmp, "demo.json")
            client = FakeClient(get_routes={"/api/recording": {"ok": True,
                                                               "recording": dict(DOC)}})
            ctx = FakeCtx(client)
            args = make_args(action_cmd="export", name="demo", out=out, no_raw=False)
            self.assertEqual(action.run(ctx, args), 0)
            with open(out, encoding="utf-8") as fh:
                doc = json.load(fh)
            self.assertEqual(doc["name"], "demo")
            self.assertIn("raw", doc)
            self.assertEqual(ctx.emitted[-1]["path"], os.path.abspath(out))

            out2 = os.path.join(tmp, "noraw.json")
            ctx2 = FakeCtx(client)
            self.assertEqual(action.run(ctx2, make_args(action_cmd="export", name="demo",
                                                        out=out2, no_raw=True)), 0)
            with open(out2, encoding="utf-8") as fh:
                self.assertNotIn("raw", json.load(fh))

            out3 = os.path.join(tmp, "dry.json")
            ctx3 = FakeCtx(client, dry_run=True)
            self.assertEqual(action.run(ctx3, make_args(action_cmd="export", name="demo",
                                                        out=out3, no_raw=False)), 0)
            self.assertFalse(os.path.exists(out3))
            self.assertIn("would_write", ctx3.emitted[-1])

            ctx4 = FakeCtx(client)
            self.assertEqual(action.run(ctx4, make_args(action_cmd="export", name="demo",
                                                        out="-", no_raw=False)), 0)
            self.assertEqual(ctx4.emitted[-1]["doc"]["name"], "demo")


if __name__ == "__main__":
    unittest.main()
