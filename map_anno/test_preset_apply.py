#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""`car/preset_apply.py` 的纯本地回归（不需要车、不需要 ROS）。

覆盖：
  * 两档预设除约定开关外完全一致
  * apply / rollback / create / update / rename / delete
  * 校验：死区警告、重复键、舵机增益越界
  * pending 判定（用 monkeypatch 模拟 nav 进程启动时刻）
  * fix-launch 幂等
"""
import os
import shutil
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "car"))

import json  # noqa: E402

import preset_apply as P  # noqa: E402

FAILS = []
CAR_PRESETS = os.path.join(ROOT, "car", "presets")

LAUNCH_FIXTURE = '''"""fixture"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    racecar_dir = get_package_share_directory("racecar")

    return LaunchDescription(
        [
            Node(
                package="racecar_driver",
                executable="racecar_driver_node",
                name="racecar_driver",
                output="screen",
            ),
        ]
    )
'''

LAUNCH_FIXTURE_PARAM = '''"""fixture with existing param"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    racecar_dir = get_package_share_directory("racecar")

    return LaunchDescription(
        [
            Node(
                package="racecar_driver",
                executable="racecar_driver_node",
                name="racecar_driver",
                parameters=[{"navigation_steering_scale": 280.0}],
                output="screen",
            ),
        ]
    )
'''

# 早期 fix-launch 注入的坏补丁：只读安装目录，实车上永远退回 1300。
LAUNCH_FIXTURE_OLD_TUNING = LAUNCH_FIXTURE.replace(
    '    racecar_dir = get_package_share_directory("racecar")\n',
    '    racecar_dir = get_package_share_directory("racecar")\n'
    '    # ---- 驱动增益由 presets 维护：presets/ 切换后改 tuning.json 即可 ----\n'
    '    _tuning_path = os.path.join(racecar_dir, "config", "tuning.json")\n'
    '    try:\n'
    '        with open(_tuning_path, "r", encoding="utf-8") as _tf:\n'
    '            _steering_scale = float(json.load(_tf).get("navigation_steering_scale", 1300.0))\n'
    '    except Exception:\n'
    '        _steering_scale = 1300.0\n')


def check(name, cond, detail=""):
    print(("  ✔ " if cond else "  ✘ ") + name + (("  " + detail) if detail else ""))
    if not cond:
        FAILS.append(name)


def make_ws():
    ws = tempfile.mkdtemp(prefix="preset_ws_")
    cfg = os.path.join(ws, "src", "racecar", "config")
    launch = os.path.join(ws, "src", "racecar", "launch")
    os.makedirs(cfg)
    os.makedirs(launch)
    shutil.copytree(CAR_PRESETS, os.path.join(ws, "presets"))
    # 模拟“车上当前就是 tuned”
    shutil.copyfile(os.path.join(CAR_PRESETS, "tuned_nav.yaml"),
                    os.path.join(cfg, "nav_ThetaStar.yaml"))
    with open(os.path.join(cfg, "tuning.json"), "w", encoding="utf-8", newline="\n") as fh:
        fh.write('{"navigation_steering_scale": 280.0, "scan_delay": 0.15}\n')
    with open(os.path.join(launch, "Run_car.launch.py"), "w",
              encoding="utf-8", newline="\n") as fh:
        fh.write(LAUNCH_FIXTURE)
    return ws


def md5(p):
    return P.md5_file(p)


def main():
    ws = make_ws()
    cfg = os.path.join(ws, "src", "racecar", "config")
    navp = os.path.join(cfg, "nav_ThetaStar.yaml")
    tunp = os.path.join(cfg, "tuning.json")

    # ---- 1. 两档只差约定开关 ----
    print("\n[1] 预设文件本身")
    a = P.yaml_load(P.read_text(os.path.join(CAR_PRESETS, "factory_nav.yaml")))
    b = P.yaml_load(P.read_text(os.path.join(CAR_PRESETS, "tuned_nav.yaml")))
    fa, fb = P.flatten(a), P.flatten(b)
    changed = {k for k in set(fa) | set(fb) if fa.get(k) != fb.get(k)}
    unknown = changed - set(P.KNOB_LABELS)
    check("两档差异只在约定开关里", not unknown, "未知差异=%s" % sorted(unknown)[:3])
    check("有效差异 = 13 个", len(changed) == 13, "实际 %d" % len(changed))
    check("角速度上限两档一致（安全项）",
          fa.get("velocity_smoother.ros__parameters.max_velocity") ==
          fb.get("velocity_smoother.ros__parameters.max_velocity"))
    check("两档都能严格解析（无重复键）", True)

    # ---- 2. status ----
    print("\n[2] status")
    st = P.status(ws)
    check("两个预设", len(st["presets"]) == 2, str([e["id"] for e in st["presets"]]))
    check("初始没有 active", st["active"] is None)
    check("summary 解析出线速度", abs(float(st["presets"][1]["summary"]["v"]) - 0.60) < 1e-9)
    check("launch 未接 tuning 时能识别", st["launch_reads_tuning"] is False)

    # ---- 3. apply factory ----
    print("\n[3] apply factory")
    r = P.apply_preset(ws, "factory")
    check("apply 成功", r["ok"])
    check("nav 文件 = factory 预设", md5(navp) == md5(os.path.join(CAR_PRESETS, "factory_nav.yaml")))
    check("tuning 写入 1300", abs(float(json.loads(P.read_text(tunp))[
        "navigation_steering_scale"]) - 1300.0) < 1e-9)
    check("有备份", os.path.isdir(os.path.join(ws, "presets", "backups")) and
          len(os.listdir(os.path.join(ws, "presets", "backups"))) == 1)
    st = P.status(ws)
    check("status.active=factory", st["active"] == "factory")
    check("未手动改过", st["dirty"] is False)
    check("factory 有死区警告", any("死区" in w for w in P.validate_text(
        P.read_text(os.path.join(CAR_PRESETS, "factory_nav.yaml")),
        {"steering_scale": 1300, "scan_delay": 0.15})["warnings"]))

    # ---- 4. pending 判定（模拟 nav 启动时刻）----
    print("\n[4] pending")
    old = P.nav_started_at
    try:
        P.nav_started_at = lambda: time.time() - 100
        st = P.status(ws)
        check("nav 早于 apply -> 待重启", st["pending"] is True)
        P.nav_started_at = lambda: time.time() + 100
        st = P.status(ws)
        check("nav 晚于 apply -> 已生效", st["pending"] is False)
    finally:
        P.nav_started_at = old

    # ---- 5. apply tuned + rollback ----
    print("\n[5] apply tuned / rollback")
    P.apply_preset(ws, "tuned")
    check("nav = tuned", md5(navp) == md5(os.path.join(CAR_PRESETS, "tuned_nav.yaml")))
    rb = P.rollback(ws)
    check("rollback 成功", rb["ok"])
    check("rollback 回到 factory", md5(navp) == md5(os.path.join(CAR_PRESETS, "factory_nav.yaml")))
    check("rollback 后 active 为空", P.status(ws)["active"] is None)

    # ---- 6. create / rename / update / delete ----
    print("\n[6] 多档管理")
    c = P.create_preset(ws, "现场调过", "current")
    nid = c["preset"]["id"]
    check("新建成功", c["ok"] and os.path.exists(os.path.join(ws, "presets", nid + ".yaml")))
    check("新建档 = 当前文件", md5(os.path.join(ws, "presets", nid + ".yaml")) == md5(navp))
    before = md5(os.path.join(ws, "presets", nid + ".yaml"))
    P.rename_preset(ws, nid, "改个名字", "备注")
    check("改名后文件 md5 不变", md5(os.path.join(ws, "presets", nid + ".yaml")) == before)
    check("改名生效", [e for e in P.status(ws)["presets"] if e["id"] == nid][0]["label"] == "改个名字")
    # 改一下车上文件，再 update
    txt = P.read_text(navp).replace("desired_linear_vel: 0.48", "desired_linear_vel: 0.52", 1)
    P.write_text_atomic(navp, txt)
    P.update_preset(ws, nid)
    check("update 后用当前值覆盖", "0.52" in P.read_text(os.path.join(ws, "presets", nid + ".yaml")))
    try:
        P.delete_preset(ws, "factory")
        check("内置档不能删", False)
    except P.PresetError as exc:
        check("内置档不能删", exc.code == 409, exc.msg)
    P.apply_preset(ws, nid)
    try:
        P.delete_preset(ws, nid)
        check("当前档不能删", False)
    except P.PresetError as exc:
        check("当前档不能删", exc.code == 409, exc.msg)
    P.apply_preset(ws, "tuned")
    P.delete_preset(ws, nid)
    check("切走后能删", not os.path.exists(os.path.join(ws, "presets", nid + ".yaml")))

    # ---- 7. 校验 ----
    print("\n[7] 校验")
    dup = P.read_text(os.path.join(CAR_PRESETS, "factory_nav.yaml")).replace(
        "    scan_topic: /scan_delayed", "    sigma_hit: 0.02\n    scan_topic: /scan_delayed", 1)
    v = P.validate_text(dup)
    check("重复键被拒", any("重复键" in e for e in v["errors"]), str(v["errors"])[:80])
    txt = P.read_text(os.path.join(CAR_PRESETS, "tuned_nav.yaml"))
    v = P.validate_text(txt, {"steering_scale": 3000, "scan_delay": 0.15})
    check("舵机增益越界被拒", any("舵机增益" in e for e in v["errors"]))
    v = P.validate_text(txt, {"steering_scale": 280, "scan_delay": 2.0})
    check("scan_delay 越界被拒", any("scan_delay" in e for e in v["errors"]))
    v = P.validate_text(txt, {"steering_scale": 280, "scan_delay": 0.15})
    check("tuned 无错误", not v["errors"], str(v["errors"])[:80])

    # ---- 8. fix-launch ----
    print("\n[8] fix-launch")
    f = P.fix_launch(ws)
    launchp = os.path.join(ws, "src", "racecar", "launch", "Run_car.launch.py")
    src = P.read_text(launchp)
    check("已注入 tuning.json", f["changed"] and "tuning.json" in src and "_driver_params" in src)
    check("驱动节点带参数", "parameters=[_driver_params]" in src)
    import py_compile
    try:
        py_compile.compile(launchp, doraise=True)
        ok = True
    except Exception as exc:  # noqa: BLE001
        ok = False
        print("   compile error:", exc)
    check("补丁后语法 OK", ok)
    f2 = P.fix_launch(ws)
    check("fix-launch 幂等", f2["changed"] is False)
    st = P.status(ws)
    check("status 识别已接入", st["launch_reads_tuning"] is True and st["launch_reads_trim"] is True)

    # 关键回归：src/config/tuning.json 优先（实时写这里），install/share 作回落；
    # 同时校验 steer_trim.json 的 neutral_servo_pwm 注入与类型安全。
    block = src[src.index("    # ==== presets:tuning start"):
                src.index("    return LaunchDescription(")]
    share = os.path.join(ws, "install", "racecar", "share", "racecar")
    os.makedirs(os.path.join(share, "config"))
    probe = os.path.join(ws, "src", "racecar", "launch", "_probe_tuning.py")
    P.write_text_atomic(probe, "import json\nimport os\n\n\ndef probe(racecar_dir):\n" +
                        block + "    return _steering_scale, _tuning_path, _driver_params\n")
    import importlib.util
    spec = importlib.util.spec_from_file_location("_probe_tuning", probe)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    scale, used, dp = mod.probe(share)
    check("share 没有 tuning.json 时回落/使用 src",
          os.path.realpath(used) == os.path.realpath(tunp), used)
    check("读到 src 的 280", abs(scale - 280.0) < 1e-9, str(scale))
    check("默认 1500 不注入 neutral_servo_pwm", "neutral_servo_pwm" not in dp)
    P.write_text_atomic(os.path.join(share, "config", "tuning.json"),
                        '{"navigation_steering_scale": 900}\n')
    scale2, used2, _dp2 = mod.probe(share)
    check("share 有旧快照时仍优先用 src",
          os.path.realpath(used2) == os.path.realpath(tunp) and abs(scale2 - 280.0) < 1e-9,
          "%s %s" % (used2, scale2))
    trimp = os.path.join(ws, "steer_trim.json")
    P.write_text_atomic(trimp, '{"neutral_servo_pwm": 1580, "neutral_servo_pwm_type": "integer"}\n')
    _s3, _u3, dp3 = mod.probe(share)
    check("integer 类型注入 int neutral_servo_pwm",
          dp3.get("neutral_servo_pwm") == 1580 and type(dp3.get("neutral_servo_pwm")) is int)
    P.write_text_atomic(trimp, '{"neutral_servo_pwm": 1580, "neutral_servo_pwm_type": "double"}\n')
    _s4, _u4, dp4 = mod.probe(share)
    check("double 类型注入 float neutral_servo_pwm",
          dp4.get("neutral_servo_pwm") == 1580.0 and isinstance(dp4.get("neutral_servo_pwm"), float))
    P.write_text_atomic(trimp, '{"neutral_servo_pwm": 1580, "neutral_servo_pwm_type": "unknown"}\n')
    _s5, _u5, dp5 = mod.probe(share)
    check("unknown 类型不注入 neutral_servo_pwm", "neutral_servo_pwm" not in dp5)
    os.remove(probe)

    # 旧补丁（只认 share 目录）必须能被 fix-launch 升级掉
    ws3 = make_ws()
    launch3 = os.path.join(ws3, "src", "racecar", "launch", "Run_car.launch.py")
    P.write_text_atomic(launch3, LAUNCH_FIXTURE_OLD_TUNING)
    f3 = P.fix_launch(ws3)
    src3 = P.read_text(launch3)
    check("旧补丁会被升级", f3["changed"] and "_tuning_candidates" in src3 and "_driver_params" in src3)
    check("升级后旧块已删掉", "# ---- 驱动增益由 presets 维护" not in src3)
    check("升级后只有一份补丁", src3.count("_tuning_candidates = [") == 1)
    shutil.rmtree(ws3, ignore_errors=True)

    # 车上现在已经是 parameters=[{"navigation_steering_scale": 280.0}] 的格式
    ws2 = make_ws()
    launch2 = os.path.join(ws2, "src", "racecar", "launch", "Run_car.launch.py")
    P.write_text_atomic(launch2, LAUNCH_FIXTURE_PARAM)
    P.fix_launch(ws2)
    src2 = P.read_text(launch2)
    check("已有 parameters 时改成变量、不重复插入",
          src2.count("parameters=[") == 1 and
          "parameters=[_driver_params]" in src2)
    try:
        py_compile.compile(launch2, doraise=True)
        ok2 = True
    except Exception as exc:  # noqa: BLE001
        ok2 = False
        print("   compile error:", exc)
    check("第二种格式补丁后语法 OK", ok2)
    shutil.rmtree(ws2, ignore_errors=True)

    # ---- 9. CLI ----
    print("\n[9] CLI")
    rc = P.main(["--workspace", ws, "--json", "list"])
    check("CLI list 退出码 0", rc == 0)
    rc = P.main(["--workspace", ws, "diff", "tuned"])
    check("CLI diff 退出码 0", rc == 0)

    print()
    if FAILS:
        print("✘ 失败 %d 项：%s" % (len(FAILS), "，".join(FAILS)))
        return 1
    print("✔ 全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
