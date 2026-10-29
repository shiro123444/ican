import json
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "car"))
import nav_steer_comp as N


def cfg(**kw):
    d = dict(N.DEFAULTS)
    d.update(kw)
    return N.normalize(d)


# 1) 默认关闭 -> 原样透传
c0 = dict(N.DEFAULTS)
assert N.apply(0.5, 280, c0) == 0.5
assert N.apply(-1.1, 280, c0) == -1.1
print("OK 1: disabled = pass-through")

# 2) 左右增益：306 / 215，scale=280
c = cfg(enabled=True)
assert abs(N.apply(1.0, 280, c) - 306.0 / 280.0) < 1e-9
assert abs(N.apply(-1.0, 280, c) + 215.0 / 280.0) < 1e-9
assert abs(N.apply(0.0, 280, c)) < 1e-12
print("OK 2: left/right gain applied")

# 3) 右舵上限：z=-3 时夹到 -300 PWM
c = cfg(enabled=True, right_max_pwm=300)
assert abs(N.apply(-3.0, 280, c) + 300.0 / 280.0) < 1e-9
# 左舵上限：z=+3 时夹到 +400 PWM
c = cfg(enabled=True, left_max_pwm=400)
assert abs(N.apply(3.0, 280, c) - 400.0 / 280.0) < 1e-9
print("OK 3: per-side max clamps")

# 4) 中位偏置：z=0 输出 offset/scale
c = cfg(enabled=True, center_offset_pwm=-10)
assert abs(N.apply(0.0, 280, c) - (-10.0 / 280.0)) < 1e-9
print("OK 4: center offset")

# 5) scale=1300 也按同样物理 PWM 输出
c = cfg(enabled=True)
assert abs(N.apply(1.0, 1300, c) - 306.0 / 1300.0) < 1e-9
assert abs(N.apply(-1.0, 1300, c) + 215.0 / 1300.0) < 1e-9
print("OK 5: independent of driver scale")

# 6) 非法 scale / 非有限 z -> 安全值
assert N.apply(0.5, 0, c) == 0.5
assert N.apply(0.5, None, c) == 0.5
assert N.apply(float("nan"), 280, c) == 0.0
assert N.apply(float("inf"), 280, c) == 0.0
print("OK 6: invalid scale / non-finite z")

# 7) 配置校验
for bad in ({"left_pwm_per_rad_s": "abc"},
            {"left_pwm_per_rad_s": 0},
            {"right_max_pwm": 999},
            {"center_offset_pwm": 500}):
    try:
        N.normalize({**N.DEFAULTS, **bad})
    except ValueError:
        pass
    else:
        raise AssertionError("should reject %r" % bad)
print("OK 7: invalid config rejected")

# 8) 落盘 / 重载 / 损坏文件 -> 默认关闭
tmp = tempfile.mkdtemp()
p = os.path.join(tmp, "nav_steer_comp.json")
saved = N.save_config(p, {"enabled": True, "left_pwm_per_rad_s": 300,
                          "right_pwm_per_rad_s": 210,
                          "left_max_pwm": 390, "right_max_pwm": 280})
assert saved["enabled"] is True and os.path.exists(p)
assert not os.path.exists(p + ".tmp")
c2, err = N.load_config(p)
assert err is None and c2["left_pwm_per_rad_s"] == 300
with open(p, "w", encoding="utf-8") as f:
    f.write("{broken")
c3, err3 = N.load_config(p)
assert err3 and c3["enabled"] is False
print("OK 8: save/load/corrupt fallback")

# 9) describe 能跑
txt = N.describe(280, c)
assert "左=306" in txt and "右=215" in txt and "z=+1" in txt
print("OK 9: describe")
print("\n全部通过")
