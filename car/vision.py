"""Camera and vision algorithms. Native libraries are imported only in the worker."""
import json
import math
import os
import threading
import time
from collections import deque


class NearField:
    """视觉近障：比对"画面下缘中央那条带"和"空场地面基线"。

    为什么需要它：雷达 range_min=0.2m，**贴在车头 0.2m 以内的东西一个回波都没有**
    （物理盲区），车会一直推着它走。摄像头往下看着地面，一旦那片地面被东西占住
    （箱子/人/墙贴着车头），这一路的分数就会跳起来 —— 用它可以拦下前进。

    抗光照：两边都先做"零均值+单位方差"归一化，再比图案差异；所以开灯关灯、
    阴影变化不会误报，只有"地面的花纹被换成了别的东西"才会跳。
    """

    def __init__(self, workspace="."):
        self.workspace = workspace
        self.lock = threading.Lock()
        self.w = 32
        self.h = 12
        self.band_rows = 0.30     # 关注画面这一段高度（比例）：从下往上
        self.band_top = 0.42      # 上边线（0=画面顶）
        self.band_cols = 0.70     # 中间这么宽
        self.band = None          # 基线（归一化后的小图）
        self.learn_left = 0       # >0 表示正在学习：还要采这么多帧
        self.score = None
        self.raw = None           # 未归一化的平均亮度（仅参考）
        self.hits = 0             # 连续"异常"帧数
        self.misss = 0            # 连续"正常"帧数
        self.blocked = False
        self.enable = False       # 是否用它拦前进（默认关：先验证再开）
        self.thr = 0.85
        self.last_t = 0.0
        self.events = deque(maxlen=40)
        self.available = False

    def _file(self):
        return os.path.join(self.workspace, "nearfield.json")

    def load(self):
        try:
            with open(self._file(), "r", encoding="utf-8") as f:
                d = json.load(f)
            self.enable = bool(d.get("enable", False))
            self.thr = max(0.2, min(2.0, float(d.get("thr", self.thr))))
        except Exception:  # noqa: BLE001
            pass

    def save(self):
        try:
            with open(self._file(), "w", encoding="utf-8") as f:
                json.dump({"enable": self.enable, "thr": self.thr}, f)
        except Exception as e:  # noqa: BLE001
            print(f"[near] 参数保存失败: {e}", flush=True)

    def set_cfg(self, enable=None, thr=None):
        with self.lock:
            if enable is not None:
                self.enable = bool(enable)
            if thr is not None:
                self.thr = max(0.2, min(2.0, float(thr)))
        self.save()
        print(f"[near] 视觉近障 enable={self.enable} thr={self.thr:.2f}", flush=True)
        return self.status()

    # -- 内部：把一帧转成归一化小图 --
    def band_img(self, frame, cv2):
        """关注区 = 画面中下部一条横带（摄像头俯视时，这里正好是车头前 0.3~2m 的地面）。
        物体一进来，这条带子的花纹就"不再是地砖"，分数跳起来。"""
        H, W = frame.shape[:2]
        r0 = int(H * self.band_top)
        r1 = int(H * min(0.99, self.band_top + self.band_rows))
        c0 = int(W * (0.5 - self.band_cols / 2.0))
        c1 = int(W * (0.5 + self.band_cols / 2.0))
        sub = frame[r0:r1, c0:c1]
        g = cv2.cvtColor(sub, cv2.COLOR_BGR2GRAY)
        g = cv2.resize(g, (self.w, self.h), interpolation=cv2.INTER_AREA)
        g = g.astype("float32")
        raw = float(g.mean())
        return raw, ((g - raw) / (g.std() + 1e-3)).ravel().tolist()

    def update(self, sample, timestamp):
        raw, cur = sample
        with self.lock:
            self.raw = raw
            self.last_t = timestamp
            self.available = True
            if self.learn_left > 0:
                if self.band is None:
                    self.band = cur.copy()
                else:
                    self.band = [0.7*a + 0.3*b for a, b in zip(self.band, cur)]
                self.learn_left -= 1
                return
            if self.band is None:
                self.band = cur.copy()          # 第一帧先当基线
                return
            score = sum(abs(a-b) for a, b in zip(self.band, cur)) / len(cur)
            self.score = score
            bad = score > self.thr
            if bad:
                self.hits += 1
                self.misss = 0
            else:
                self.misss += 1
                self.hits = 0
            if not self.blocked and self.hits >= 2:
                self.blocked = True
                self.events.append({"t": time.time(), "ev": "near",
                                    "score": round(score, 2)})
                print(f"[near] 视觉近障：score={score:.2f} > {self.thr:.2f}"
                      f"（画面下缘被东西占住）", flush=True)
            elif self.blocked and self.misss >= 3:
                self.blocked = False
                self.events.append({"t": time.time(), "ev": "clear",
                                    "score": round(score, 2)})
                print(f"[near] 视觉近障解除：score={score:.2f}", flush=True)
            # 没被挡住时慢慢跟一下基线（0.5%/帧），适应地面脏了/光照缓变
            if not self.blocked:
                self.band = [0.995*a + 0.005*b for a, b in zip(self.band, cur)]

    def learn(self, frames=12):
        with self.lock:
            self.learn_left = max(1, min(60, int(frames)))
            self.hits = 0
            self.misss = 0
        return self.learn_left

    def invalidate(self):
        with self.lock:
            self.available = False

    def blocks(self):
        with self.lock:
            return self.enable and (not self.available or self.blocked or
                                    time.monotonic() - self.last_t >= 1.5)

    def status(self):
        with self.lock:
            age = round(time.monotonic() - self.last_t, 1) if self.last_t else None
            return {
                "available": self.available and time.monotonic() - self.last_t < 1.5,
                "score": round(self.score, 3) if self.score is not None else None,
                "raw": round(self.raw, 1) if self.raw is not None else None,
                "blocked": bool(self.blocked),
                "enable": bool(self.enable),
                "thr": self.thr,
                "learned": self.band is not None,
                "learning": self.learn_left > 0,
                "age": age,
                "events": [dict(e) for e in list(self.events)[-6:]],
            }


class CameraStream:
    def __init__(self, device, width, height):
        self.cv2 = None
        try:
            import cv2
            self.cv2 = cv2
        except Exception as exc:  # noqa: BLE001
            print(f"[camera] 未安装 OpenCV，摄像头功能关闭: {exc}")
        self.device = device
        self.width = width
        self.height = height
        self.enabled = self.cv2 is not None
        self.available = False
        self.captured = 0.0
        self.progress = time.monotonic()
        self.cap = None
        self._opening = False
        self.lock = threading.Lock()
        self.frame = None
        self.sequence = 0
        self.stop_event = threading.Event()
        self.thread = None
        self._clients = 0
        self._clients_lock = threading.Lock()
        self.paused = False          # 视觉脚本要独占摄像头时，网页这里先让出来
        if self.enabled:
            self.thread = threading.Thread(target=self._run, daemon=True)
            self.thread.start()

    def _open(self):
        cv2 = self.cv2
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            cap = cv2.VideoCapture(self.device)
        if not cap.isOpened():
            cap.release()
            return None
        try:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        except Exception:  # noqa: BLE001
            pass
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, 30)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    def acquire(self):
        with self._clients_lock:
            self._clients += 1

    def release(self):
        with self._clients_lock:
            self._clients = max(0, self._clients - 1)

    def has_clients(self):
        with self._clients_lock:
            return self._clients > 0

    def pause(self):
        """让出摄像头（视觉脚本要自己开摄像头时用），等设备真的关掉再返回。"""
        with self.lock:
            self.paused = True
        deadline = time.monotonic() + 1.2
        while True:
            with self.lock:
                if not self.paused:
                    return False
                if not self._opening and self.cap is None:
                    return True
            if time.monotonic() >= deadline:
                return False
            self.stop_event.wait(0.05)

    def resume(self):
        with self.lock:
            self.paused = False
        return True

    def _run(self):
        try:
            self._capture()
        finally:
            self.available = False
            if self.cap is not None:
                self.cap.release()
                self.cap = None

    def _capture(self):
        min_period = 1.0 / 30.0
        idle_period = 0.4
        while not self.stop_event.is_set():
            self.progress = time.monotonic()
            if self.paused:
                if self.cap is not None:
                    try:
                        self.cap.release()
                    except Exception:  # noqa: BLE001
                        self.stop_event.wait(0.1)
                        continue
                    self.cap = None
                    self.available = False
                self.stop_event.wait(0.3)
                continue
            if self.cap is None:
                # pause() must also wait for a USB open already in progress.
                with self.lock:
                    if self.paused:
                        continue
                    self._opening = True
                try:
                    self.cap = self._open()
                finally:
                    with self.lock:
                        self._opening = False
                if self.paused:
                    continue
                if self.cap is None:
                    self.available = False
                    self.stop_event.wait(2.0)
                    continue
                self.available = True
                print(f"[camera] 已打开 {self.device}")

            t0 = time.monotonic()
            ok, frame = self.cap.read()
            if not ok or frame is None:
                try:
                    self.cap.release()
                except Exception:  # noqa: BLE001
                    pass
                self.cap = None
                self.available = False
                self.stop_event.wait(0.5)
                continue

            with self.lock:
                self.frame = frame
                self.sequence += 1
                self.captured = time.monotonic()

            period = min_period if self.has_clients() else idle_period
            dt = period - (time.monotonic() - t0)
            if dt > 0:
                self.stop_event.wait(dt)

    def latest(self):
        with self.lock:
            return self.sequence, self.frame

    def jpeg(self, frame, scale, quality):
        if frame is None:
            return None
        if scale != 1.0:
            frame = self.cv2.resize(frame, None, fx=scale, fy=scale,
                                    interpolation=self.cv2.INTER_AREA)
        ok, buf = self.cv2.imencode(
            ".jpg", frame,
            [self.cv2.IMWRITE_JPEG_QUALITY, quality],
        )
        return buf.tobytes() if ok else None

    def stop(self):
        self.stop_event.set()
        if self.thread:
            self.thread.join(timeout=1.0)
        return not self.thread or not self.thread.is_alive()


# ---------------------------------------------------------------------------
# 道路感知（红绿灯 + 人行道）
#   按出厂 traffic_light_detector.py 的算法在网页端重写一遍，好处：
#     1) 摄像头只被"网页"一个程序占用，不会和识别脚本抢设备
#     2) 调 ROI / HSV / 白纸阈值所见即所得，不用 SSH + X11 看 OpenCV 窗口
#     3) 结果可以直接发到 /road_perception 给 go.py 用（和出厂脚本二选一）
#   参数名与出厂脚本保持一致，方便互相对照。
# ---------------------------------------------------------------------------
class RoadPerception:
    DEFAULTS = {
        # —— 红绿灯 ——
        "roi_top": 0.30, "roi_bottom": 0.78, "roi_left": 0.05, "roi_right": 0.95,
        "min_component_area": 40, "score_value_floor": 150,
        "min_active_score": 45.0, "confirm_frames": 2,
        "red_h_lo1": 0, "red_h_hi1": 15, "red_h_lo2": 163, "red_h_hi2": 179,
        "red_s": 45, "red_v": 70,
        "green_h_lo": 32, "green_h_hi": 105, "green_s": 25, "green_v": 70,
        # —— 人行道（白纸条）——
        "cw_top": 0.55, "cw_bottom": 1.00, "cw_left": 0.02, "cw_right": 0.98,
        "cw_white_min_value": 190, "cw_white_max_saturation": 70,
        "cw_min_white_area_ratio": 0.08, "cw_min_valid_area_ratio": 0.055,
        "cw_min_blob_area_ratio": 0.012, "cw_min_blob_fill_ratio": 0.62,
        "cw_min_hw_ratio": 0.70, "cw_max_hw_ratio": 4.50,
        "cw_min_blobs": 2, "cw_min_center_span_ratio": 0.16,
        "cw_confirm_frames": 1,
        "cw_lock": 1,          # 1=一次触发即锁定（出厂行为）；0=每次经过都触发（跑多圈时用）
        # —— 运行 ——
        "rate": 10.0,
    }

    def __init__(self, camera=None):
        self.cv2 = getattr(camera, 'cv2', None)
        self.np = None
        if self.cv2 is not None:
            import numpy as np
            self.np = np
        self.params = dict(self.DEFAULTS)
        self.lock = threading.Lock()
        self.road = {"traffic_light": "UNKNOWN", "crosswalk": False}
        self.metrics = {"state": "UNKNOWN", "raw": "UNKNOWN", "crosswalk": False,
                        "raw_crosswalk": False, "white": 0.0, "valid": 0.0,
                        "papers": 0, "locked": False}
        self.publish_on = False
        self.locked = False          # 人行道"一次触发即锁定"，与出厂脚本一致
        self.annot = None
        self.annot_time = 0.0
        self._light_hist = deque(maxlen=16)
        self._cw_hist = deque(maxlen=16)
        self.enabled = (self.np is not None and self.cv2 is not None
                        and camera is not None and getattr(camera, "enabled", False))
        self.watchers = 0            # 正在看"带识别叠加"画面的客户端数
        self.last_error = None

    # ---- 参数 / 状态 ----
    def get_params(self):
        with self.lock:
            return dict(self.params)

    def set_params(self, updates):
        with self.lock:
            for k, v in updates.items():
                if k not in self.params:
                    continue
                cur = self.params[k]
                try:
                    nv = float(v) if isinstance(cur, float) else int(round(float(v)))
                except (TypeError, ValueError, OverflowError):
                    continue
                if not math.isfinite(nv):
                    continue
                if isinstance(cur, float):
                    nv = max(0.0, nv)
                self.params[k] = nv
            return dict(self.params)

    def reset_latch(self):
        self.locked = False
        self._cw_hist.clear()
        return True

    @property
    def active(self):
        return bool(self.publish_on) or self.watchers > 0

    def status(self):
        with self.lock:
            return {
                "enabled": self.enabled,
                "active": self.active,
                "watchers": self.watchers,
                "publish": bool(self.publish_on),
                "road": dict(self.road),
                "metrics": {k: v for k, v in self.metrics.items()
                            if k not in ("light_roi", "cw_roi")},
                "params": dict(self.params),
                "age": (round(time.time() - self.annot_time, 2)
                        if self.annot_time else None),
                "error": self.last_error,
            }

    def jpeg(self, quality):
        with self.lock:
            ann = self.annot
        if ann is None or self.cv2 is None:
            return None
        ok, buf = self.cv2.imencode(
            ".jpg", ann, [self.cv2.IMWRITE_JPEG_QUALITY, quality])
        return buf.tobytes() if ok else None

    # ---- 识别 ----
    @staticmethod
    def _roi_box(w, h, top, bottom, left, right):
        y0 = max(0, min(int(h * top), h - 1))
        y1 = max(y0 + 1, min(int(h * bottom), h))
        x0 = max(0, min(int(w * left), w - 1))
        x1 = max(x0 + 1, min(int(w * right), w))
        return x0, y0, x1, y1

    def _light(self, hsv, w, h, p):
        x0, y0, x1, y1 = self._roi_box(w, h, p["roi_top"], p["roi_bottom"],
                                       p["roi_left"], p["roi_right"])
        roi = hsv[y0:y1, x0:x1]
        v = roi[:, :, 2]
        scores, areas = {}, {}
        for name in ("red", "green"):
            if name == "red":
                m1 = self.cv2.inRange(
                    roi, (p["red_h_lo1"], p["red_s"], p["red_v"]), (p["red_h_hi1"], 255, 255))
                m2 = self.cv2.inRange(
                    roi, (p["red_h_lo2"], p["red_s"], p["red_v"]), (p["red_h_hi2"], 255, 255))
                mask = self.cv2.bitwise_or(m1, m2)
            else:
                mask = self.cv2.inRange(
                    roi, (p["green_h_lo"], p["green_s"], p["green_v"]), (p["green_h_hi"], 255, 255))
            sel = (mask > 0) & (v >= p["score_value_floor"])
            n = int(sel.sum())
            areas[name] = n
            scores[name] = (n * float(v[sel].mean()) / 255.0) if n else 0.0
        raw = "UNKNOWN"
        best = "red" if scores["red"] >= scores["green"] else "green"
        if scores[best] >= p["min_active_score"] and areas[best] >= p["min_component_area"]:
            raw = "RED" if best == "red" else "GREEN"
        return raw, scores, areas, (x0, y0, x1, y1)

    def _crosswalk(self, hsv, w, h, p):
        x0, y0, x1, y1 = self._roi_box(w, h, p["cw_top"], p["cw_bottom"],
                                       p["cw_left"], p["cw_right"])
        roi = hsv[y0:y1, x0:x1]
        total = max(1, roi.shape[0] * roi.shape[1])
        white = ((roi[:, :, 2] >= p["cw_white_min_value"])
                 & (roi[:, :, 1] <= p["cw_white_max_saturation"])).astype(self.np.uint8)
        white_ratio = float(white.sum()) / total
        _, _, stats, cents = self.cv2.connectedComponentsWithStats(white, 8)
        min_blob_area = p["cw_min_blob_area_ratio"] * total
        blobs, valid_area = 0, 0
        cx_min = cx_max = None
        for i in range(1, len(stats)):
            area = int(stats[i, self.cv2.CC_STAT_AREA])
            if area < min_blob_area:
                continue
            bw = int(stats[i, self.cv2.CC_STAT_WIDTH])
            bh = int(stats[i, self.cv2.CC_STAT_HEIGHT])
            if bw <= 0 or bh <= 0:
                continue
            if area / float(bw * bh) < p["cw_min_blob_fill_ratio"]:
                continue
            hw = bh / float(bw)
            if not (p["cw_min_hw_ratio"] <= hw <= p["cw_max_hw_ratio"]):
                continue
            blobs += 1
            valid_area += area
            cx = float(cents[i][0])
            cx_min = cx if cx_min is None else min(cx_min, cx)
            cx_max = cx if cx_max is None else max(cx_max, cx)
        valid_ratio = valid_area / total
        span = 0.0 if cx_min is None else (cx_max - cx_min) / float(roi.shape[1])
        ok = (blobs >= p["cw_min_blobs"]
              and white_ratio >= p["cw_min_white_area_ratio"]
              and valid_ratio >= p["cw_min_valid_area_ratio"]
              and span >= p["cw_min_center_span_ratio"])
        return ok, {"white": white_ratio, "valid": valid_ratio, "papers": blobs,
                    "span": span, "roi": (x0, y0, x1, y1)}

    @staticmethod
    def _stable(hist, raw, need, prev):
        hist.append(raw)
        need = max(1, int(need))
        if need <= 1:
            return raw
        recent = list(hist)[-need:]
        if len(recent) >= need and len(set(recent)) == 1:
            return recent[-1]
        return prev

    def process(self, frame):
        p = self.get_params()
        h, w = frame.shape[:2]
        hsv = self.cv2.cvtColor(frame, self.cv2.COLOR_BGR2HSV)
        raw_light, scores, areas, lroi = self._light(hsv, w, h, p)
        raw_cw, cwm = self._crosswalk(hsv, w, h, p)

        # 红绿灯：UNKNOWN 不覆盖已确认状态（go.py 只认 GREEN 才会解锁红灯停车）
        prev_light = self.metrics.get("state", "UNKNOWN")
        confirmed = self._stable(self._light_hist, raw_light, p["confirm_frames"], prev_light)
        state = confirmed if confirmed in ("RED", "GREEN") else prev_light

        if self.locked:
            cw = True
        else:
            cw = self._stable(self._cw_hist, raw_cw, p["cw_confirm_frames"],
                              self.metrics.get("crosswalk", False))
            if cw and p.get("cw_lock", 1):
                self.locked = True

        self.metrics = {
            "state": state, "raw": raw_light,
            "red_score": round(scores["red"], 1), "green_score": round(scores["green"], 1),
            "red_area": areas["red"], "green_area": areas["green"],
            "crosswalk": bool(cw), "raw_crosswalk": bool(raw_cw),
            "white": round(cwm["white"], 3), "valid": round(cwm["valid"], 3),
            "papers": cwm["papers"], "span": round(cwm["span"], 3),
            "locked": bool(self.locked), "light_roi": lroi, "cw_roi": cwm["roi"],
        }
        self.road = {"traffic_light": state, "crosswalk": bool(cw)}

        ann = frame.copy()
        self.cv2.rectangle(ann, (lroi[0], lroi[1]), (lroi[2], lroi[3]), (255, 200, 0), 1)
        self.cv2.rectangle(ann, (cwm["roi"][0], cwm["roi"][1]), (cwm["roi"][2], cwm["roi"][3]),
                           (0, 200, 255), 1)
        lcolor = (0, 0, 255) if state == "RED" else ((0, 200, 0) if state == "GREEN" else (150, 150, 150))
        self.cv2.putText(ann, f"LIGHT={state} raw={raw_light} red={scores['red']:.0f} green={scores['green']:.0f}",
                         (8, 22), self.cv2.FONT_HERSHEY_SIMPLEX, 0.55, lcolor, 2)
        ccolor = (0, 215, 255) if cw else (140, 140, 140)
        self.cv2.putText(ann, f"CROSSWALK={'True' if cw else 'False'} raw={raw_cw} papers={cwm['papers']} "
                              f"white={cwm['white']:.2f} valid={cwm['valid']:.2f} span={cwm['span']:.2f}",
                         (8, 46), self.cv2.FONT_HERSHEY_SIMPLEX, 0.45, ccolor, 1)

        with self.lock:
            self.annot = ann
            self.annot_time = time.time()
