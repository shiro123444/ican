#!/usr/bin/env python3
"""
yolo_traffic_light_node.py —— YOLOv5 ONNX 红绿灯识别 → ROS 2 发布节点

作用
    把 RedandGreen/detect.py 的识别能力接进 ROS，发布与 go.py 约定一致的
    /road_perception 话题（std_msgs/String，JSON），从而让 YOLO 也能让车停车。

背景（为什么需要这个文件）
    出厂自带的 RedandGreen/detect.py 只做「预览 + 打印」，里面没有 rclpy，
    也不会发布任何话题 —— 也就是说 YOLO 模型虽然部署了，但没接进停车逻辑。
    本节点补上这一段。

与 go.py 的接口
    话题 : /road_perception
    类型 : std_msgs/String
    内容 : {"traffic_light":"RED|GREEN|UNKNOWN", "crosswalk":true|false}
    go.py 行为：
        RED   -> 拦截 /cmd_vel，向 /car_cmd_vel 持续发 0 速度（停车）
        GREEN -> 恢复正常转发（**只有 GREEN 能解除红灯停车**）
        其它  -> 忽略
    旧话题的人行道恒为 False，避免 go.py 按远处白条立即刹车。
    比赛程序从 /task1/light_frame 读取同一原始帧的灯色和白条观测。

类名顺序（重要）
    本车模型实测为 索引 0 = 'green'，索引 1 = 'red'（训练 dataset.yaml / 标注文件 /
    ONNX 内嵌元数据 三者一致）。
    车端 racecar/src/racecar/scripts/dataset/dataset.yaml 里写的
    ["red_light","green_light"] 与实际训练不符，照它传参会红绿颠倒。
    => 本节点默认 names=auto，直接从 ONNX 元数据读取，避免踩坑。

用法
    # 拷到车上
    scp yolo_traffic_light_node.py task1_crosswalk.py task1_signal.py bianbu@<车IP>:~/racecar/src/racecar/scripts/
    ssh bianbu@<车IP>
    cd ~/racecar
    source /opt/ros/humble/setup.bash && source install/setup.bash

    # 直接跑（默认参数）
    python3 src/racecar/scripts/yolo_traffic_light_node.py --ros-args -p model_path:=src/racecar/RedandGreen/best.onnx

    # 或装进工作空间后用 ros2 run
    colcon build --packages-select racecar --symlink-install   # 若已把脚本加进 CMakeLists
    ros2 run racecar yolo_traffic_light_node.py

    # 任务一的平式灯和人行道，同一原始帧，只有 /task1/light_frame
    python3 yolo_traffic_light_node.py --ros-args -p light_backend:=horizontal

    # 调参示例
    ros2 run racecar yolo_traffic_light_node.py --ros-args \
      -p model_path:=/home/bianbu/racecar/RedandGreen/best.onnx \
      -p conf:=0.5 -p infer_fps:=10.0 -p green_confirm_frames:=3

    # 查看输出
    ros2 topic echo /road_perception

注意
    不要和 traffic_light_detector.py 同时运行：两者都会打开 /dev/video20，
    并且都会往 /road_perception 发消息，互相打架。
"""

import json
import os
import re
from concurrent.futures import ThreadPoolExecutor
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

def _runtime():
    # Bianbu ships different libonnxruntime.so.1 builds in /usr/lib and
    # the Python wheel. Load the wheel first so the EP shares its logger.
    import onnxruntime as ort
    try:
        import spacemit_ort  # noqa: F401
    except ImportError:
        pass
    return ort


try:
    import task1_crosswalk
except ModuleNotFoundError as exc:
    if exc.name != 'task1_crosswalk':
        raise
    task1_crosswalk = None  # Existing standalone light-only installation.


# --------------------------------------------------------------------------- #
# 工具
# --------------------------------------------------------------------------- #
def parse_names_dict(text):
    """把 "{0: 'green', 1: 'red'}" 解析成 ['green', 'red']。"""
    pairs = {}
    for idx, name in re.findall(r"(\d+)\s*:\s*'([^']*)'", text):
        pairs[int(idx)] = name
    if not pairs:
        return None
    if sorted(pairs) != list(range(len(pairs))):
        return None
    return [pairs[i] for i in range(len(pairs))]


def read_names_from_onnx(path):
    """优先用 onnx 库读元数据；没有 onnx 库时直接扫二进制。失败返回 None。"""
    # 1) 官方方式
    try:
        import onnx  # noqa: WPS433

        model = onnx.load(path, load_external_data=False)
        for prop in model.metadata_props:
            if prop.key == "names":
                parsed = parse_names_dict(prop.value)
                if parsed:
                    return parsed
    except Exception:
        pass

    # 2) 退化方式：扫文件里的可打印字符串
    try:
        with open(path, "rb") as handle:
            raw = handle.read()
        text = raw.decode("latin-1")
        # 找到 "names" 之后最近的一段 {..}
        for match in re.finditer(r"names", text):
            window = text[match.end(): match.end() + 400]
            brace = window.find("{")
            if brace < 0:
                continue
            end = window.find("}", brace)
            if end < 0:
                continue
            parsed = parse_names_dict(window[brace:end + 1])
            if parsed:
                return parsed
    except Exception:
        pass
    return None


def letterbox(img, new_shape=(640, 640), color=(114, 114, 114)):
    """与 RedandGreen/detect.py 完全一致的 letterbox。"""
    h, w = img.shape[:2]
    new_h, new_w = new_shape
    ratio = min(new_h / h, new_w / w)
    resized_w = int(round(w * ratio))
    resized_h = int(round(h * ratio))
    dw = (new_w - resized_w) / 2.0
    dh = (new_h - resized_h) / 2.0
    if (w, h) != (resized_w, resized_h):
        img = cv2.resize(img, (resized_w, resized_h), interpolation=cv2.INTER_LINEAR)
    top = int(round(dh - 0.1))
    bottom = int(round(dh + 0.1))
    left = int(round(dw - 0.1))
    right = int(round(dw + 0.1))
    img = cv2.copyMakeBorder(
        img, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color
    )
    return img, ratio, (dw, dh)


def class_aware_nms(boxes, scores, class_ids, conf_thres, iou_thres):
    keep = []
    if not boxes:
        return keep
    for class_id in sorted(set(class_ids)):
        local = [i for i, c in enumerate(class_ids) if c == class_id]
        selected = cv2.dnn.NMSBoxes(
            [boxes[i] for i in local],
            [scores[i] for i in local],
            conf_thres,
            iou_thres,
        )
        if len(selected) == 0:
            continue
        for local_i in np.array(selected).reshape(-1):
            keep.append(local[int(local_i)])
    return keep


# --------------------------------------------------------------------------- #
# 设置 TASK1_VISION_DIAG_DIR 后，仅在灯前异步保存最多 8 张图
# --------------------------------------------------------------------------- #
class SignalDiagnostics:
    """Optional, bounded snapshots of the approach and wait, even on UNKNOWN."""
    def __init__(self, directory, logger):
        self.directory = directory
        self.logger = logger
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pending = self.state = None
        self.last = -float("inf")
        self.active = False
        self.index = 0

    def status(self, msg):
        try:
            item = json.loads(msg.data)
            self.active = item['next_event'] == 'signal' and float(item['x']) >= 11.4
        except (KeyError, TypeError, ValueError):
            self.active = False

    def offer(self, frame, sequence, captured, state):
        if not self.active or self.index >= 8 or (self.pending and not self.pending.done()):
            return
        if captured-self.last < (2. if state == self.state else .35):
            return
        # The reader replaces arrays, never mutates a published frame.
        self.last, self.state = captured, state
        self.pending = self.worker.submit(self.save, frame, sequence, captured, state, self.index)
        self.index += 1

    def save(self, frame, sequence, captured, state, index):
        try:
            os.makedirs(self.directory, exist_ok=True)
            small = cv2.resize(frame, (384, 288), interpolation=cv2.INTER_AREA)
            name = f"signal-{index}-{sequence}-{captured:.3f}-{state}.jpg"
            if not cv2.imwrite(os.path.join(self.directory, name), small):
                raise OSError("imwrite returned false")
        except (OSError, cv2.error) as exc:
            self.logger.warn(f"识灯诊断图保存失败 {exc}")


class LatestFrameReader:
    def __init__(self, cap):
        self.cap = cap
        self.record = None
        if os.environ.get('TASK1_RECORD'):
            try:
                import task1_record
                self.record = task1_record.connect('camera')
            except Exception as exc:
                print('录像初始化失败:', exc, flush=True)
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.frame = None
        self.sequence = 0
        self.last_frame_time = 0.0
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()

    def _run(self):
        while not self.stop_event.is_set():
            ok, frame = self.cap.read()
            if not ok or frame is None:
                if self.record:
                    self.record.stats['read_errors'] += 1
                time.sleep(0.01)
                continue
            with self.lock:
                self.frame = frame
                self.sequence += 1
                self.last_frame_time = time.monotonic()
            if self.record:
                self.record.frame(self.sequence, self.last_frame_time, frame)

    def latest(self):
        with self.lock:
            return self.sequence, self.frame, self.last_frame_time

    def stop(self):
        self.stop_event.set()
        self.thread.join(timeout=1.0)
        self.cap.release()
        if self.record:
            self.record.close()


# --------------------------------------------------------------------------- #
# 检测器
# --------------------------------------------------------------------------- #
class YOLOv5Detector:
    def __init__(self, model_path, names, img_size=640, conf=0.4, iou=0.45):
        self.model_path = model_path
        self.names = names
        self.img_size = img_size
        self.conf_thres = conf
        self.iou_thres = iou

        ort = _runtime()
        available = ort.get_available_providers()
        if "SpaceMITExecutionProvider" in available:
            providers = ["SpaceMITExecutionProvider", "CPUExecutionProvider"]
        else:
            providers = ["CPUExecutionProvider"]
        options = ort.SessionOptions()
        options.intra_op_num_threads = 2
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(model_path, sess_options=options, providers=providers)
        if providers[0] not in self.session.get_providers():
            raise RuntimeError(f"{providers[0]} initialization failed; refusing silent fallback")
        self.input_name = self.session.get_inputs()[0].name
        self.input_shape = self.session.get_inputs()[0].shape
        self.output_shape = self.session.get_outputs()[0].shape

    def describe(self):
        return f"model: {self.model_path}  names: {self.names}"

    def detect(self, frame):
        """返回 (annotated, state, boxes, scores, class_ids, inference_ms)"""
        original = frame.copy()
        original_h, original_w = original.shape[:2]

        img, ratio, (dw, dh) = letterbox(original, (self.img_size, self.img_size))
        img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        img = img.transpose(2, 0, 1)
        img = np.ascontiguousarray(img, dtype=np.float32) / 255.0
        img = np.expand_dims(img, axis=0)

        t0 = time.perf_counter()
        output = self.session.run(None, {self.input_name: img})[0]
        inference_ms = (time.perf_counter() - t0) * 1000.0

        pred = output[0]
        boxes, scores, class_ids = [], [], []

        for det in pred:
            obj_conf = float(det[4])
            if obj_conf < self.conf_thres:
                continue
            class_scores = det[5:]
            class_id = int(np.argmax(class_scores))
            confidence = obj_conf * float(class_scores[class_id])
            if confidence < self.conf_thres:
                continue

            x, y, w, h = [float(v) for v in det[:4]]
            x1 = (x - w / 2.0 - dw) / ratio
            y1 = (y - h / 2.0 - dh) / ratio
            x2 = (x + w / 2.0 - dw) / ratio
            y2 = (y + h / 2.0 - dh) / ratio

            x1 = max(0, min(original_w - 1, int(round(x1))))
            y1 = max(0, min(original_h - 1, int(round(y1))))
            x2 = max(0, min(original_w - 1, int(round(x2))))
            y2 = max(0, min(original_h - 1, int(round(y2))))

            bw, bh = x2 - x1, y2 - y1
            if bw <= 1 or bh <= 1:
                continue

            boxes.append([x1, y1, bw, bh])
            scores.append(float(confidence))
            class_ids.append(class_id)

        keep = class_aware_nms(
            boxes, scores, class_ids, self.conf_thres, self.iou_thres
        )

        kept, kept_scores, kept_ids = [], [], []
        kept_names = []
        best_label, best_score = None, -1.0
        for i in keep:
            x, y, w, h = boxes[i]
            class_id = class_ids[i]
            confidence = scores[i]
            name = (
                self.names[class_id]
                if 0 <= class_id < len(self.names)
                else str(class_id)
            )
            lower = name.lower()
            kept.append(boxes[i])
            kept_scores.append(confidence)
            kept_ids.append(class_id)
            kept_names.append(lower)
            if confidence > best_score:
                best_score, best_label = confidence, lower

            color = (
                (0, 0, 255) if lower == "red"
                else (0, 255, 0) if lower == "green"
                else (0, 255, 255)
            )
            cv2.rectangle(original, (x, y), (x + w, y + h), color, 2)
            cv2.putText(
                original,
                f"{name} {confidence:.2f}",
                (x, max(20, y - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                color,
                2,
                cv2.LINE_AA,
            )

        # 安全优先：只要检出 red 就报 RED（即使同时也有 green）
        if "red" in kept_names:
            state = "RED"
        elif "green" in kept_names:
            state = "GREEN"
        elif best_label is not None:
            state = best_label.upper()
        else:
            state = "NONE"

        return original, state, kept, kept_scores, kept_ids, inference_ms


# --------------------------------------------------------------------------- #
# ROS 节点
# --------------------------------------------------------------------------- #
class YoloTrafficLightNode(Node):
    def __init__(self):
        super().__init__("yolo_traffic_light_node")

        # ---- 参数 ----
        self.declare_parameter("camera_index", 20)
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("model_path", "best.onnx")
        self.declare_parameter("names", "auto")
        self.declare_parameter("img_size", 640)
        self.declare_parameter("conf", 0.40)
        self.declare_parameter("iou", 0.45)
        self.declare_parameter("infer_fps", 15.0)
        self.declare_parameter("walk_calibration", "")
        self.declare_parameter("light_backend", "yolo")

        # 状态去抖：连续 N 帧一致才切换
        self.declare_parameter("red_confirm_frames", 2)
        horizontal = self.get_parameter("light_backend").value == "horizontal"
        self.declare_parameter("green_confirm_frames", 2 if horizontal else 3)
        self.declare_parameter("unknown_confirm_frames", 5)
        # 心跳：即使状态没变也周期性重发（秒，<=0 关闭）
        self.declare_parameter("heartbeat_period", 1.0)

        self.declare_parameter("perception_topic", "/road_perception")
        self.declare_parameter("publish_image", False)
        self.declare_parameter("image_topic", "/traffic_light/annotated")

        gp = self.get_parameter
        self.camera_index = gp("camera_index").value
        self.width = gp("width").value
        self.height = gp("height").value
        self.model_path = gp("model_path").value
        self.img_size = gp("img_size").value
        self.conf = float(gp("conf").value)
        self.iou = float(gp("iou").value)
        self.infer_interval = 1.0 / max(0.1, float(gp("infer_fps").value))
        self.confirm_frames = {
            "RED": max(1, int(gp("red_confirm_frames").value)),
            "GREEN": max(1, int(gp("green_confirm_frames").value)),
            "UNKNOWN": max(1, int(gp("unknown_confirm_frames").value)),
        }
        self.heartbeat_period = float(gp("heartbeat_period").value)
        self.perception_topic = gp("perception_topic").value
        self.publish_image = bool(gp("publish_image").value)
        self.image_topic = gp("image_topic").value
        walk_path = gp("walk_calibration").value
        self.walk_calibration = None
        if task1_crosswalk is None:
            if walk_path:
                raise RuntimeError('walk_calibration requires task1_crosswalk.py')
            self.get_logger().warn('task1_crosswalk.py absent; lights only')
        elif walk_path:
            self.walk_calibration = task1_crosswalk.load_calibration(walk_path)
        else:
            self.get_logger().info('斑马线仅做图像确认，未加载地面测距标定')

        backend = gp("light_backend").value
        self.horizontal = None
        if backend == "horizontal":
            from task1_signal import signal
            if task1_crosswalk is None:
                raise RuntimeError("horizontal mode requires task1_crosswalk.py")
            self.horizontal = signal
        elif backend == "yolo":
            self._load_yolo()
        else:
            raise ValueError("light_backend must be yolo or horizontal")

        # ---- 发布 ----
        # The race-specific detector must never release go.py's legacy stop.
        self.publisher = (None if self.horizontal else
                          self.create_publisher(String, self.perception_topic, 10))
        # Task 1 needs frame evidence: legacy heartbeats are not detections.
        self.frame_pub = self.create_publisher(String, '/task1/light_frame', 1)
        self.diag = None
        directory = os.environ.get("TASK1_VISION_DIAG_DIR")
        if directory and self.horizontal:
            self.diag = SignalDiagnostics(directory, self.get_logger())
            self.create_subscription(String, '/task1/status', self.diag.status, 1)
        self.image_publisher = None
        if self.publish_image:
            try:
                from cv_bridge import CvBridge
                from sensor_msgs.msg import Image

                self._bridge = CvBridge()
                self.image_publisher = self.create_publisher(Image, self.image_topic, 1)
            except Exception as exc:
                self.get_logger().warn(f"publish_image 开启失败，已忽略: {exc}")

        # ---- 相机 ----
        cap = cv2.VideoCapture(self.camera_index, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            cap = cv2.VideoCapture(self.camera_index)
        if not cap.isOpened():
            raise RuntimeError(
                f"camera open failed: /dev/video{self.camera_index} "
                "（检查设备号，以及是否有别的程序占用，例如 traffic_light_detector.py）"
            )
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, 30)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.get_logger().info(
            f"camera opened: /dev/video{self.camera_index} "
            f"({int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))})"
        )

        self.reader = LatestFrameReader(cap)
        self.reader.start()

        # ---- 状态机 ----
        self.current_state = "UNKNOWN"
        self.candidate_state = None
        self.candidate_count = 0
        self.last_published = None
        self.last_publish_time = 0.0
        self.last_sequence = -1
        self.next_infer_time = 0.0
        self._stopped = False

        self.timer = self.create_timer(1.0 / 30.0, self.on_timer)
        self.get_logger().info(
            f"发布 /task1/light_frame ({backend})，去抖 RED={self.confirm_frames['RED']} "
            f"GREEN={self.confirm_frames['GREEN']} UNKNOWN={self.confirm_frames['UNKNOWN']} "
            f"帧；推理上限 {1.0/self.infer_interval:.1f} Hz"
        )

    # ------------------------------------------------------------------ #
    def _load_yolo(self):
        if not os.path.isfile(self.model_path):
            raise FileNotFoundError(f"YOLO model not found: {self.model_path}")

        # ---- 类名：auto 时从 ONNX 元数据读取 ----
        names_param = str(self.get_parameter("names").value).strip()
        if names_param.lower() == "auto":
            names = read_names_from_onnx(self.model_path)
            if names:
                self.get_logger().info(f"names: 从 ONNX 元数据读取 -> {names}")
            else:
                names = ["green", "red"]
                self.get_logger().warn(
                    "names: 无法从 ONNX 读元数据，回退为 ['green','red']（本车模型实测顺序）"
                )
        else:
            names = [n.strip() for n in names_param.split(",") if n.strip()]

        if not names:
            raise ValueError("names 不能为空")
        for bad in names:
            if "_light" in bad.lower() or bad.lower() not in ("red", "green"):
                self.get_logger().warn(
                    f"names 里出现 '{bad}'：颜色/状态判断只认精确的 'red' / 'green'。"
                    "若来自 scripts/dataset/dataset.yaml 的 ['red_light','green_light']，"
                    "那是错误的，会导致红绿颠倒或状态失效。"
                )
        self.names = names

        # ---- 模型 ----
        self.detector = YOLOv5Detector(
            self.model_path, self.names,
            img_size=self.img_size, conf=self.conf, iou=self.iou,
        )
        out_shape = self.detector.output_shape
        self.get_logger().info(
            f"YOLO input={self.detector.input_name} {self.detector.input_shape} "
            f"output={out_shape} providers={self.detector.session.get_providers()}"
        )
        if (
            isinstance(out_shape, (list, tuple))
            and len(out_shape) == 3
            and isinstance(out_shape[-1], int)
        ):
            expected = 5 + len(self.names)
            if out_shape[-1] != expected:
                raise ValueError(
                    f"模型输出最后一维是 {out_shape[-1]}，但 5 + 类别数 = {expected}。"
                    "请检查 names 是否与模型匹配。"
                )

    def _publish(self, state):
        if self.publisher is None:
            return
        msg = String()
        msg.data = json.dumps(
            {"traffic_light": state, "crosswalk": False}, separators=(",", ":")
        )
        self.publisher.publish(msg)
        self.last_published = state
        self.last_publish_time = time.monotonic()

    def _debounce(self, raw_state):
        """把检测器的原始状态（可能抖动）变成稳定状态。"""
        target = raw_state if raw_state in ("RED", "GREEN") else "UNKNOWN"
        if target == self.current_state:
            self.candidate_state = None
            self.candidate_count = 0
            return
        if target == self.candidate_state:
            self.candidate_count += 1
        else:
            self.candidate_state = target
            self.candidate_count = 1
        if self.candidate_count >= self.confirm_frames[target]:
            self.get_logger().info(
                f"traffic_light: {self.current_state} -> {target}"
                f"（连续 {self.candidate_count} 帧确认）"
            )
            self.current_state = target
            self.candidate_state = None
            self.candidate_count = 0

    def on_timer(self):
        if self._stopped:
            return
        now = time.monotonic()

        sequence, frame, last_frame_time = self.reader.latest()
        if frame is None:
            return
        if now - last_frame_time > 2.0:
            self.get_logger().warn("camera stream stopped", throttle_duration_sec=5.0)
            return

        # 限速推理
        if sequence == self.last_sequence or now < self.next_infer_time:
            # 心跳：状态没变也定期重发，方便订阅方和调试
            if (
                self.heartbeat_period > 0
                and now - self.last_publish_time >= self.heartbeat_period
                and self.current_state != "UNKNOWN"
            ):
                self._publish(self.current_state)
            return

        self.last_sequence = sequence
        self.next_infer_time = now + self.infer_interval

        if self.horizontal:
            started = time.perf_counter()
            raw_state = self.horizontal(frame)
            annotated, boxes = frame, []
            inference_ms = (time.perf_counter()-started)*1000.
        else:
            annotated, raw_state, boxes, _, _, inference_ms = self.detector.detect(frame)

        walk = None
        if task1_crosswalk is not None:
            try:
                walk = task1_crosswalk.detect(frame, self.walk_calibration)
            except (ValueError, cv2.error) as exc:
                self.get_logger().warn(f'斑马线观测无效: {exc}', throttle_duration_sec=2.)
        self._debounce(raw_state)
        # Use the camera read time on this host, not the end of inference. A
        # conflicting/unknown raw frame must never extend a previous green.
        observation = json.dumps({
            'sequence': sequence, 'captured': last_frame_time,
            'raw_light': raw_state, 'light': raw_state if raw_state == self.current_state else 'UNKNOWN',
            'walk': walk,
        })
        self.frame_pub.publish(String(data=observation))
        record = getattr(self.reader, 'record', None)
        if record and record.options['vision']:
            record.offer('vision', (observation, boxes, inference_ms))

        if getattr(self, 'diag', None):
            self.diag.offer(frame, sequence, last_frame_time, raw_state)

        # 状态变化立即发布
        if self.current_state != self.last_published:
            self._publish(self.current_state)
        elif (
            self.heartbeat_period > 0
            and now - self.last_publish_time >= self.heartbeat_period
        ):
            self._publish(self.current_state)

        if self.image_publisher is not None:
            try:
                self.image_publisher.publish(
                    self._bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
                )
            except Exception as exc:
                self.get_logger().warn(f"图像发布失败: {exc}", throttle_duration_sec=5.0)

        self.get_logger().debug(
            f"raw={raw_state} stable={self.current_state} "
            f"objects={len(boxes)} light={inference_ms:.1f}ms"
        )

    def destroy_node(self):
        self._stopped = True
        try:
            self.reader.stop()
        except Exception:
            pass
        if self.diag:
            self.diag.worker.shutdown(wait=False)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = YoloTrafficLightNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if not rclpy.ok():
            return 0
        print(f"[yolo_traffic_light_node] 运行失败 {exc!r}")
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
