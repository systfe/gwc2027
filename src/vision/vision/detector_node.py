"""gwc2027 通用 YOLO 视觉识别 ROS 2 节点。

职责边界：
  - 仅消费标准图像话题（默认 /camera/image_raw，depth=1 RELIABLE 防大帧丢片且不积压旧帧）；
  - 从唯一运行配置 src/config/robot.yaml 读取 vision_device 与 vision 段参数；
  - 输出业务无关的 interfaces/DetectionArray，按需在有订阅者时输出调试标注图；
  - 严禁在节点内弹窗阻塞（cv2.imshow）、绑定具体商品业务规则或直接控制底盘/执行器。
"""

from __future__ import annotations

import math
import time

from cv_bridge import CvBridge
from interfaces.msg import Detection, DetectionArray
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy._rclpy_pybind11 import RCLError
from sensor_msgs.msg import Image

from vision.vision_core import (
    draw_debug_overlay,
    extract_detections,
    load_robot_config,
    numpy_core_pickle_compat,
    resolve_inference_device,
    resolve_model_path,
    should_run_inference,
)


def _require_positive_float(name: str, value: object) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} 必须为数值，实际={value!r}")
    numeric = float(value)
    if not math.isfinite(numeric) or numeric <= 0.0:
        raise ValueError(f"{name} 必须为正有限数值，实际={numeric}")
    return numeric


def _require_positive_int(name: str, value: object) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ValueError(f"{name} 必须为正整数，实际={value!r}")
    return value


class YoloDetectorNode(Node):
    """订阅图像话题、执行限频 YOLO 推理并发布标准 DetectionArray。"""

    def __init__(self) -> None:
        super().__init__("yolo_detector_node")

        self.declare_parameter("config_path", "")
        self.declare_parameter("device_override", "")
        self.declare_parameter("model_path_override", "")
        self.declare_parameter("image_topic_override", "")

        raw_config_path = str(self.get_parameter("config_path").value).strip()
        device_override = str(self.get_parameter("device_override").value).strip()
        model_path_override = str(self.get_parameter("model_path_override").value).strip()
        image_topic_override = str(self.get_parameter("image_topic_override").value).strip()

        robot_cfg, repo_root = load_robot_config(raw_config_path or None)
        vision_cfg = robot_cfg.get("vision")
        if not isinstance(vision_cfg, dict):
            raise ValueError("src/config/robot.yaml 缺少 vision 配置段。")

        configured_device = device_override or str(robot_cfg.get("vision_device", "auto"))
        raw_model_path = model_path_override or str(vision_cfg.get("model_path", ""))
        self._image_topic = image_topic_override or str(vision_cfg["image_topic"]).strip()
        self._detections_topic = str(vision_cfg["detections_topic"]).strip()
        self._debug_image_topic = str(vision_cfg["debug_image_topic"]).strip()

        self._conf_threshold = float(vision_cfg["confidence_threshold"])
        if not math.isfinite(self._conf_threshold) or not (0.0 <= self._conf_threshold <= 1.0):
            raise ValueError(
                f"vision.confidence_threshold 必须在 [0.0, 1.0] 内，实际={self._conf_threshold}"
            )

        self._input_size = _require_positive_int("vision.input_size", vision_cfg["input_size"])
        self._infer_rate = _require_positive_float("vision.infer_rate", vision_cfg["infer_rate"])
        self._min_interval = 1.0 / self._infer_rate
        self._log_interval = _require_positive_float("vision.log_interval", vision_cfg["log_interval"])

        try:
            import torch
            from ultralytics import YOLO
        except ImportError as exc:
            raise RuntimeError(
                "缺少 PyTorch 或 Ultralytics 依赖，请先在本机 Python 环境中安装 torch 与 ultralytics。"
            ) from exc

        cuda_available = bool(torch.cuda.is_available())
        self._device = resolve_inference_device(configured_device, cuda_available)
        self._model_path = resolve_model_path(raw_model_path, repo_root)

        with numpy_core_pickle_compat():
            self._model = YOLO(str(self._model_path))

        # 启动期预热一次以消除首帧 CUDA Kernel 编译抖动
        warmup_img = np.zeros((self._input_size, self._input_size, 3), dtype=np.uint8)
        self._model.predict(
            source=warmup_img,
            imgsz=self._input_size,
            conf=self._conf_threshold,
            device=self._device,
            verbose=False,
        )

        self._bridge = CvBridge()
        self._last_infer_time: float | None = None
        self._last_log_time = time.monotonic()
        self._window_frames = 0
        self._window_infer_total = 0.0

        # depth=1 + RELIABLE：640x480 图像约 921KB，默认内核 UDP 缓冲下须由 RELIABLE 保障分片重组，depth=1 严控不积压旧帧
        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        det_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self._det_pub = self.create_publisher(DetectionArray, self._detections_topic, det_qos)
        self._debug_pub = self.create_publisher(Image, self._debug_image_topic, image_qos)
        self._image_sub = self.create_subscription(
            Image, self._image_topic, self._on_image, image_qos
        )

        self.get_logger().info(
            f"[阶段: 视觉检测就绪] 设备={self._device} (配置={configured_device}, cuda={cuda_available}) | "
            f"权重={self._model_path.name} | 输入={self._image_topic} -> 输出={self._detections_topic} | "
            f"尺寸={self._input_size} 置信度={self._conf_threshold:.2f} 限频={self._infer_rate:.1f}Hz"
        )

    def _on_image(self, msg: Image) -> None:
        now = time.monotonic()
        if not should_run_inference(self._last_infer_time, now, self._min_interval):
            return
        self._last_infer_time = now

        try:
            frame_bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().error(
                f"图像解码失败（encoding={msg.encoding}）：{exc}",
                throttle_duration_sec=self._log_interval,
            )
            return

        if frame_bgr is None or frame_bgr.size == 0:
            return

        t0 = time.perf_counter()
        results = self._model.predict(
            source=frame_bgr,
            imgsz=self._input_size,
            conf=self._conf_threshold,
            device=self._device,
            verbose=False,
        )
        infer_duration = time.perf_counter() - t0

        result = results[0] if results else None
        if result is not None and result.boxes is not None and len(result.boxes) > 0:
            boxes_xywh = result.boxes.xywh.detach().cpu().tolist()
            boxes_cls = result.boxes.cls.detach().cpu().tolist()
            boxes_conf = result.boxes.conf.detach().cpu().tolist()
            raw_dets = extract_detections(boxes_xywh, boxes_cls, boxes_conf, self._model.names)
        else:
            raw_dets = []

        out_msg = DetectionArray()
        out_msg.header = msg.header
        out_msg.image_width = int(frame_bgr.shape[1])
        out_msg.image_height = int(frame_bgr.shape[0])
        out_msg.inference_duration = float(infer_duration)
        out_msg.detections = [
            Detection(
                class_id=det.class_id,
                class_name=det.class_name,
                confidence=float(det.confidence),
                center_x=float(det.center_x),
                center_y=float(det.center_y),
                width=float(det.width),
                height=float(det.height),
            )
            for det in raw_dets
        ]
        self._det_pub.publish(out_msg)

        if self._debug_pub.get_subscription_count() > 0:
            debug_bgr = draw_debug_overlay(frame_bgr, raw_dets, self._device, infer_duration)
            debug_msg = self._bridge.cv2_to_imgmsg(debug_bgr, encoding="bgr8")
            debug_msg.header = msg.header
            self._debug_pub.publish(debug_msg)

        self._window_frames += 1
        self._window_infer_total += infer_duration
        elapsed = now - self._last_log_time
        if elapsed >= self._log_interval:
            fps = self._window_frames / elapsed
            avg_ms = (self._window_infer_total / self._window_frames) * 1000.0
            self.get_logger().info(
                f"[视觉运行统计] 设备={self._device} | 实际频率={fps:.1f}Hz | "
                f"平均推理={avg_ms:.2f}ms | 本帧目标数={len(raw_dets)}"
            )
            self._window_frames = 0
            self._window_infer_total = 0.0
            self._last_log_time = now


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: YoloDetectorNode | None = None
    try:
        node = YoloDetectorNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
