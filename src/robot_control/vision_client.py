"""视觉客户端：直接订阅步 7 ROS 视觉话题（零重复开摄像头、零重复 YOLO、零弹窗）。"""

from pathlib import Path
import time

import cv2


def select_nearest_target(detections, image_width, offset_x=0.0, class_name=None):
    """挑选水平中心最贴近 (image_width / 2 + offset_x) 的目标，返回 (目标, 像素偏差)。"""
    target_x = image_width / 2.0 + float(offset_x)
    best_item = None
    best_error = float("inf")

    for det in detections:
        if class_name is not None and det.class_name != class_name:
            continue
        err = det.center_x - target_x
        if abs(err) < abs(best_error):
            best_error = err
            best_item = det

    return None if best_item is None else (best_item, best_error)


class VisionClient:
    """消费 /camera/image_raw 与 /vision/detections 的轻量视觉客户端。"""

    def __init__(self, bridge, save_dir, default_offset_x=-55.0, sleep_fn=time.sleep):
        self._bridge = bridge
        self._save_dir = Path(save_dir)
        self._default_offset_x = float(default_offset_x)
        self._sleep = sleep_fn

    def set_bridge(self, bridge):
        self._bridge = bridge

    def get_latest_image(self, timeout=2.0, max_age=1.0):
        deadline = time.monotonic() + max(0.0, timeout)
        while True:
            sample = self._bridge.get_latest_image()
            if sample is not None and (time.monotonic() - sample[1]) <= max_age:
                return sample[0]
            if time.monotonic() >= deadline:
                return None
            self._sleep(0.03)

    def get_detections(self, timeout=1.5, max_age=0.5):
        deadline = time.monotonic() + max(0.0, timeout)
        while True:
            snap = self._bridge.get_latest_detections()
            if snap is not None and (time.monotonic() - snap.received_at) <= max_age:
                return snap
            if time.monotonic() >= deadline:
                return None
            self._sleep(0.03)

    def get_target_xy(self, offset_x=None, class_name=None, timeout=2.0, max_age=0.5):
        """等待并返回 (center_x, center_y, pixel_error)，未检出返回 None。"""
        offset = self._default_offset_x if offset_x is None else float(offset_x)
        deadline = time.monotonic() + max(0.0, timeout)
        while True:
            snap = self._bridge.get_latest_detections()
            if snap is not None and (time.monotonic() - snap.received_at) <= max_age:
                picked = select_nearest_target(
                    snap.detections, snap.image_width, offset_x=offset, class_name=class_name
                )
                if picked is not None:
                    item, err = picked
                    return item.center_x, item.center_y, err
            if time.monotonic() >= deadline:
                return None
            self._sleep(0.04)

    def save_image(self, filename="TARGET_IMG.jpg", overlay_text="", image=None):
        """保存最新彩色图至 recordings/photos/，无图显式报错。"""
        frame = self.get_latest_image(timeout=2.0) if image is None else image.copy()
        if frame is None:
            raise RuntimeError("保存图像失败：未收到 /camera/image_raw 图像。")

        if overlay_text:
            cv2.putText(frame, overlay_text, (20, 100), cv2.FONT_HERSHEY_SIMPLEX, 2.0, (0, 255, 0), 2)

        self._save_dir.mkdir(parents=True, exist_ok=True)
        out_path = self._save_dir / filename
        if not cv2.imwrite(str(out_path), frame):
            raise OSError(f"写入图像文件失败：{out_path}")
        return out_path
