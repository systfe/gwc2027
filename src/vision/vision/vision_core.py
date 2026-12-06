"""视觉模块纯逻辑核心（零 ROS 依赖，便于脱离硬件执行单元测试）。

职责范围：
  - 定位并加载全库唯一运行配置 src/config/robot.yaml；
  - 解析推理设备策略（vision_device: auto -> CUDA 优先 / 无独显降级 CPU）；
  - 解析 V4L2 相机设备路径（auto / 设备路径 / 设备名称子串）；
  - 提供加载 NumPy 2.x 打包 PyTorch 权重时的瞬时兼容性上下文（不污染全局模块表）；
  - 统一提取检测框、频率门控与按需调试渲染。
"""

from __future__ import annotations

import contextlib
from dataclasses import dataclass
import importlib
import math
import os
from pathlib import Path
import re
import subprocess
import sys
from typing import Any, Iterator, Mapping, Sequence

import cv2
import numpy as np
import yaml


@dataclass(frozen=True)
class RawDetection:
    """单条通用检测结果（像素坐标系：左上角原点，+X 向右，+Y 向下）。"""

    class_id: int
    class_name: str
    confidence: float
    center_x: float
    center_y: float
    width: float
    height: float


def locate_config_path(raw_config_path: str | Path | None = None) -> Path:
    """定位唯一运行配置 src/config/robot.yaml，缺失时显式报错。"""
    if raw_config_path is not None and str(raw_config_path).strip():
        resolved = Path(raw_config_path).expanduser().resolve()
        if not resolved.is_file():
            raise FileNotFoundError(f"指定的运行配置文件不存在：{resolved}")
        return resolved

    env_override = os.environ.get("GWC_CONFIG_DIR", "").strip()
    if env_override:
        candidate = Path(env_override).expanduser().resolve() / "robot.yaml"
        if not candidate.is_file():
            raise FileNotFoundError(f"环境变量 GWC_CONFIG_DIR 指向目录缺少 robot.yaml：{candidate}")
        return candidate

    current_path = Path(__file__).resolve()
    for ancestor in current_path.parents:
        candidate = ancestor / "src" / "config" / "robot.yaml"
        if candidate.is_file():
            return candidate

    raise FileNotFoundError(
        f"无法从 {current_path} 向上定位 src/config/robot.yaml，"
        "请在 gwc2027 工作区内运行或设置 GWC_CONFIG_DIR / config_path。"
    )


def load_robot_config(raw_config_path: str | Path | None = None) -> tuple[dict[str, Any], Path]:
    """加载唯一运行配置并返回 (配置字典, 仓库根目录)。"""
    config_path = locate_config_path(raw_config_path)
    with config_path.open("r", encoding="utf-8") as file_obj:
        data = yaml.safe_load(file_obj)
    if not isinstance(data, dict):
        raise ValueError(f"运行配置文件根节点必须为键值映射：{config_path}")

    # 常规结构为 <repo_root>/src/config/robot.yaml；外部覆盖时回退至配置文件所在目录
    if config_path.parent.name == "config" and config_path.parent.parent.name == "src":
        repo_root = config_path.parent.parent.parent
    else:
        repo_root = config_path.parent
    return data, repo_root


def resolve_inference_device(configured_device: str, cuda_available: bool) -> str:
    """按唯一运行配置解析视觉推理设备，禁止静默忽略显式 CUDA 请求。

    - auto：CUDA 可用选 cuda:0，否则平稳回退 cpu；
    - cpu：强制使用 cpu；
    - cuda / cuda:<index>：要求 CUDA 可用，不可用时显式抛错。
    """
    raw = configured_device.strip().lower()
    if not raw:
        raise ValueError("vision_device 不能为空，请设为 auto、cpu 或 cuda[:index]。")

    if raw == "auto":
        return "cuda:0" if cuda_available else "cpu"

    if raw == "cpu":
        return "cpu"

    if raw == "cuda":
        if not cuda_available:
            raise RuntimeError("配置显式要求使用 cuda，但当前宿主机未检测到可用 CUDA 设备。")
        return "cuda:0"

    if re.fullmatch(r"cuda:\d+", raw):
        if not cuda_available:
            raise RuntimeError(f"配置显式要求使用 {raw}，但当前宿主机未检测到可用 CUDA 设备。")
        return raw

    raise ValueError(f"非法的 vision_device 配置：{configured_device!r}，仅支持 auto / cpu / cuda[:index]。")


def resolve_model_path(raw_model_path: str, repo_root: Path) -> Path:
    """解析权重文件路径（相对路径以仓库根目录为基准），缺失时直接报错。"""
    text = raw_model_path.strip()
    if not text:
        raise ValueError("vision.model_path 不能为空。")

    candidate = Path(text).expanduser()
    if not candidate.is_absolute():
        candidate = (repo_root / candidate).resolve()
    else:
        candidate = candidate.resolve()

    if not candidate.is_file():
        raise FileNotFoundError(
            f"视觉模型权重文件不存在：{candidate}。"
            "请确认权重已放入指定目录或在 src/config/robot.yaml 中更新 vision.model_path。"
        )
    return candidate


def _match_v4l2_ctl_device(name_query: str) -> str | None:
    """调用 v4l2-ctl --list-devices 按名称子串兜底查找首个视频节点。"""
    try:
        proc = subprocess.run(
            ["v4l2-ctl", "--list-devices"],
            check=True,
            capture_output=True,
            text=True,
        )
    except (FileNotFoundError, subprocess.CalledProcessError):
        return None

    query_lower = name_query.lower()
    for block in proc.stdout.strip().split("\n\n"):
        lines = block.splitlines()
        if not lines or query_lower not in lines[0].lower():
            continue
        for line in lines[1:]:
            match = re.search(r"/dev/video\d+", line)
            if match:
                return match.group(0)
    return None


def resolve_camera_device(
    device_spec: str,
    by_id_dir: Path = Path("/dev/v4l/by-id"),
    dev_dir: Path = Path("/dev"),
) -> str:
    """将配置中的 camera_device 解析为可打开的 V4L2 设备路径。

    支持三种形式：
      1. 绝对路径（如 /dev/video0 或 /dev/v4l/by-id/...）：校验存在后返回；
      2. auto：优先选取 /dev/v4l/by-id/*-video-index0 首设备，其次 /dev/video*；
      3. 名称子串（如 C670i）：在 by-id 与 v4l2-ctl 设备名中大小写不敏感匹配。
    """
    spec = device_spec.strip()
    if not spec:
        raise ValueError("vision.camera_device 不能为空，请设为 auto、设备路径或设备名称子串。")

    if spec.startswith("/"):
        target = Path(spec)
        if not target.exists():
            raise FileNotFoundError(f"指定的相机设备不存在：{target}")
        return str(target)

    by_id_capture: list[Path] = []
    if by_id_dir.is_dir():
        by_id_capture = sorted(
            p for p in by_id_dir.iterdir() if p.name.endswith("-video-index0")
        )

    video_nodes = sorted(
        (p for p in dev_dir.glob("video*") if re.fullmatch(r"video\d+", p.name)),
        key=lambda p: int(p.name[len("video"):]),
    )

    if spec.lower() == "auto":
        if by_id_capture:
            return str(by_id_capture[0])
        if video_nodes:
            return str(video_nodes[0])
        raise FileNotFoundError(
            "vision.camera_device=auto 未探测到任何 V4L2 视频设备，请检查相机连接或以 camera:=false 启动。"
        )

    query_lower = spec.lower()
    for entry in by_id_capture:
        if query_lower in entry.name.lower():
            return str(entry)

    v4l2_match = _match_v4l2_ctl_device(spec)
    if v4l2_match is not None and Path(v4l2_match).exists():
        return v4l2_match

    available = [p.name for p in by_id_capture] or [str(p) for p in video_nodes]
    raise FileNotFoundError(
        f"未找到名称包含 '{spec}' 的相机设备；当前可用设备：{available or '无'}"
    )


@contextlib.contextmanager
def numpy_core_pickle_compat() -> Iterator[None]:
    """加载 NumPy 2.x 保存的 PyTorch 权重时，临时将 numpy._core 映射至 numpy.core。

    ROS 2 Humble 的 cv_bridge 依赖系统 NumPy 1.x ABI；采用瞬时作用域映射既能兼容
    旧权重加载，又不升级全局 NumPy 破坏 cv_bridge，退出后立即恢复 sys.modules。
    """
    if hasattr(np, "_core"):
        yield
        return

    suffixes = ("", ".multiarray", "._multiarray_umath", ".numeric", ".umath")
    injected: list[str] = []
    try:
        for suffix in suffixes:
            alias = f"numpy._core{suffix}"
            if alias not in sys.modules:
                sys.modules[alias] = importlib.import_module(f"numpy.core{suffix}")
                injected.append(alias)
        yield
    finally:
        for alias in injected:
            sys.modules.pop(alias, None)


def should_run_inference(last_infer_time: float | None, now: float, min_interval: float) -> bool:
    """基于单调时钟的推理频率门控，防止视觉高频抢占定位与导航算力。"""
    if not math.isfinite(now) or not math.isfinite(min_interval) or min_interval < 0.0:
        raise ValueError(f"频率门控参数非法：now={now}, min_interval={min_interval}")
    if last_infer_time is None:
        return True
    return (now - last_infer_time) >= min_interval


def extract_detections(
    boxes_xywh: Sequence[Sequence[float]],
    boxes_cls: Sequence[float],
    boxes_conf: Sequence[float],
    class_names: Mapping[int, str],
) -> list[RawDetection]:
    """将 YOLO 原始输出框规整为按置信度降序排列的通用检测列表。"""
    count = len(boxes_xywh)
    if len(boxes_cls) != count or len(boxes_conf) != count:
        raise ValueError(
            f"检测框数组长度不一致：xywh={count}, cls={len(boxes_cls)}, conf={len(boxes_conf)}"
        )

    detections: list[RawDetection] = []
    for box, cls_raw, conf_raw in zip(boxes_xywh, boxes_cls, boxes_conf):
        if len(box) != 4:
            raise ValueError(f"检测框必须包含 4 个元素 [cx, cy, w, h]，实际={box!r}")
        cx, cy, bw, bh = (float(v) for v in box)
        conf = float(conf_raw)
        if not all(math.isfinite(v) for v in (cx, cy, bw, bh, conf)):
            continue
        cls_id = int(round(float(cls_raw)))
        cls_name = str(class_names.get(cls_id, str(cls_id)))
        detections.append(
            RawDetection(
                class_id=cls_id,
                class_name=cls_name,
                confidence=conf,
                center_x=cx,
                center_y=cy,
                width=bw,
                height=bh,
            )
        )

    detections.sort(key=lambda item: item.confidence, reverse=True)
    return detections


def draw_debug_overlay(
    image_bgr: np.ndarray,
    detections: Sequence[RawDetection],
    device_label: str,
    infer_duration: float,
) -> np.ndarray:
    """仅在存在调试图订阅者时绘制检测框与耗时浮层，避免无谓拷贝与绘图开销。"""
    canvas = image_bgr.copy()
    for det in detections:
        x1 = int(round(det.center_x - det.width / 2.0))
        y1 = int(round(det.center_y - det.height / 2.0))
        x2 = int(round(det.center_x + det.width / 2.0))
        y2 = int(round(det.center_y + det.height / 2.0))
        cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 220, 0), 2)
        cv2.circle(canvas, (int(round(det.center_x)), int(round(det.center_y))), 4, (0, 220, 0), -1)
        label = f"{det.class_name} {det.confidence:.2f}"
        cv2.putText(
            canvas,
            label,
            (x1, max(18, y1 - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 220, 0),
            2,
        )

    hud = f"dev={device_label} infer={infer_duration * 1000.0:.1f}ms n={len(detections)}"
    cv2.putText(canvas, hud, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
    return canvas
