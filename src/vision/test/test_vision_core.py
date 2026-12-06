"""vision_core 纯函数单元测试（无硬件、无 ROS 节点启动依赖）。"""

from __future__ import annotations

from pathlib import Path
import sys

import numpy as np
import pytest

from vision.vision_core import (
    draw_debug_overlay,
    extract_detections,
    numpy_core_pickle_compat,
    resolve_camera_device,
    resolve_inference_device,
    resolve_model_path,
    should_run_inference,
)


def test_resolve_inference_device_auto_and_explicit() -> None:
    assert resolve_inference_device("auto", cuda_available=True) == "cuda:0"
    assert resolve_inference_device("auto", cuda_available=False) == "cpu"
    assert resolve_inference_device("cpu", cuda_available=True) == "cpu"
    assert resolve_inference_device("cuda", cuda_available=True) == "cuda:0"
    assert resolve_inference_device("cuda:1", cuda_available=True) == "cuda:1"

    with pytest.raises(RuntimeError):
        resolve_inference_device("cuda", cuda_available=False)
    with pytest.raises(RuntimeError):
        resolve_inference_device("cuda:0", cuda_available=False)
    with pytest.raises(ValueError):
        resolve_inference_device("tpu:0", cuda_available=True)
    with pytest.raises(ValueError):
        resolve_inference_device("   ", cuda_available=True)


def test_resolve_camera_device_variants(tmp_path: Path) -> None:
    by_id = tmp_path / "by-id"
    by_id.mkdir()
    dev_dir = tmp_path / "dev"
    dev_dir.mkdir()

    cam0 = dev_dir / "video0"
    cam2 = dev_dir / "video2"
    cam0.touch()
    cam2.touch()

    link_builtin = by_id / "usb-Integrated_Camera-video-index0"
    link_c670i = by_id / "usb-Logitech_C670i_Webcam-video-index0"
    link_meta = by_id / "usb-Logitech_C670i_Webcam-video-index1"
    link_builtin.symlink_to(cam0)
    link_c670i.symlink_to(cam2)
    link_meta.symlink_to(cam2)

    assert resolve_camera_device(str(cam0), by_id_dir=by_id, dev_dir=dev_dir) == str(cam0)
    assert resolve_camera_device("auto", by_id_dir=by_id, dev_dir=dev_dir) == str(link_builtin)
    assert resolve_camera_device("C670i", by_id_dir=by_id, dev_dir=dev_dir) == str(link_c670i)
    assert resolve_camera_device("c670i", by_id_dir=by_id, dev_dir=dev_dir) == str(link_c670i)

    with pytest.raises(FileNotFoundError):
        resolve_camera_device(str(dev_dir / "video99"), by_id_dir=by_id, dev_dir=dev_dir)
    with pytest.raises(FileNotFoundError):
        resolve_camera_device("nonexistent_cam_xyz", by_id_dir=by_id, dev_dir=dev_dir)


def test_resolve_model_path_relative_and_missing(tmp_path: Path) -> None:
    weight = tmp_path / "src" / "vision" / "weights" / "demo.pt"
    weight.parent.mkdir(parents=True)
    weight.write_bytes(b"stub")

    assert resolve_model_path("src/vision/weights/demo.pt", tmp_path) == weight.resolve()

    with pytest.raises(FileNotFoundError):
        resolve_model_path("src/vision/weights/missing.pt", tmp_path)
    with pytest.raises(ValueError):
        resolve_model_path("", tmp_path)


def test_extract_detections_sorted_and_overlay() -> None:
    dets = extract_detections(
        boxes_xywh=[[100.0, 200.0, 40.0, 80.0], [320.0, 240.0, 50.0, 90.0]],
        boxes_cls=[0.0, 1.0],
        boxes_conf=[0.62, 0.91],
        class_names={0: "bottle_a", 1: "bottle_b"},
    )
    assert len(dets) == 2
    assert dets[0].class_id == 1
    assert dets[0].class_name == "bottle_b"
    assert dets[0].confidence == pytest.approx(0.91)
    assert dets[1].class_id == 0

    img = np.zeros((480, 640, 3), dtype=np.uint8)
    rendered = draw_debug_overlay(img, dets, "cuda:0", 0.0035)
    assert rendered.shape == img.shape
    assert rendered is not img
    assert int(rendered.sum()) > 0


def test_should_run_inference_rate_gate() -> None:
    assert should_run_inference(None, now=10.0, min_interval=0.1) is True
    assert should_run_inference(10.0, now=10.05, min_interval=0.1) is False
    assert should_run_inference(10.0, now=10.101, min_interval=0.1) is True
    assert should_run_inference(10.0, now=10.25, min_interval=0.25) is True
    with pytest.raises(ValueError):
        should_run_inference(10.0, now=10.2, min_interval=-0.1)


def test_numpy_core_pickle_compat_leaves_no_residue() -> None:
    had_before = "numpy._core" in sys.modules
    with numpy_core_pickle_compat():
        assert hasattr(np, "_core") or "numpy._core" in sys.modules
    assert ("numpy._core" in sys.modules) == had_before
