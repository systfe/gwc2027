"""FAST-LIMO 里程计规整桥与 EKF 参数配置单元测试。"""

from __future__ import annotations

import importlib.util
from pathlib import Path

from nav_msgs.msg import Odometry
import yaml


LOC_ROOT = Path(__file__).resolve().parents[1]
BRIDGE_PATH = LOC_ROOT / "scripts" / "lio_odom_bridge.py"
EKF_YAML_PATH = LOC_ROOT / "config" / "ekf_params.yaml"


def _load_bridge_module():
    spec = importlib.util.spec_from_file_location("lio_odom_bridge", BRIDGE_PATH)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


bridge = _load_bridge_module()


def test_drops_uncalibrated_zero_covariance_and_normalizes_calibrated_odom() -> None:
    raw = Odometry()
    raw.header.frame_id = "map"
    raw.child_frame_id = ""
    raw.pose.pose.position.x = 1.2
    raw.pose.pose.position.y = -0.4
    raw.pose.pose.orientation.w = 1.0
    raw.pose.covariance = [0.0] * 36
    assert bridge.normalize_lio_odometry(raw) is None

    # 校准完成后协方差非零：应规整为 odom->base_link 且对角协方差严格为正
    raw.pose.covariance[0] = 1e-4
    normalized = bridge.normalize_lio_odometry(raw)
    assert normalized is not None
    assert normalized.header.frame_id == "odom"
    assert normalized.child_frame_id == "base_link"
    assert normalized.pose.pose.position.x == 1.2
    assert normalized.pose.pose.position.y == -0.4
    for idx in range(6):
        assert normalized.pose.covariance[idx * 7] > 0.0
        assert normalized.twist.covariance[idx * 7] > 0.0

    # 含 NaN 坐标必须拒收
    raw.pose.pose.position.x = float("nan")
    assert bridge.normalize_lio_odometry(raw) is None


def test_ekf_params_structure_fuses_lio_pose_and_wheel_velocity() -> None:
    cfg = yaml.safe_load(EKF_YAML_PATH.read_text(encoding="utf-8"))
    params = cfg["ekf_filter_node"]["ros__parameters"]
    assert params["two_d_mode"] is True
    assert params["publish_tf"] is True
    assert params["odom_frame"] == "odom"
    assert params["base_link_frame"] == "base_link"
    assert params["world_frame"] == "odom"
    assert len(params["odom0_config"]) == 15
    assert len(params["odom1_config"]) == 15
    # odom0 (LIO) 融合 x, y, yaw
    assert params["odom0_config"][0] is True
    assert params["odom0_config"][1] is True
    assert params["odom0_config"][5] is True
    # odom1 (wheel) 融合 vx, vy, vyaw
    assert params["odom1_config"][6] is True
    assert params["odom1_config"][7] is True
    assert params["odom1_config"][11] is True
    assert len(params["process_noise_covariance"]) == 225
    assert len(params["initial_estimate_covariance"]) == 225
