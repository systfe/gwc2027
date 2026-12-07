"""bringup 就绪门控纯函数单元测试。"""

from __future__ import annotations

from bringup.wait_ready import ReadinessSnapshot, evaluate_readiness


def test_evaluate_readiness_all_green() -> None:
    snap = ReadinessSnapshot(
        cmd_vel_publishers=("velocity_smoother",),
        cmd_vel_subscribers=("stm32_chassis_node",),
        nav_action_ready=True,
        tf_map_to_odom_ready=True,
        tf_map_to_base_ready=True,
        vision_publishers=("yolo_detector_node",),
    )
    assert (
        evaluate_readiness(
            snap,
            require_nav=True,
            require_chassis=True,
            require_base_tf=True,
            require_vision=True,
        )
        == []
    )


def test_evaluate_readiness_detects_duplicate_cmd_vel_publisher_and_missing_items() -> None:
    snap = ReadinessSnapshot(
        cmd_vel_publishers=("teleop_twist_keyboard", "velocity_smoother"),
        cmd_vel_subscribers=(),
        nav_action_ready=False,
        tf_map_to_odom_ready=False,
        tf_map_to_base_ready=False,
        vision_publishers=(),
    )
    missing = evaluate_readiness(
        snap,
        require_nav=True,
        require_chassis=True,
        require_base_tf=True,
        require_vision=True,
    )
    assert len(missing) == 6
    assert any("velocity_smoother" in item for item in missing)
    assert any("stm32_chassis_node" in item for item in missing)
    assert any("/navigate_to_pose" in item for item in missing)
    assert any("TF(map -> base_link)" in item for item in missing)
    assert any("/vision/detections" in item for item in missing)


def test_evaluate_readiness_mapping_mode_without_nav() -> None:
    snap = ReadinessSnapshot(
        cmd_vel_publishers=(),
        cmd_vel_subscribers=("stm32_chassis_node",),
        nav_action_ready=False,
        tf_map_to_odom_ready=True,
        tf_map_to_base_ready=False,
        vision_publishers=(),
    )
    assert evaluate_readiness(snap, require_nav=False, require_chassis=True) == []
