"""STM32 底盘与通用执行器 UDP 协议编解码及断联急停单元测试。"""

from __future__ import annotations

import math

import pytest

from driver_control.chassis_protocol import (
    ACTION_ID_IDLE,
    ACTION_ID_TABLE,
    ActuatorSlot,
    FRAME_SIZE,
    HEADER_STRUCT,
    SLOT_STRUCT,
    VelocityCommand,
    ZERO_VELOCITY,
    decode_command_frame,
    encode_command_frame,
    parse_actuator_array,
    resolve_active_velocity,
    validate_velocity,
)


def test_encode_decode_matches_stm32_wire_layout() -> None:
    slots = parse_actuator_array([4, 10, 2048, 255, 0, 5, 14, -300, 500, 1])
    velocity = validate_velocity(0.45, -0.20, 1.25)

    frame = encode_command_frame(
        sequence=7,
        uptime=1.25,
        velocity=velocity,
        slots=slots,
        action_id=ACTION_ID_TABLE,
        flags=1,
        ctrl_mode=2,
    )
    assert len(frame) == FRAME_SIZE

    # 核对首个动作槽严格按大端 >BBhhh 编码（与 STM32 固件约定一致）
    slot0_offset = HEADER_STRUCT.size + 6
    assert list(frame[slot0_offset:slot0_offset + SLOT_STRUCT.size]) == [
        4, 10, 8, 0, 0, 255, 0, 0
    ]

    decoded = decode_command_frame(frame)
    assert decoded.sequence == 7
    assert decoded.timestamp_ticks == 1_250_000
    assert decoded.flags == 1
    assert decoded.ctrl_mode == 2
    assert decoded.action_id == ACTION_ID_TABLE
    assert math.isclose(decoded.velocity.linear_x, 0.45, abs_tol=1e-6)
    assert math.isclose(decoded.velocity.linear_y, -0.20, abs_tol=1e-6)
    assert math.isclose(decoded.velocity.angular_z, 1.25, abs_tol=1e-6)
    assert decoded.slots[0] == ActuatorSlot(4, 10, 2048, 255, 0)
    assert decoded.slots[1] == ActuatorSlot(5, 14, -300, 500, 1)
    assert decoded.slots[2] == ActuatorSlot()


def test_idle_frame_clears_action_table() -> None:
    frame = encode_command_frame(
        sequence=65536,
        uptime=0.0,
        velocity=ZERO_VELOCITY,
        slots=(),
        action_id=ACTION_ID_IDLE,
    )
    decoded = decode_command_frame(frame)
    assert decoded.sequence == 0
    assert decoded.action_id == ACTION_ID_IDLE
    assert all(slot == ActuatorSlot() for slot in decoded.slots)


def test_timeout_safety_gate_forces_zero_velocity() -> None:
    cmd = VelocityCommand(linear_x=0.5, linear_y=-0.1, angular_z=0.4)

    # 尚未收到过指令：保持零速且不误报超时
    vel, timed_out = resolve_active_velocity(cmd, last_update=None, now=10.0, timeout=0.3)
    assert vel == ZERO_VELOCITY
    assert timed_out is False

    # 超时边界内：透传目标速度
    vel, timed_out = resolve_active_velocity(cmd, last_update=10.0, now=10.29, timeout=0.3)
    assert vel == cmd
    assert timed_out is False

    # 达到或超过超时阈值：强制急停归零
    vel, timed_out = resolve_active_velocity(cmd, last_update=10.0, now=10.31, timeout=0.3)
    assert vel == ZERO_VELOCITY
    assert timed_out is True

    with pytest.raises(ValueError, match="正数"):
        resolve_active_velocity(cmd, last_update=10.0, now=10.1, timeout=0.0)


def test_rejects_malformed_velocity_actuator_and_crc() -> None:
    with pytest.raises(ValueError, match="有限"):
        validate_velocity(float("nan"), 0.0, 0.0)

    with pytest.raises(ValueError, match="int16"):
        validate_velocity(40.0, 0.0, 0.0)

    with pytest.raises(ValueError, match="不能为空"):
        parse_actuator_array([])

    with pytest.raises(ValueError, match="整数倍"):
        parse_actuator_array([1, 2, 3])

    with pytest.raises(ValueError, match="上限"):
        parse_actuator_array([0] * 55)

    with pytest.raises(ValueError, match="范围"):
        parse_actuator_array([4, 256, 0, 0, 0])

    with pytest.raises(ValueError, match="整数"):
        parse_actuator_array([True, 1, 0, 0, 0])  # type: ignore[list-item]

    valid = bytearray(encode_command_frame(1, 0.1, ZERO_VELOCITY))
    valid[-1] ^= 0xFF
    with pytest.raises(ValueError, match="CRC16"):
        decode_command_frame(bytes(valid))
