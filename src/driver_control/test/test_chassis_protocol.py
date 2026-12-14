"""STM32 v2 底盘与通用执行器 TLV 协议编解码、反馈解析及断联急停单元测试。"""

from __future__ import annotations

import math

import pytest

from driver_control.chassis_protocol import (
    ACTION_AK60_POSITION,
    ACTION_M0601_SPEED,
    HEADER_STRUCT,
    PROTO_TYPE_FEEDBACK,
    SLOT_STRUCT,
    SYSTEM_STATE_ESTOP,
    TLV_FEEDBACK_AK60_CAN,
    TLV_FEEDBACK_M0601_BUS,
    TLV_FEEDBACK_M0601_UART,
    TLV_HEADER_STRUCT,
    VelocityCommand,
    ZERO_VELOCITY,
    decode_command_frame,
    decode_feedback_frame,
    encode_command_frame,
    encode_feedback_frame,
    pack_tlv,
    pack_v2_frame,
    parse_actuator_array,
    resolve_active_velocity,
    validate_velocity,
)


def test_encode_decode_v2_command_with_slots_matches_firmware_layout() -> None:
    slots = parse_actuator_array(
        [ACTION_AK60_POSITION, 3, -32768, 100, 500, ACTION_M0601_SPEED, 3, -60, 0, 0]
    )
    velocity = validate_velocity(0.45, -0.20, 1.25)

    frame = encode_command_frame(
        sequence=7,
        uptime=1.25,
        velocity=velocity,
        slots=slots,
        flags=1,
        ctrl_mode=2,
    )
    # 16(头) + 4+6(TLV_MOTION) + 4+82(TLV_ACTIONS) + 2(CRC) = 114 B
    assert len(frame) == 114

    # 核对动作首槽严格按大端 >BBhhh 编码（位于 TLV_MOTION 之后 + TLV_ACTIONS 头 + action_seq + slot_count）
    slot0_offset = HEADER_STRUCT.size + (TLV_HEADER_STRUCT.size + 6) + TLV_HEADER_STRUCT.size + 2
    assert list(frame[slot0_offset:slot0_offset + SLOT_STRUCT.size]) == [
        14, 3, 0x80, 0x00, 0x00, 0x64, 0x01, 0xF4
    ]

    decoded = decode_command_frame(frame)
    assert decoded.sequence == 7
    assert decoded.timestamp_ticks == 1_250_000
    assert decoded.flags == 1
    assert decoded.ctrl_mode == 2
    assert decoded.action_sequence == 7
    assert decoded.slot_count == 2
    assert math.isclose(decoded.velocity.linear_x, 0.45, abs_tol=1e-6)
    assert math.isclose(decoded.velocity.linear_y, -0.20, abs_tol=1e-6)
    assert math.isclose(decoded.velocity.angular_z, 1.25, abs_tol=1e-6)
    assert decoded.slots == slots


def test_motion_only_v2_command_omits_actions_tlv() -> None:
    frame = encode_command_frame(
        sequence=65536,
        uptime=0.0,
        velocity=ZERO_VELOCITY,
        slots=(),
    )
    # 16(头) + 4+6(TLV_MOTION) + 2(CRC) = 28 B
    assert len(frame) == 28
    decoded = decode_command_frame(frame)
    assert decoded.sequence == 0
    assert decoded.slot_count == 0
    assert decoded.slots == ()


def test_decode_v2_feedback_frame_extracts_scans_and_io() -> None:
    raw = encode_feedback_frame(
        sequence=99,
        system_state=SYSTEM_STATE_ESTOP,
        pc3_level=1,
        pd13_level=0,
        pe4_level=0,
        ak60_online={2: (33000, 2100), 3: (32500, 2450)},
        m0601_online={2: -45, 3: 55},
        uptime=12.5,
    )
    fb = decode_feedback_frame(raw)
    assert fb.sequence == 99
    assert fb.system_state == SYSTEM_STATE_ESTOP
    assert fb.system_state_name == "ESTOP"
    assert fb.pc3_level == 1
    assert fb.pd13_level == 0
    assert fb.pe4_level == 0
    assert fb.firmware_version == "0.4.9+20261211"
    assert fb.firmware_homing_busy is False
    assert fb.ak60_compact_mask == 0

    ak2 = fb.ak60_by_id(2)
    ak3 = fb.ak60_by_id(3)
    ak1 = fb.ak60_by_id(1)
    assert ak2 is not None and ak2.online and ak2.position_raw == 33000 and ak2.current_raw == 2100
    assert ak3 is not None and ak3.online and ak3.position_raw == 32500 and ak3.current_raw == 2450
    assert ak1 is not None and not ak1.online

    m2 = fb.m0601_by_id(2)
    m3 = fb.m0601_by_id(3)
    assert m2 is not None and m2.online and m2.speed == -45
    assert m3 is not None and m3.online and m3.speed == 55


def test_decode_v049_compact_ak60_homing_busy_and_bus_diag_tlvs() -> None:
    raw = encode_feedback_frame(
        sequence=120,
        ak60_online={2: (42129, 2100), 3: (41658, 2200)},
        ak60_compact_ids=(2, 3),
        m0601_online={2: 10, 3: -10},
        m0601_unmapped_id=99,
        firmware_homing_busy=True,
    )
    fb = decode_feedback_frame(raw)
    assert fb.firmware_homing_busy is True
    assert fb.ak60_compact_mask == 0x06
    assert fb.m0601_unmapped_id == 99

    ak2 = fb.ak60_by_id(2)
    ak3 = fb.ak60_by_id(3)
    assert ak2 is not None and ak2.compact_feedback is True
    assert ak2.current_raw is None and ak2.temperature is None
    assert ak3 is not None and ak3.compact_feedback is True
    assert ak3.current_raw is None and ak3.temperature is None

    # 损坏的 0x1014 / 0x1015 / 0x1016 可选诊断 TLV 长度必须显式拒收
    base_payload = raw[HEADER_STRUCT.size:-2]
    for bad_type in (TLV_FEEDBACK_AK60_CAN, TLV_FEEDBACK_M0601_BUS, TLV_FEEDBACK_M0601_UART):
        # 剔除已有同名 TLV 再拼入坏长度载荷，验证解码器严格拦截
        bad_frame = pack_v2_frame(
            PROTO_TYPE_FEEDBACK,
            sequence=121,
            timestamp_ticks=1000,
            payload=base_payload.split(pack_tlv(TLV_FEEDBACK_AK60_CAN, b"")[0:2])[0]
            + pack_tlv(bad_type, b"\x01\x02"),
        )
        with pytest.raises(ValueError):
            decode_feedback_frame(bad_frame)


def test_timeout_safety_gate_forces_zero_velocity() -> None:
    cmd = VelocityCommand(linear_x=0.5, linear_y=-0.1, angular_z=0.4)

    vel, timed_out = resolve_active_velocity(cmd, last_update=None, now=10.0, timeout=0.3)
    assert vel == ZERO_VELOCITY
    assert timed_out is False

    vel, timed_out = resolve_active_velocity(cmd, last_update=10.0, now=10.29, timeout=0.3)
    assert vel == cmd
    assert timed_out is False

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
        parse_actuator_array([20, 256, 0, 0, 0])

    with pytest.raises(ValueError, match="整数"):
        parse_actuator_array([True, 1, 0, 0, 0])  # type: ignore[list-item]

    valid = bytearray(encode_command_frame(1, 0.1, ZERO_VELOCITY))
    valid[-1] ^= 0xFF
    with pytest.raises(ValueError, match="CRC16"):
        decode_command_frame(bytes(valid))
