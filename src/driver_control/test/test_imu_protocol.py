"""STM32 v2 IMU UDP（0x82 / TLV 0x1101）解码与 PTP 时间源门禁单元测试。"""

from __future__ import annotations

import math

import pytest

from driver_control.chassis_protocol import PROTO_TYPE_IMU, pack_tlv, pack_v2_frame
from driver_control.imu_protocol import (
    IMU_STATUS_CHECKSUM,
    IMU_STATUS_DRDY_TIME,
    IMU_STATUS_PPS_TIME,
    ImuStreamGuard,
    PtpNotLockedError,
    STANDARD_GRAVITY,
    TLV_IMU_UART_RAW,
    decode_imu_frame,
    encode_imu_sample_frame,
    resolve_imu_timestamp,
)


def test_decode_valid_v2_imu_sample_and_ptp_timestamp() -> None:
    gyro_scale = 0.016
    accel_scale = 0.2
    # Z 轴 90 deg/s（5625 * 0.016 = 90.0），Z 轴 1000 mg = 1g（5000 * 0.2 = 1000.0）
    packet = encode_imu_sample_frame(
        sequence=42,
        ptp_epoch=1_700_000_000_123_456_789,
        gyro_raw=(0, 0, 5625),
        accel_raw=(0, 0, 5000),
        status=IMU_STATUS_CHECKSUM | IMU_STATUS_PPS_TIME,
        ptp_locked=True,
    )

    sample = decode_imu_frame(packet, gyro_scale=gyro_scale, accel_scale=accel_scale)
    assert sample is not None
    assert sample.sequence == 42
    assert sample.ptp_locked is True
    assert sample.timing_mode == "pps_counter"
    assert math.isclose(sample.angular_velocity[2], math.pi / 2.0, rel_tol=1e-6)
    assert math.isclose(sample.linear_acceleration[2], STANDARD_GRAVITY, rel_tol=1e-6)

    sec, nanosec, _epoch = resolve_imu_timestamp(
        sample,
        receive_epoch=1_700_000_000_500_000_000,
        timestamp_source="ptp",
        stamp_offset=0.0,
    )
    assert sec == 1_700_000_000
    assert nanosec == 123_456_789


def test_ptp_mode_rejects_unlocked_frame_without_silent_fallback() -> None:
    packet = encode_imu_sample_frame(
        sequence=7,
        ptp_epoch=0,
        gyro_raw=(0, 0, 0),
        accel_raw=(0, 0, 5000),
        status=IMU_STATUS_CHECKSUM | IMU_STATUS_DRDY_TIME,
        ptp_locked=False,
    )
    sample = decode_imu_frame(packet, gyro_scale=0.016, accel_scale=0.2)
    assert sample is not None
    assert sample.timing_mode == "drdy_capture"

    with pytest.raises(PtpNotLockedError):
        resolve_imu_timestamp(
            sample,
            receive_epoch=1_700_000_000_500_000_000,
            timestamp_source="ptp",
            stamp_offset=0.0,
        )


def test_host_receive_mode_uses_receive_time_with_offset() -> None:
    packet = encode_imu_sample_frame(
        sequence=9,
        ptp_epoch=0,
        gyro_raw=(0, 0, 0),
        accel_raw=(0, 0, 5000),
        status=IMU_STATUS_CHECKSUM,
        ptp_locked=False,
    )
    sample = decode_imu_frame(packet, gyro_scale=0.016, accel_scale=0.2)
    assert sample is not None
    assert sample.timing_mode == "packet_fallback"

    sec, nanosec, _epoch = resolve_imu_timestamp(
        sample,
        receive_epoch=1_700_000_000_200_000_000,
        timestamp_source="host_receive",
        stamp_offset=0.05,
    )
    assert sec == 1_700_000_000
    assert nanosec == 250_000_000


def test_raw_uart_diagnostic_frame_returns_none_and_corrupt_raises() -> None:
    raw_diag = pack_v2_frame(
        frame_type=PROTO_TYPE_IMU,
        sequence=1,
        timestamp_ticks=100,
        payload=pack_tlv(TLV_IMU_UART_RAW, bytes(24)),
    )
    assert decode_imu_frame(raw_diag, gyro_scale=0.016, accel_scale=0.2) is None

    valid = bytearray(
        encode_imu_sample_frame(
            sequence=1,
            ptp_epoch=1_700_000_000_000_000_000,
            gyro_raw=(0, 0, 0),
            accel_raw=(0, 0, 5000),
        )
    )
    valid[-1] ^= 0xFF
    with pytest.raises(ValueError, match="CRC16"):
        decode_imu_frame(bytes(valid), gyro_scale=0.016, accel_scale=0.2)

    with pytest.raises(ValueError, match="魔数"):
        decode_imu_frame(b"IMU5" + b"\x00" * 60, gyro_scale=0.016, accel_scale=0.2)


def test_stream_guard_rejects_non_monotonic_and_tracks_sequence_drops() -> None:
    guard = ImuStreamGuard()
    step = 5_000_000  # 200 Hz 采样间隔（纳秒）
    t0 = 1_700_000_000_000_000_000

    assert guard.accept(10, t0) is True
    assert guard.accept(11, t0 + step) is True
    # 重复或倒退时间戳必须被拦截且不覆盖游标
    assert guard.accept(11, t0 + step) is False
    assert guard.accept(9, t0 + step - 1) is False
    assert guard.non_monotonic_drops == 2
    assert guard.sequence_drops == 0

    # 跳过 seq 12、13 应精准计入 2 帧丢包
    assert guard.accept(14, t0 + 4 * step) is True
    assert guard.sequence_drops == 2


def test_stream_guard_handles_uint32_wrap_and_mcu_reset() -> None:
    guard = ImuStreamGuard()
    step = 5_000_000
    t0 = 1_700_000_000_000_000_000

    assert guard.accept(0xFFFFFFFE, t0) is True
    # 跨 uint32 边界丢 0xFFFFFFFF 与 0x00000000 两帧
    assert guard.accept(1, t0 + 3 * step) is True
    assert guard.sequence_drops == 2

    # 模拟 MCU 重启后序号回 0 但 PTP 时间戳持续递增：不应误计 42 亿丢帧
    assert guard.accept(500, t0 + 4 * step) is True
    drops_before_reset = guard.sequence_drops
    assert guard.accept(0, t0 + 5 * step) is True
    assert guard.sequence_drops == drops_before_reset
