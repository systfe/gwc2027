"""IMU5 UDP 报文解码与 PTP 时间源门禁单元测试。"""

from __future__ import annotations

import math
import struct

import pytest

from driver_control.imu_protocol import (
    G354_BURST_ADDRESS,
    G354_DELIMITER,
    IMU5_FRAME_STRUCT,
    IMU5_HEADER_STRUCT,
    IMU5_MAGIC,
    PtpNotLockedError,
    RAW32_FIXED_SCALE,
    STANDARD_GRAVITY,
    decode_g354_burst,
    parse_imu5_packet,
    resolve_imu_timestamp,
)


def _build_g354_payload(
    gyro_raw: tuple[int, int, int],
    accel_raw: tuple[int, int, int],
    counter: int = 1,
    corrupt_checksum: bool = False,
    delimiter: int = G354_DELIMITER,
) -> bytes:
    body = struct.pack(
        ">BBiiiiiiiH",
        0x01,  # ND
        0x00,  # EA
        0,     # TEMP
        gyro_raw[0],
        gyro_raw[1],
        gyro_raw[2],
        accel_raw[0],
        accel_raw[1],
        accel_raw[2],
        counter,
    )
    checksum = 0
    for offset in range(0, len(body), 2):
        checksum = (checksum + ((body[offset] << 8) | body[offset + 1])) & 0xFFFF
    if corrupt_checksum:
        checksum ^= 0x00FF
    return bytes([G354_BURST_ADDRESS]) + body + struct.pack(">H", checksum) + bytes([delimiter])


def _build_imu5_packet(
    payload: bytes,
    ptp_epoch_micro: int,
    ptp_status: int,
    sequence: int = 42,
) -> bytes:
    header = IMU5_HEADER_STRUCT.pack(IMU5_MAGIC, 1, 1, sequence)
    frame = IMU5_FRAME_STRUCT.pack(sequence, 1234, ptp_epoch_micro, ptp_status, payload)
    return header + frame


def test_parse_and_decode_valid_imu5_packet() -> None:
    gyro_scale = 0.016
    accel_scale = 0.2
    # 令 Z 轴角速度 = 90 deg/s，Z 轴加速度 = 1000 mg（1g）
    gyro_z_raw = round((90.0 / gyro_scale) * RAW32_FIXED_SCALE)
    accel_z_raw = round((1000.0 / accel_scale) * RAW32_FIXED_SCALE)
    payload = _build_g354_payload((0, 0, gyro_z_raw), (0, 0, accel_z_raw))
    packet = _build_imu5_packet(payload, ptp_epoch_micro=1_700_000_000_123_456, ptp_status=1)

    frames = parse_imu5_packet(packet)
    assert len(frames) == 1
    assert frames[0].ptp_locked is True

    sample = decode_g354_burst(frames[0].payload, gyro_scale=gyro_scale, accel_scale=accel_scale)
    assert math.isclose(sample.angular_velocity[2], math.pi / 2.0, rel_tol=1e-4)
    assert math.isclose(sample.linear_acceleration[2], STANDARD_GRAVITY, rel_tol=1e-4)

    sec, nanosec, _epoch = resolve_imu_timestamp(
        frames[0],
        receive_epoch=1_700_000_000_500_000_000,
        timestamp_source="ptp",
        stamp_offset=0.0,
    )
    assert sec == 1_700_000_000
    assert nanosec == 123_456_000


def test_ptp_mode_rejects_unlocked_frame_without_silent_fallback() -> None:
    payload = _build_g354_payload((0, 0, 0), (0, 0, 0))
    packet = _build_imu5_packet(payload, ptp_epoch_micro=0, ptp_status=0)
    frame = parse_imu5_packet(packet)[0]

    with pytest.raises(PtpNotLockedError):
        resolve_imu_timestamp(
            frame,
            receive_epoch=1_700_000_000_500_000_000,
            timestamp_source="ptp",
            stamp_offset=0.0,
        )


def test_host_receive_mode_uses_receive_time_with_offset() -> None:
    payload = _build_g354_payload((0, 0, 0), (0, 0, 0))
    packet = _build_imu5_packet(payload, ptp_epoch_micro=0, ptp_status=0)
    frame = parse_imu5_packet(packet)[0]

    sec, nanosec, _epoch = resolve_imu_timestamp(
        frame,
        receive_epoch=1_700_000_000_200_000_000,
        timestamp_source="host_receive",
        stamp_offset=0.05,
    )
    assert sec == 1_700_000_000
    assert nanosec == 250_000_000


def test_corrupted_packet_raises_value_error() -> None:
    bad_checksum = _build_g354_payload((0, 0, 0), (0, 0, 0), corrupt_checksum=True)
    with pytest.raises(ValueError, match="校验和"):
        decode_g354_burst(bad_checksum, gyro_scale=0.016, accel_scale=0.2)

    bad_delim = _build_g354_payload((0, 0, 0), (0, 0, 0), delimiter=0x0A)
    with pytest.raises(ValueError, match="结束符"):
        decode_g354_burst(bad_delim, gyro_scale=0.016, accel_scale=0.2)

    with pytest.raises(ValueError, match="魔数"):
        parse_imu5_packet(b"BAD!" + b"\x00" * 64)
